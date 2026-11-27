"""
barrel_order.py - read the order of the 5 MiniBarrels from the Ship camera.

Each barrel has a paint splotch on its lid. The barrels sit in a fixed tray, so
we look at 5 fixed "slots" in the camera picture, find the splotch on each lid,
and match its color against colors recorded during calibration.

  Slot 1 = the tray end nearest the ship wheel (top of the camera picture)
  Slot 5 = the tray end nearest the camera (bottom of the picture)

Usage
  python barrel_order.py --calibrate      # barrels on tray -> learn each splotch color
  python barrel_order.py --once           # print the current order once
  python barrel_order.py --once --debug   # also save barrel_debug.jpg (annotated)
  python barrel_order.py                  # run forever, publish order changes to MQTT

Calibration: put the barrels on the tray, run --calibrate, and it records the
color in each slot under the names in config "calibrate_names" (slot 1 first).
Recalibrate under the real game lighting (the room lights change the colors).

Camera password: env REOLINK_PASSWORD, or a one-line file .camera_password
next to this script (git-ignored).

MQTT (broker 10.1.10.115): this REPLACES the BarrelsRFIDs board and speaks
its exact protocol - see class BarrelBoard for every topic. Unplug the RFID
board. The lights (MiniBarrelsLights) follow system/<Spice> + status unchanged.
  MermaidsTale/MiniBarrels/order  JSON order, whenever it changes.
"""
import argparse
import json
import os
import sys
import threading
import time

os.environ.setdefault("OPENCV_FFMPEG_CAPTURE_OPTIONS", "rtsp_transport;tcp")
import cv2  # noqa: E402
import numpy as np  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG_PATH = os.path.join(HERE, "barrel_cam_config.json")

DEFAULT_CONFIG = {
    "camera_ip": "10.1.10.67",
    "camera_user": "admin",
    "stream": "h264Preview_01_main",
    "mqtt_host": "10.1.10.115",
    "mqtt_topic": "MermaidsTale/MiniBarrels/order",
    # same solve message the RFID board sends (M3 event 26 "Mini Barrels Solved")
    "status_topic": "MermaidsTale/MiniBarrels/status",
    "log_topic": "MermaidsTale/MiniBarrels/log",
    # winning order of splotch colors, slot 1 first. Empty = never solves.
    "solution": [],
    # slot centers in the full-res 2560x1920 picture, slot 1 first
    "slots": [[1782, 469], [1695, 677], [1591, 897], [1487, 1140], [1383, 1429]],
    "lid_radius": 85,          # px around slot center that is searched
    "max_color_dist": 60.0,    # Lab distance above which a splotch is "unknown"
    "min_blob_px": 250,        # smaller than this -> no splotch / empty slot
    "empty_match": 0.35,       # 11-07: grate pattern match vs empty_tray_ref.png at/above this = EMPTY slot
    "calibrate_names": ["Red", "Yellow", "Green", "Blue", "Black"],
    # filled by --calibrate: name -> [L, a, b]
    "colors": {},
    # optional: splotch color -> barrel name, e.g. {"Red": "Molasses"}
    "barrel_names": {},
}


def load_config():
    cfg = dict(DEFAULT_CONFIG)
    if os.path.exists(CONFIG_PATH):
        with open(CONFIG_PATH, "r", encoding="utf-8") as f:
            cfg.update(json.load(f))
    return cfg


def save_config(cfg):
    with open(CONFIG_PATH, "w", encoding="utf-8") as f:
        json.dump(cfg, f, indent=2)


def camera_password():
    pw = os.environ.get("REOLINK_PASSWORD")
    if pw:
        return pw
    p = os.path.join(HERE, ".camera_password")
    if os.path.exists(p):
        with open(p, "r", encoding="utf-8") as f:
            return f.read().strip()
    sys.exit("No camera password: set REOLINK_PASSWORD or create .camera_password")


def rtsp_url(cfg):
    return "rtsp://%s:%s@%s:554/%s" % (
        cfg["camera_user"], camera_password(), cfg["camera_ip"], cfg["stream"])


class FrameGrabber:
    """Keeps reading the stream in the background so we always get the newest frame."""

    def __init__(self, url):
        self.url = url
        self.frame = None
        self.stamp = 0.0
        self.lock = threading.Lock()
        self.running = True
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        while self.running:
            cap = cv2.VideoCapture(self.url, cv2.CAP_FFMPEG)
            if not cap.isOpened():
                print("[cam] cannot open stream, retrying in 5 s", flush=True)
                time.sleep(5)
                continue
            while self.running:
                ok, frame = cap.read()
                if not ok:
                    print("[cam] stream dropped, reconnecting", flush=True)
                    break
                with self.lock:
                    self.frame, self.stamp = frame, time.time()
            cap.release()
            time.sleep(1)

    def latest(self, max_age=3.0, timeout=15.0):
        end = time.time() + timeout
        while time.time() < end:
            with self.lock:
                if self.frame is not None and time.time() - self.stamp < max_age:
                    return self.frame.copy()
            time.sleep(0.1)
        return None


class StillGrabber:
    """v2.1.0: asks the camera for STILL PHOTOS (its web interface) instead of
    reading the live video. 11-27: the live video of this camera comes in smeared
    for up to ~10 s after every connect and again now and then (broken-picture
    errors from the decoder); a smeared tray read as "unknown"/"Black". A still
    photo is always a whole, clean picture (about 0.4 s each)."""

    def __init__(self, cfg, background=True):
        import ssl
        self.ip = cfg["camera_ip"]
        self.user = cfg["camera_user"]
        # the camera only speaks old-style https with its own certificate
        self.ctx = ssl.create_default_context()
        self.ctx.check_hostname = False
        self.ctx.verify_mode = ssl.CERT_NONE
        try:
            self.ctx.set_ciphers("ALL:@SECLEVEL=0")
        except Exception:
            pass
        self.base = None
        self.token = None
        self.token_until = 0.0
        self.frame = None
        self.stamp = 0.0
        self.lock = threading.Lock()
        self.running = True
        self.min_gap = float(cfg.get("still_gap_s", 0.5))
        if background:
            threading.Thread(target=self._loop, daemon=True).start()

    def _open(self, url, data=None, timeout=10):
        import urllib.request
        req = urllib.request.Request(url, data=data, headers={"Content-Type": "application/json"} if data else {})
        return urllib.request.urlopen(req, timeout=timeout, context=self.ctx).read()

    def _login(self):
        body = json.dumps([{"cmd": "Login", "param": {"User": {
            "userName": self.user, "password": camera_password()}}}]).encode()
        last = None
        for scheme in ("https", "http"):
            base = "%s://%s/cgi-bin/api.cgi" % (scheme, self.ip)
            try:
                r = json.loads(self._open(base + "?cmd=Login", body))
                tok = r[0]["value"]["Token"]
                self.base, self.token = base, tok["name"]
                self.token_until = time.time() + max(60, int(tok.get("leaseTime", 3600)) - 120)
                return
            except Exception as e:
                last = e
        raise RuntimeError("camera login failed: %s" % type(last).__name__)

    def logout(self):
        if self.token and self.base:
            try:
                self._open(self.base + "?cmd=Logout&token=" + self.token,
                           json.dumps([{"cmd": "Logout", "param": {}}]).encode(), timeout=5)
            except Exception:
                pass
        self.token = None

    def snap(self):
        """One full-size picture, or None."""
        if not self.token or time.time() > self.token_until:
            self.logout()
            self._login()
        data = self._open("%s?cmd=Snap&channel=0&rs=barrelcam%d&token=%s" % (
            self.base, int(time.time() * 1000), self.token), timeout=15)
        img = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
        if img is None:                 # the camera answered with an error text: token no longer good
            self.token = None
        return img

    def _loop(self):
        bad = 0
        while self.running:
            t0 = time.time()
            try:
                img = self.snap()
            except Exception as e:
                img = None
                self.token = None
                if bad == 0:
                    print("[cam] no still photo from the camera (%s), retrying" % type(e).__name__, flush=True)
            if img is None:
                bad += 1
                time.sleep(min(5.0, 0.5 * bad))
                continue
            if bad:
                print("[cam] still photos are back", flush=True)
            bad = 0
            with self.lock:
                self.frame, self.stamp = img, time.time()
            time.sleep(max(0.0, self.min_gap - (time.time() - t0)))
        self.logout()

    def latest(self, max_age=5.0, timeout=15.0):
        end = time.time() + timeout
        while time.time() < end:
            with self.lock:
                if self.frame is not None and time.time() - self.stamp < max_age:
                    return self.frame.copy()
            time.sleep(0.05)
        return None


def make_grabber(cfg):
    """Still photos when the camera gives them (clean), else the live video as before.
    Returns (grabber, uses_video)."""
    if cfg.get("use_stills", True):
        try:
            probe = StillGrabber(cfg, background=False)
            img = probe.snap()
            probe.logout()
            if img is not None:
                print("[cam] using still photos (%dx%d)" % (img.shape[1], img.shape[0]), flush=True)
                return StillGrabber(cfg), False
            print("[cam] the camera gave no still photo - using the live video", flush=True)
        except Exception as e:
            print("[cam] still photos not available (%s) - using the live video" % e, flush=True)
    return FrameGrabber(rtsp_url(cfg)), True


COLORFUL_CHROMA = 30          # Lab chroma above this = a painted color, not wood/shadow/rim


def splotch_color(lab, center, radius, min_px):
    """Find the splotch inside one lid; return (mean Lab, blob mask, pixel count)."""
    h, w = lab.shape[:2]
    cx, cy = center
    disk = np.zeros((h, w), np.uint8)
    cv2.circle(disk, (cx, cy), radius, 255, -1)
    inner = np.zeros((h, w), np.uint8)
    cv2.circle(inner, (cx, cy), int(radius * 0.75), 255, -1)

    # lid color = median of the whole disk (the splotch is the minority)
    lid = np.median(lab[disk > 0].astype(np.float32), axis=0)
    labf = lab.astype(np.float32)
    diff = np.linalg.norm(labf - lid, axis=2)
    chroma = np.hypot(labf[..., 1] - 128, labf[..., 2] - 128)
    # glare = brighter than the lid and colorless -> never part of a splotch
    glare = (labf[..., 0] > lid[0] + 8) & (chroma < 22)
    cand = ((diff > 28) & (inner > 0) & ~glare).astype(np.uint8) * 255
    cand = cv2.morphologyEx(cand, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))

    # v2.0.3: COLORED splotch first. 11-13/11-14 the Red (Vanilla) lid reads almost
    # white on camera, the red paint broke into small pieces around a blown-out
    # middle, and the dark lid lip (a bigger, colorless blob) won -> "Black" or
    # "unknown" for Red. Pool every clearly colored pixel; only if there are too
    # few (the Black splotch is colorless) fall back to the biggest-blob rule.
    colorful = ((cand > 0) & (chroma > COLORFUL_CHROMA)).astype(np.uint8) * 255
    colorful = cv2.morphologyEx(colorful, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    colorful &= inner
    if cv2.countNonZero(colorful) >= min_px:
        mask = colorful > 0
        px = labf[mask]
        keep = px[px[:, 0] < 235]
        if len(keep) >= min_px // 2:
            px = keep
        return np.median(px, axis=0), mask, int(mask.sum())

    n, labels, stats, cents = cv2.connectedComponentsWithStats(cand)
    if n <= 1:
        return None, None, 0
    # prefer big blobs close to the slot center
    best, best_score = 0, -1e9
    for i in range(1, n):
        area = stats[i, cv2.CC_STAT_AREA]
        d = np.hypot(cents[i][0] - cx, cents[i][1] - cy)
        score = area - 8 * d
        if score > best_score:
            best, best_score = i, score
    area = int(stats[best, cv2.CC_STAT_AREA])
    if area < min_px:
        return None, None, area
    mask = labels == best
    px = labf[mask]
    keep = px[px[:, 0] < 235]          # drop blown-out highlights on the glossy paint
    if len(keep) >= min_px // 2:
        px = keep
    return np.median(px, axis=0), mask, area


EMPTY_REF_PATH = os.path.join(HERE, "empty_tray_ref.png")
_empty_ref = {"img": None, "mtime": None}


def _hp(gray):
    # fine detail only (the grate's grid), so room lighting changes don't matter
    return gray - cv2.GaussianBlur(gray, (0, 0), 3)


def empty_scores(frame, cfg):
    """2026-11-07: an empty slot shows the bare black grate, which the splotch
    reader took for the Black (Yeast) barrel -> RedBeard nagged 'wrong spot' at an
    empty tray. Compare each slot's fine detail with a photo of the EMPTY tray
    (--calibrate-empty). Grate visible -> high match (0.6+); a barrel lid -> ~0.1.
    Returns None per slot when there is no reference yet."""
    n = len(cfg["slots"])
    if not os.path.exists(EMPTY_REF_PATH):
        return [None] * n
    mt = os.path.getmtime(EMPTY_REF_PATH)
    if _empty_ref["mtime"] != mt:
        _empty_ref["img"] = cv2.imread(EMPTY_REF_PATH, cv2.IMREAD_GRAYSCALE).astype(np.float32)
        _empty_ref["mtime"] = mt
    ref = _empty_ref["img"]
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY).astype(np.float32)
    if ref.shape != gray.shape:
        return [None] * n
    h = int(cfg["lid_radius"] * 0.55); m = 12
    H, W = gray.shape
    out = []
    for (x, y) in cfg["slots"]:
        x, y = int(x), int(y)
        if y - h - m < 0 or x - h - m < 0 or y + h + m > H or x + h + m > W:
            out.append(None); continue
        rp = _hp(ref[y - h - m:y + h + m, x - h - m:x + h + m])
        cur = _hp(gray[y - h:y + h, x - h:x + h])
        out.append(float(cv2.matchTemplate(rp, cur, cv2.TM_CCOEFF_NORMED).max()))
    return out


def read_slots(frame, cfg):
    lab = cv2.cvtColor(cv2.GaussianBlur(frame, (5, 5), 0), cv2.COLOR_BGR2LAB)
    results = []
    for (x, y), es in zip(cfg["slots"], empty_scores(frame, cfg)):
        if es is not None and es >= cfg.get("empty_match", 0.35):
            results.append({"lab": None, "mask": None, "area": 0, "empty_score": es})
            continue
        color, mask, area = splotch_color(lab, (int(x), int(y)), cfg["lid_radius"], cfg["min_blob_px"])
        # occupied = the grate is hidden, so SOMETHING sits in the slot (needs the empty photo)
        results.append({"lab": color, "mask": mask, "area": area, "empty_score": es,
                        "occupied": es is not None})
    return results


def calibrate_empty(cfg):
    """Tray must be EMPTY. Saves the reference photo the empty-slot check uses."""
    frame = grab_one(cfg)
    cv2.imwrite(EMPTY_REF_PATH, cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
    print("saved", EMPTY_REF_PATH)
    print("check (all should be high, ~1.0):", [None if s is None else round(s, 2) for s in empty_scores(frame, cfg)])


def classify(results, cfg):
    names = []
    refs = {k: np.array(v, np.float32) for k, v in cfg["colors"].items()}
    for r in results:
        if r["lab"] is None:
            # v2.1.0: a barrel whose splotch cannot be found (washed-out lid) is a
            # barrel we cannot name, NOT an empty slot
            names.append(("unknown", None) if r.get("occupied") else ("empty", None))
            continue
        if not refs:
            names.append(("uncalibrated", None))
            continue
        dists = {k: float(np.linalg.norm(r["lab"] - v)) for k, v in refs.items()}
        best = min(dists, key=dists.get)
        if dists[best] > cfg["max_color_dist"]:
            names.append(("unknown", dists[best]))
        else:
            names.append((best, dists[best]))
    # same color claimed twice -> keep the closer one, mark the other unknown
    seen = {}
    for i, (n, d) in enumerate(names):
        if d is None or n in ("unknown",):
            continue
        if n in seen:
            j = seen[n]
            loser = i if d > names[j][1] else j
            names[loser] = ("unknown", names[loser][1])
            if loser == j:
                seen[n] = i
        else:
            seen[n] = i
    return deduce(names, results, cfg)


def deduce(names, results, cfg):
    """v2.1.0 (11-26 game: all five slots held a barrel for 11 minutes, yet the
    camera never named more than four at once - Red and Green read "unknown"
    most of the time, so the puzzle could not solve and gave no feedback).

    There are exactly five barrels. When EVERY slot holds a barrel and one or two
    of them cannot be named by color alone, the unnamed ones can only be the
    colors not seen anywhere else:
      one unnamed  -> it is the one color left over
      two unnamed  -> the two colors left over, given to the slots they look
                      more like (only when that choice is clear)
    Never used while any slot is empty, so it cannot invent a barrel."""
    colors = list(cfg["colors"])
    if len(colors) != len(names) or not colors:
        return names
    if any(n == "empty" for n, _ in names) or not all(r.get("occupied") for r in results):
        return names
    known = [n for n, _ in names if n in colors]
    open_slots = [i for i, (n, _) in enumerate(names) if n not in colors]
    left = [c for c in colors if c not in known]
    if not open_slots or len(open_slots) != len(left) or len(open_slots) > 2:
        return names
    refs = {k: np.array(v, np.float32) for k, v in cfg["colors"].items()}

    def dist(i, c):
        lab = results[i]["lab"]
        return None if lab is None else float(np.linalg.norm(lab - refs[c]))

    names = list(names)
    if len(open_slots) == 1:
        i, c = open_slots[0], left[0]
        names[i] = (c, dist(i, c))
        results[i]["deduced"] = True
        return names
    i0, i1 = open_slots
    c0, c1 = left
    a = [dist(i0, c0), dist(i1, c1)]          # pairing A: i0=c0, i1=c1
    b = [dist(i0, c1), dist(i1, c0)]          # pairing B: i0=c1, i1=c0
    cost_a = cost_b = 0.0
    used = 0
    for da, db in zip(a, b):
        if da is None or db is None:
            continue
        cost_a += da; cost_b += db; used += 1
    if used == 0 or abs(cost_a - cost_b) < cfg.get("deduce_margin", 20.0) * used:
        return names                           # no clear choice -> stay unknown
    pick = [(i0, c0), (i1, c1)] if cost_a < cost_b else [(i0, c1), (i1, c0)]
    for i, c in pick:
        names[i] = (c, dist(i, c))
        results[i]["deduced"] = True
    return names


def draw_debug(frame, cfg, results, names, path):
    img = frame.copy()
    for i, ((x, y), r, (n, d)) in enumerate(zip(cfg["slots"], results, names)):
        if r["mask"] is not None:
            img[r["mask"]] = (0.5 * img[r["mask"]] + [0, 127, 0]).astype(np.uint8)
        cv2.circle(img, (int(x), int(y)), cfg["lid_radius"], (255, 255, 255), 3)
        label = "%d: %s" % (i + 1, n) + ("" if d is None else " (%.0f)" % d)
        cv2.putText(img, label, (int(x) - 420, int(y) + 10), cv2.FONT_HERSHEY_SIMPLEX,
                    1.4, (0, 0, 0), 6)
        cv2.putText(img, label, (int(x) - 420, int(y) + 10), cv2.FONT_HERSHEY_SIMPLEX,
                    1.4, (255, 255, 255), 2)
    cv2.imwrite(path, img)
    print("debug image:", path)


def grab_one(cfg):
    if cfg.get("use_stills", True):
        try:
            sg = StillGrabber(cfg, background=False)
            frame = sg.snap()
            sg.logout()
            if frame is not None:
                return frame
        except Exception as e:
            print("[cam] still photo failed (%s) - trying the live video" % e, flush=True)
    g = FrameGrabber(rtsp_url(cfg))
    frame = g.latest()
    if frame is not None:
        # 11-27: the first ~7 s after connecting are smeared (broken video until the
        # camera sends a full picture) - a smeared slot 5 read "Black" on an empty tray
        time.sleep(STREAM_WARMUP_S)
        newer = g.latest()
        if newer is not None:
            frame = newer
    g.running = False
    if frame is None:
        sys.exit("Could not get a frame from the camera")
    return frame


def calibrate(cfg, debug):
    frame = grab_one(cfg)
    results = read_slots(frame, cfg)
    colors = {}
    for name, r in zip(cfg["calibrate_names"], results):
        if r["lab"] is None:
            print("slot for %s: NO SPLOTCH FOUND (area %d) - not saved" % (name, r["area"]))
            continue
        colors[name] = [round(float(v), 1) for v in r["lab"]]
        print("slot for %-8s Lab=%s  (%d px)" % (name, colors[name], r["area"]))
    names = list(colors)
    for i in range(len(names)):
        for j in range(i + 1, len(names)):
            d = np.linalg.norm(np.array(colors[names[i]]) - np.array(colors[names[j]]))
            if d < 2 * cfg["max_color_dist"] * 0.5:
                print("WARNING: %s and %s look alike (dist %.0f)" % (names[i], names[j], d))
    cfg["colors"] = colors
    save_config(cfg)
    print("saved", CONFIG_PATH)
    if debug:
        draw_debug(frame, cfg, results, classify(results, cfg), os.path.join(HERE, "barrel_debug.jpg"))


def payload(names, cfg):
    order = [n for n, _ in names]
    return {
        "order": order,
        "barrels": [cfg["barrel_names"].get(n, n) for n in order],
        "complete": all(n in cfg["colors"] for n in order),
        "ts": int(time.time()),
    }


def run_once(cfg, debug):
    frame = grab_one(cfg)
    results = read_slots(frame, cfg)
    names = classify(results, cfg)
    for i, (n, d) in enumerate(names):
        es = results[i].get("empty_score")
        print("slot %d: %-12s %-10s grate-match %s%s" % (i + 1, n, "" if d is None else "dist %.1f" % d, "-" if es is None else "%.2f" % es,
                                                       "  (deduced: the only color left)" if results[i].get("deduced") else ""))
    print(json.dumps(payload(names, cfg)))
    if debug:
        draw_debug(frame, cfg, results, names, os.path.join(HERE, "barrel_debug.jpg"))


VERSION = "2.1.1"
STREAM_WARMUP_S = 8.0  # first seconds of the video stream are smeared - never judged
UNKNOWN_PATIENCE = 8   # a NAMED barrel must read something else (unknown OR empty) this many
                       # reads in a row before it is dropped. 11-26: glare / a hand flickered
                       # named->unknown->named; every flicker sent Clear then True/False again,
                       # so the story replayed the barrel sound 14x and RedBeard said "wrong
                       # barrel" 13x. A barrel that shows up NAMED in another slot is released
                       # at once, so moving a barrel is still followed promptly.
EVIDENCE_EVERY_S = 5.0     # while barrels are on the tray: save a small photo this often
EVIDENCE_KEEP_DAYS = 4
EVIDENCE_DIR = os.path.join(HERE, "frames")
PULSE_S = 2.0          # same 2 s True/False pulse the RFID board sent
HEARTBEAT_S = 15.0
STATUS_REASSERT_S = 60.0


class BarrelBoard:
    """Speaks the MQTT protocol of the old BarrelsRFIDs board, so M3, the AI
    characters, the MiniBarrelsLights board and WatchTower keep working with
    the camera in its place.

      MermaidsTale/MiniBarrels/<Spice>          True/False pulse when a barrel lands, Clear (retained) 2 s later (M3 sounds)
      MermaidsTale/MiniBarrels/system/<Spice>   retained Clear/False/True  (AI watchers + lights: True = yellow)
      MermaidsTale/MiniBarrels/status           retained ONLINE/SOLVED     (M3 event 26, lights all green)
      MermaidsTale/MiniBarrels/command          PING->PONG, STATUS, PUZZLE_RESET/RESET
      MermaidsTale/MiniBarrels/vision/status    retained ONLINE, LWT OFFLINE (WatchTower: script alive)
      MermaidsTale/MiniBarrels/vision/heartbeat JSON every 15 s           (WatchTower: camera seeing)
    """

    def __init__(self, cfg):
        import paho.mqtt.client as mqtt
        self.cfg = cfg
        self.root = cfg.get("_root", "MermaidsTale/MiniBarrels/")
        self.first_update = True   # no placement pulses for barrels already sitting there at start
        self.solution = tuple(cfg["solution"])
        self.color_to_spice = dict(cfg["barrel_names"])
        self.spices = [self.color_to_spice[c] for c in self.solution]
        self.sys = {sp: "Clear" for sp in self.spices}
        self.pulse_clear_at = {}
        self.solved = False
        # armed=False while the barrels sit in the winning order since start or
        # since a reset: guests must break the order and rebuild it to solve,
        # so a forgotten-solved tray can't fire the finale on its own.
        self.armed = False
        self.order = None
        self.lock = threading.Lock()
        self.pending = []
        self.last_status = None
        self.started = time.time()
        self._hb = 0.0
        self._sa = time.time()
        c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="BarrelCam")
        c.will_set(self.root + "vision/status", "OFFLINE", qos=1, retain=True)
        c.on_connect = self._on_connect
        c.on_message = self._on_message
        c.reconnect_delay_set(1, 10)
        c.connect_async(cfg["mqtt_host"], 1883, 30)
        c.loop_start()
        self.client = c

    # ---------- MQTT plumbing ----------
    def _on_connect(self, client, userdata, flags, rc, props=None):
        print("[mqtt] connected rc=%s" % rc, flush=True)
        client.subscribe(self.root + "command")
        if "_root" not in self.cfg:
            client.subscribe("MermaidsTale/BalancingScale/command")
        client.subscribe(self.root + "status")
        # 2026-11-07: the AI stack's game-end sweeper wipes ALL retained
        # MermaidsTale/#, incl. our vision/status ONLINE -> WatchTower read
        # "never seen" for up to 60 s and flagged a running script.
        client.subscribe(self.root + "vision/status")
        with self.lock:
            self.pending.append(("__connected__", ""))

    def _on_message(self, client, userdata, msg):
        with self.lock:
            self.pending.append((msg.topic, msg.payload.decode("utf-8", "replace").strip()))

    def pub(self, sub, payload, retain=False):
        self.client.publish(self.root + sub, payload, qos=1 if retain else 0, retain=retain)

    def log(self, text):
        print(time.strftime("%H:%M:%S"), text, flush=True)
        self.pub("log", "BarrelCam: " + text)

    def _publish_status(self):
        self.last_status = "SOLVED" if self.solved else "ONLINE"
        self.pub("status", self.last_status, retain=True)

    def _republish_all(self):
        self.pub("vision/status", "ONLINE", retain=True)
        for sp in self.spices:
            self.pub("system/" + sp, self.sys[sp], retain=True)
            if sp not in self.pulse_clear_at:
                self.pub(sp, "Clear", retain=True)
        self._publish_status()

    # ---------- commands (run on the main loop thread) ----------
    def handle_commands(self):
        with self.lock:
            msgs, self.pending = self.pending, []
        for topic, payload in msgs:
            up = payload.upper()
            if topic == "__connected__":
                self._republish_all()
            elif topic == self.root + "status":
                # e.g. the unplugged RFID board's last-will OFFLINE landing on
                # our status -> put the truth back
                if self.last_status and payload != self.last_status:
                    self._publish_status()
            elif topic == self.root + "vision/status":
                # wiped by a retained sweep, or a stale OFFLINE (old instance's
                # last-will) while we're alive -> put ONLINE back
                if payload != "ONLINE":
                    self.pub("vision/status", "ONLINE", retain=True)
            elif topic.endswith("BalancingScale/command"):
                if up == "PUZZLE_RESET":
                    self.reset("scale PUZZLE_RESET")
            elif up == "PING":
                self.pub("command", "PONG")
            elif up == "STATUS":
                n = sum(1 for v in self.sys.values() if v == "True")
                self.pub("command", "%s|%d/%d|UP:%ds|CAMERA|V%s" % (
                    "SOLVED" if self.solved else "PLAYING", n, len(self.spices),
                    int(time.time() - self.started), VERSION))
            elif up in ("PUZZLE_RESET", "RESET"):
                self.reset(up)

    def reset(self, why):
        self.solved = False
        self.armed = self.order != self.solution
        self.pulse_clear_at.clear()
        self._republish_all()
        self.log("%s -> unsolved%s" % (why, "" if self.armed else
                 " (barrels still in the winning order - one must move before it can solve)"))

    # ---------- state from the camera ----------
    def update(self, order):
        """order = tuple of color names per slot ('empty'/'unknown' allowed)."""
        self.order = order
        now = time.time()
        where = {c: i for i, c in enumerate(order) if c in self.color_to_spice}
        for color, sp in self.color_to_spice.items():
            if color in where:
                word = "True" if self.solution[where[color]] == color else "False"
            else:
                word = "Clear"
            if word == self.sys[sp]:
                continue
            old, self.sys[sp] = self.sys[sp], word
            self.pub("system/" + sp, word, retain=True)
            if word in ("True", "False") and not self.first_update:
                self.pub(sp, word)                     # placement pulse, like the reader
                self.pulse_clear_at[sp] = now + PULSE_S
            self.log("%s %s -> %s" % (sp, old, word))
        self.first_update = False
        is_win = order == self.solution
        if not is_win:
            self.armed = True
        if is_win and self.armed and not self.solved:
            self.solved = True
            self._publish_status()
            self.log("MiniBarrels SOLVED - all 5 barrels in order " + ",".join(self.spices))
        elif self.solved and not is_win:
            self.solved = False
            self._publish_status()
            self.log("MiniBarrels unsolved - a barrel moved")

    def service(self, cam_ok):
        now = time.time()
        for sp, t in list(self.pulse_clear_at.items()):
            if now >= t:
                self.pub(sp, "Clear", retain=True)
                del self.pulse_clear_at[sp]
        if now - self._hb >= HEARTBEAT_S:
            self._hb = now
            self.pub("vision/heartbeat", json.dumps({
                "camera": "ok" if cam_ok else "no_frame",
                "order": list(self.order or ()),
                "barrels": [self.color_to_spice.get(c, c) for c in (self.order or ())],
                "solved": self.solved, "armed": self.armed, "v": VERSION,
                "raw": getattr(self, "raw", None)}))
        if now - self._sa >= STATUS_REASSERT_S:
            self._sa = now
            self.pub("vision/status", "ONLINE", retain=True)


def run_forever(cfg, interval):
    if not cfg["solution"] or not cfg["barrel_names"]:
        sys.exit("config needs 'solution' and 'barrel_names' to run as the puzzle")
    board = BarrelBoard(cfg)
    g, uses_video = make_grabber(cfg)
    from collections import Counter, deque
    nslots = len(cfg["slots"])
    history = [deque(maxlen=5) for _ in range(nslots)]
    # None = slot not decided yet. Nothing is reported until EVERY slot has a
    # majority, so the first report is the real starting layout (2026-11-07:
    # a half-settled first read looked like "order broken" -> armed -> the next
    # read "solved" it and M3 fired the barrel finale at startup).
    stable = [None] * nslots
    gone_run = [0] * nslots
    colors = set(cfg["colors"])
    print("BarrelCam v%s watching barrels (solution %s)" % (VERSION, ",".join(cfg["solution"])), flush=True)
    warm_until = None
    last_evidence = 0.0
    while True:
        board.handle_commands()
        frame = g.latest(timeout=interval)
        cam_ok = frame is not None
        if cam_ok and warm_until is None:
            warm_until = time.time() + (STREAM_WARMUP_S if uses_video else 0.0)
        if cam_ok and time.time() < warm_until:
            board.service(cam_ok)
            time.sleep(interval)
            continue
        if cam_ok:
            results = read_slots(frame, cfg)
            named = classify(results, cfg)
            reads = [n for n, _ in named]
            board.raw = [[n, None if d is None else round(d), None if r["empty_score"] is None else round(r["empty_score"], 2),
                          1 if r.get("deduced") else 0] for (n, d), r in zip(named, results)]
            # per-slot majority vote over the last 5 reads (~5 s): a hand
            # passing over, or a glare flicker, never changes a slot
            tops = [None] * nslots
            for i, r in enumerate(reads):
                history[i].append(r)
                gone_run[i] = 0 if r == stable[i] else gone_run[i] + 1
                top, cnt = Counter(history[i]).most_common(1)[0]
                if cnt >= 3:
                    tops[i] = top
            stable = settle(stable, tops, gone_run, colors)
            if time.time() - last_evidence >= EVIDENCE_EVERY_S and any(r != "empty" for r in reads):
                last_evidence = time.time()
                save_evidence(frame, cfg, reads)
            order = tuple(stable)
            if None not in order and order != board.order:
                board.update(order)
                board.pub("order", json.dumps(payload([(n, None) for n in order], cfg)))
        board.service(cam_ok)
        time.sleep(interval)


def settle(stable, tops, gone_run, colors):
    """What each slot is reported as, given what it was (stable), what the last
    reads agree on (tops, None = no agreement) and for how many reads in a row
    it has not looked like its reported self (gone_run). See UNKNOWN_PATIENCE."""
    out = list(stable)
    for i, top in enumerate(tops):
        if top is None or top == stable[i]:
            continue
        held = stable[i] in colors and top not in colors and gone_run[i] < UNKNOWN_PATIENCE
        if held and not any(tops[j] == stable[i] for j in range(len(tops)) if j != i):
            continue                 # keep the name a little longer
        out[i] = top
    return out


def save_evidence(frame, cfg, reads):
    """11-26: nothing was kept from the failed game, so nobody could see WHY Red and
    Green read "unknown". Keep a small photo of the tray every few seconds while
    barrels are on it (frames/, a few days, never in git)."""
    try:
        os.makedirs(EVIDENCE_DIR, exist_ok=True)
        xs = [int(x) for x, _ in cfg["slots"]]; ys = [int(y) for _, y in cfg["slots"]]
        pad = int(cfg["lid_radius"] * 2)
        h, w = frame.shape[:2]
        crop = frame[max(0, min(ys) - pad):min(h, max(ys) + pad), max(0, min(xs) - pad):min(w, max(xs) + pad)]
        name = time.strftime("%Y%m%d_%H%M%S") + "_" + "-".join(r[:3] for r in reads) + ".jpg"
        cv2.imwrite(os.path.join(EVIDENCE_DIR, name), crop, [cv2.IMWRITE_JPEG_QUALITY, 85])
        if int(time.time()) % 600 < EVIDENCE_EVERY_S + 1:            # tidy up now and then
            cutoff = time.time() - EVIDENCE_KEEP_DAYS * 86400
            for f in os.listdir(EVIDENCE_DIR):
                p = os.path.join(EVIDENCE_DIR, f)
                if f.endswith(".jpg") and os.path.getmtime(p) < cutoff:
                    os.remove(p)
    except Exception as e:                       # evidence must never stop the puzzle
        print("[evidence] %s" % e, flush=True)


def selftest():
    """Checks the naming rules without a camera:  python barrel_order.py --selftest"""
    cfg = dict(DEFAULT_CONFIG)
    cfg["colors"] = {"Red": [157, 165, 111], "Yellow": [209, 126, 167], "Green": [205, 92, 154],
                     "Blue": [113, 155, 66], "Black": [11, 130, 130]}
    C = {k: np.array(v, np.float32) for k, v in cfg["colors"].items()}
    off = np.array([40, 45, 40], np.float32)       # a color pushed 72 away = "unknown" on its own

    def slot(lab=None, occupied=True):
        return {"lab": None if lab is None else np.array(lab, np.float32), "mask": None, "area": 0,
                "empty_score": 0.1 if occupied else 0.8, "occupied": occupied}

    def run(slots):
        return [n for n, _ in classify(slots, cfg)]

    fails = []

    def check(what, got, want):
        ok = got == want
        print("  %-74s %s" % (what, "ok" if ok else "FAIL got %s" % got))
        if not ok:
            fails.append(what)

    win = ["Red", "Yellow", "Green", "Blue", "Black"]
    E = lambda: slot(occupied=False)
    check("five clear barrels", run([slot(C[c]) for c in win]), win)
    check("empty tray", run([E(), E(), E(), E(), E()]), ["empty"] * 5)
    check("Green washed out (no splotch), four clear -> Green by elimination",
          run([slot(C["Red"]), slot(C["Yellow"]), slot(None), slot(C["Blue"]), slot(C["Black"])]), win)
    check("Green off-color, four clear -> Green by elimination",
          run([slot(C["Red"]), slot(C["Yellow"]), slot(C["Green"] + off), slot(C["Blue"]), slot(C["Black"])]), win)
    check("11-26 picture: Black,Yellow,?,?,Blue with Red+Green off-color -> both named",
          run([slot(C["Black"]), slot(C["Yellow"]), slot(C["Red"] + off), slot(C["Green"] + off), slot(C["Blue"])]),
          ["Black", "Yellow", "Red", "Green", "Blue"])
    check("same, Red and Green the other way round",
          run([slot(C["Black"]), slot(C["Yellow"]), slot(C["Green"] + off), slot(C["Red"] + off), slot(C["Blue"])]),
          ["Black", "Yellow", "Green", "Red", "Blue"])
    check("two unreadable barrels with no splotch at all -> stay unknown (no guess)",
          run([slot(C["Black"]), slot(C["Yellow"]), slot(None), slot(None), slot(C["Blue"])]),
          ["Black", "Yellow", "unknown", "unknown", "Blue"])
    check("one slot EMPTY -> nothing is deduced",
          run([slot(C["Red"]), slot(C["Yellow"]), slot(C["Green"] + off), slot(C["Blue"]), E()]),
          ["Red", "Yellow", "unknown", "Blue", "empty"])
    check("three unreadable -> stay unknown",
          run([slot(None), slot(C["Yellow"]), slot(None), slot(None), slot(C["Blue"])]),
          ["unknown", "Yellow", "unknown", "unknown", "Blue"])
    check("unreadable barrel in a slot is 'unknown', not 'empty'",
          run([slot(None), E(), E(), E(), E()]), ["unknown", "empty", "empty", "empty", "empty"])
    col = set(cfg["colors"])
    check("flicker: a named barrel reading unknown for 5 reads keeps its name",
          settle(["Red", "empty"], ["unknown", "empty"], [5, 0], col), ["Red", "empty"])
    check("flicker: a named barrel reading empty for 5 reads keeps its name (no Clear yet)",
          settle(["Red", "empty"], ["empty", "empty"], [5, 0], col), ["Red", "empty"])
    check("really gone: 8 reads in a row -> dropped",
          settle(["Red", "empty"], ["empty", "empty"], [8, 0], col), ["empty", "empty"])
    check("moved: the barrel shows up named in another slot -> old slot released at once",
          settle(["Red", "empty"], ["empty", "Red"], [3, 3], col), ["empty", "Red"])
    check("swapped for another NAMED barrel -> followed at once",
          settle(["Red", "empty"], ["Blue", "empty"], [3, 0], col), ["Blue", "empty"])
    check("no agreement between reads -> nothing changes",
          settle(["Red", "empty"], [None, None], [2, 2], col), ["Red", "empty"])
    print("SELFTEST", "FAILED: %d" % len(fails) if fails else "PASSED")
    return 1 if fails else 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--calibrate", action="store_true")
    ap.add_argument("--once", action="store_true")
    ap.add_argument("--calibrate-empty", action="store_true", help="tray EMPTY: save empty_tray_ref.png for the empty-slot check")
    ap.add_argument("--debug", action="store_true", help="save annotated barrel_debug.jpg")
    ap.add_argument("--interval", type=float, default=1.0)
    ap.add_argument("--selftest", action="store_true", help="check the naming rules (no camera needed)")
    ap.add_argument("--test-root", help="publish under this root instead of MermaidsTale/MiniBarrels/ (bench test)")
    a = ap.parse_args()
    if a.selftest:
        sys.exit(selftest())
    cfg = load_config()
    if a.test_root:
        cfg["_root"] = a.test_root.rstrip("/") + "/"
    if a.calibrate_empty:
        calibrate_empty(cfg)
    elif a.calibrate:
        calibrate(cfg, a.debug)
    elif a.once:
        run_once(cfg, a.debug)
    else:
        run_forever(cfg, a.interval)


if __name__ == "__main__":
    main()
