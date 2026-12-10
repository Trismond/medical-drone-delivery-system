#!/usr/bin/env python3
"""
Autonomous delivery companion script (runs on the Raspberry Pi).

Flow:
  WAIT_APPROACH -> SEARCH -> (FOUND | NOT_FOUND) -> wait for landing -> RELEASE / NO RELEASE

How it fits with PX4 (IMPORTANT):
  * The mission's final item must be a LAND with param2 = 1 (opportunistic precision landing),
    preceded by a hold at the delivery waypoint LONGER than SEARCH_TIMEOUT_S.
  * During the hold, this script looks for the ArUco marker. Once the marker is confirmed it
    streams LANDING_TARGET to PX4.
  * Marker visible when LAND starts -> PX4 precision lands.
    Marker not visible            -> PX4 does a normal landing (we log NOT_DELIVERED, no release).
    Marker lost during descent    -> we stop streaming, PX4 falls back to a normal landing after
                                     PLD_BTOUT. We still release on the ground (DELIVERED_MARKER_LOST).
  * The Pi never switches flight modes. It only sends LANDING_TARGET and drives the gripper.

Usage:
  python3 drone_delivery.py                       # real flight
  python3 drone_delivery.py --no-gripper          # log instead of moving the gripper
  python3 drone_delivery.py --force-approach --no-gripper   # bench test, skips GPS/air checks
"""
import argparse
import csv
import logging
import math
import os
import time
from collections import deque
from enum import Enum

import cv2
import numpy as np

# LANDING_TARGET's x/y/z/q/type/position_valid fields only exist in MAVLink 2. pymavlink defaults
# to MAVLink 1, where landing_target_send() with those fields raises TypeError. Must be set
# BEFORE importing mavutil.
os.environ.setdefault("MAVLINK20", "1")
from pymavlink import mavutil  # noqa: E402
mavutil.set_dialect(mavutil.current_dialect)   # re-select the dialect so MAVLink 2 is used even if imported earlier

# =============================== CONFIG ===============================
CONN = "/dev/serial0"          # Pixhawk TELEM2 serial link on the Pi
BAUD = 921600                  # must match SER_TEL2_BAUD on the Pixhawk

DELIVERY_LAT = None            # leave None to read the target from the mission on the Pixhawk
DELIVERY_LON = None            # (or set both in degrees to override)
APPROACH_RADIUS_M = 5.0        # start camera + search inside this radius (keep the takeoff point outside it)
RELEASE_MAX_DIST_M = 15.0      # never release if we land farther than this from the waypoint

SEARCH_TIMEOUT_S = 15.0        # TODO: mission hold time at the waypoint must be longer than this
CONFIRM_FRAMES = 4             # FIX: need this many detections ...
CONFIRM_WINDOW = 8             # ... within the last this-many frames (was: 5 in a row, one miss reset it)
LOST_AFTER_S = 1.5             # no detection for this long = marker lost
# FIX: after the hover timeout, keep looking while the drone descends (the marker gets bigger in
# the image as it comes down). A late confirmation still allows a release once landed close to the WP.
ALLOW_LATE_CONFIRM = True
SAVE_FRAMES_S = 0.5            # FIX: save a camera frame every 0.5 s while searching (0 = off) for post-flight review
LANDED_SETTLE_S = 2.0          # must be on the ground this long before releasing

# CAMERA: all camera settings and marker detection live in the teammate's aruco_pose_camera.py
# (camera index, calibration file, MARKER_SIZE, ArUco dictionary, solvePnP). Change them THERE.
# This script only decides which detected marker to use:
MARKER_ID = None               # None = any ID (uses the closest marker in view); or set the printed ID

# Camera mounting: which way the TOP of the camera image points relative to the drone's nose,
# in degrees clockwise seen from above. 0 = image top points to the nose (camera looking down).
# 90 = image top points to the drone's right, 180 = to the tail, 270 = to the left.
CAM_YAW_DEG = 270.0            # pen test: a pen ahead of the nose appeared on the image's RIGHT side

GRIPPER_PIN = 18               # GPIO18 PWM
GRIPPER_OPEN_ANGLE = -90       # bench: -40 = claws wide open
GRIPPER_HOLD_ANGLE = 70        # bench: 50 = closed (only --test-gripper sends it; flights never do)
USE_PIGPIO = False             # True = steadier PWM on Pi 4 (needs `sudo pigpiod`; not available on Pi 5)

LOG_DIR = os.path.expanduser("~/delivery_logs")
CSV_PERIOD_S = 0.2             # per-trial CSV: one telemetry row every 0.2 s (5 Hz) + one row per event
SUMMARY_CSV = "trials_summary.csv"   # one line per trial, appended (in LOG_DIR)

LANDED_ON_GROUND = mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND
LANDED_IN_AIR = mavutil.mavlink.MAV_LANDED_STATE_IN_AIR


class S(Enum):
    WAIT_APPROACH = 1
    SEARCH = 2
    FOUND = 3          # marker confirmed; streaming LANDING_TARGET
    NOT_FOUND = 4      # timeout; PX4 will land normally; no release
    DONE = 5


# =============================== HELPERS ==============================
def setup_logging():
    os.makedirs(LOG_DIR, exist_ok=True)
    path = os.path.join(LOG_DIR, time.strftime("delivery_%Y%m%d_%H%M%S.log"))
    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s %(levelname)s %(message)s",
        handlers=[logging.FileHandler(path), logging.StreamHandler()],
    )
    logging.info("log file: %s", path)


def dist_m(lat1, lon1, lat2, lon2):
    """Flat-earth distance, fine for short ranges."""
    dlat = math.radians(lat2 - lat1)
    dlon = math.radians(lon2 - lon1) * math.cos(math.radians((lat1 + lat2) / 2))
    return 6371000.0 * math.hypot(dlat, dlon)


def cam_to_body(tvec):
    """Marker position from the camera frame (x right, y down, z forward, image-aligned)
    to the drone body frame (forward, right, down), for a level downward-looking camera."""
    x, y, z = tvec
    fwd_c, right_c = -y, x          # image up = forward, image right = right
    th = math.radians(CAM_YAW_DEG)
    fwd = fwd_c * math.cos(th) - right_c * math.sin(th)
    right = fwd_c * math.sin(th) + right_c * math.cos(th)
    return fwd, right, z


class TrialLog:
    """Per-trial CSV: telemetry rows at 5 Hz plus one row per event. Flushed on every write so a
    power cut after landing does not lose the file. Also appends one line to trials_summary.csv."""

    FIELDS = ["t_s", "wall_time", "state", "event", "armed", "landed_state", "lat", "lon",
              "dist_to_wp_m", "local_x", "local_y", "local_z", "yaw_deg",
              "marker_seen", "fwd_m", "right_m", "down_m", "streak"]

    def __init__(self):
        os.makedirs(LOG_DIR, exist_ok=True)
        self.name = time.strftime("trial_%Y%m%d_%H%M%S.csv")
        self.path = os.path.join(LOG_DIR, self.name)
        self.f = open(self.path, "w", newline="")
        self.w = csv.writer(self.f)
        self.w.writerow(self.FIELDS)
        self.f.flush()
        self.t0 = time.time()
        self.last_row = 0.0
        self.summary = {"trial_file": self.name, "start_time": time.strftime("%Y-%m-%d %H:%M:%S"),
                        "outcome": "INCOMPLETE", "search_start_s": "", "confirm_s": "",
                        "time_to_confirm_s": "", "marker_lost": "", "dist_to_wp_at_landing_m": "",
                        "released": "no", "last_offset": "", "max_alt_marker_seen_m": ""}
        # NOTE: new column added - rename the old trials_summary.csv so the header matches.
        logging.info("trial CSV: %s", self.path)

    def row(self, state, px, det_tvec=None, streak=0, event="", force=False):
        now = time.time()
        if not force and not event and now - self.last_row < CSV_PERIOD_S:
            return
        self.last_row = now
        d = px.dist_to_delivery()
        lp = px.lpos or ("", "", "")
        if det_tvec is not None:
            fwd, right, down = cam_to_body(det_tvec)
            seen, f_, r_, d_ = 1, "%.3f" % fwd, "%.3f" % right, "%.3f" % down
        else:
            seen, f_, r_, d_ = 0, "", "", ""
        self.w.writerow([
            "%.2f" % (now - self.t0), time.strftime("%H:%M:%S"), state.name, event,
            int(px.armed), "" if px.landed_state is None else px.landed_state,
            "" if px.lat is None else "%.7f" % px.lat, "" if px.lon is None else "%.7f" % px.lon,
            "" if d is None else "%.2f" % d,
            *[("" if v == "" else "%.2f" % v) for v in lp],
            "" if px.yaw is None else "%.1f" % math.degrees(px.yaw),
            seen, f_, r_, d_, streak])
        self.f.flush()

    def t(self):
        return time.time() - self.t0

    def close(self):
        try:
            self.f.close()
        except Exception:
            pass
        spath = os.path.join(LOG_DIR, SUMMARY_CSV)
        new = not os.path.exists(spath)
        with open(spath, "a", newline="") as sf:
            w = csv.DictWriter(sf, fieldnames=list(self.summary.keys()))
            if new:
                w.writeheader()
            w.writerow(self.summary)
        logging.info("trial summary appended to %s: %s", spath, self.summary)


class Gripper:
    """Only ever sends the OPEN pulse, and only when release() is called.
    It does NOT touch the gripper at startup, so it won't disturb a loaded package."""

    def __init__(self, enabled):
        self.enabled = enabled

    def release(self):
        if not self.enabled:
            logging.warning("[no-gripper] would release gripper now")
            return
        from gpiozero import AngularServo
        kwargs = {}
        if USE_PIGPIO:
            from gpiozero.pins.pigpio import PiGPIOFactory
            kwargs["pin_factory"] = PiGPIOFactory()
        # initial_angle=None: do NOT jump to 0 degrees when the servo object is created.
        servo = AngularServo(GRIPPER_PIN, min_angle=-90, max_angle=90,
                             initial_angle=None, **kwargs)
        servo.angle = GRIPPER_OPEN_ANGLE
        time.sleep(2.0)             # let the servo finish travelling before the signal is dropped
        servo.value = None          # detach the signal, same as your move_servo()
        logging.info("gripper released (angle %d on GPIO%d)", GRIPPER_OPEN_ANGLE, GRIPPER_PIN)

    def test_cycle(self):
        """Bench test only (no package!): close -> open -> close, so the motion is easy to see."""
        from gpiozero import AngularServo
        kwargs = {}
        if USE_PIGPIO:
            from gpiozero.pins.pigpio import PiGPIOFactory
            kwargs["pin_factory"] = PiGPIOFactory()
        servo = AngularServo(GRIPPER_PIN, min_angle=-90, max_angle=90,
                             initial_angle=None, **kwargs)
        for name, angle in (("CLOSE", GRIPPER_HOLD_ANGLE), ("OPEN", GRIPPER_OPEN_ANGLE),
                            ("CLOSE", GRIPPER_HOLD_ANGLE)):
            logging.info("gripper test: %s (angle %d on GPIO%d)", name, angle, GRIPPER_PIN)
            servo.angle = angle
            time.sleep(2.5)         # long enough to watch it move
        servo.value = None          # detach the signal
        logging.info("gripper test done (left closed)")


class MarkerDetector:
    """Thin adapter around the teammate's camera code (aruco_pose_camera.py), which is used as-is:
    same camera open, same detector, same calibration, same solvePnP, same marker size.
    This class only grabs a frame, calls process_frame(), and picks one marker."""

    def __init__(self):
        import aruco_pose_camera as camcode     # loads the teammate's calibration + detector setup
        self.cc = camcode
        self.cap = None
        self.tvec = None
        self.raw = None
        self.status, self.frame, self.corners, self.ids = "camera not open", None, (), None
        self._tune_detector()

    def _tune_detector(self):
        """FIX: detector settings for a small, far-away marker outdoors. Applied to the teammate's
        detector object from here, so aruco_pose_camera.py stays unchanged."""
        p = cv2.aruco.DetectorParameters()
        p.adaptiveThreshWinSizeMin = 3
        p.adaptiveThreshWinSizeMax = 53          # default 23: larger windows cope with bright sun / shadows
        p.adaptiveThreshWinSizeStep = 4
        p.minMarkerPerimeterRate = 0.01          # default 0.03: accept smaller (higher-altitude) markers
        p.perspectiveRemovePixelPerCell = 8      # default 4: better bit reading on small markers
        p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        try:
            self.cc.detector.setDetectorParameters(p)
            logging.info("ArUco detector parameters tuned for altitude")
        except Exception as e:
            logging.warning("could not tune detector (%s) - using teammate defaults", e)

    def open(self):
        if self.cap is None:
            self.cap = cv2.VideoCapture(self.cc.CAMERA_INDEX)      # same as the teammate's code
            if not self.cap.isOpened():
                logging.error("Cannot open camera")
            else:
                # FIX: calibration was made at 640x480 - force it so the pose math matches.
                self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
                self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
                self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)            # always process the newest frame
                w = self.cap.get(cv2.CAP_PROP_FRAME_WIDTH)
                h = self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT)
                logging.info("camera opened (index %d, %dx%d)", self.cc.CAMERA_INDEX, w, h)
                if (int(w), int(h)) != (640, 480):
                    logging.warning("camera is %dx%d but calibration is 640x480 - distances will be wrong", w, h)

    def read(self):
        """Return (angle_x, angle_y, distance) in rad/rad/m, or None if no usable marker is seen."""
        self.status, self.frame, self.corners, self.ids = "ok", None, (), None
        ret, frame = self.cap.read()
        if not ret:
            self.status = "camera read failed"
            return None
        self.raw = frame.copy()                                 # FIX: clean copy for the saved debug frames
        results, corners, ids = self.cc.process_frame(frame)   # teammate's code, unchanged
        self.frame, self.corners, self.ids = frame, corners, ids
        if MARKER_ID is not None:
            results = [r for r in results if r["id"] == MARKER_ID]
        results = [r for r in results if r["tvec"][2] > 0]
        if not results:
            self.status = "no marker in view" if ids is None else "marker seen but not usable"
            return None
        best = min(results, key=lambda r: r["distance"])       # closest marker
        x, y, z = best["tvec"]                                  # camera frame: x right, y down, z forward
        self.tvec = (x, y, z)
        return math.atan2(x, z), math.atan2(y, z), best["distance"]


class Pixhawk:
    def __init__(self):
        self.m = mavutil.mavlink_connection(
            CONN, baud=BAUD, source_system=1,
            source_component=mavutil.mavlink.MAV_COMP_ID_ONBOARD_COMPUTER)
        logging.info("waiting for the autopilot heartbeat...")
        seen = set()
        while True:
            hb = self.m.recv_match(type="HEARTBEAT", blocking=True, timeout=5)
            if hb is None:
                logging.info("still waiting for a heartbeat (check cable / SER_TEL2_BAUD / MAV_1_CONFIG)")
                continue
            key = (hb.get_srcSystem(), hb.get_srcComponent(), hb.type, hb.autopilot)
            if key not in seen:
                seen.add(key)
                logging.info("heartbeat: sys %d comp %d type %d autopilot %d", *key)
            # use the real autopilot, not a GCS / radio / other component
            if hb.autopilot != mavutil.mavlink.MAV_AUTOPILOT_INVALID and hb.type != mavutil.mavlink.MAV_TYPE_GCS:
                self.m.target_system = hb.get_srcSystem()
                self.m.target_component = hb.get_srcComponent()
                break
        logging.info("using autopilot sys %d comp %d", self.m.target_system, self.m.target_component)
        self.lat = self.lon = None
        self.dlat = self.dlon = None     # delivery point
        self.precland = None             # True if the mission's LAND item has precision landing on
                                         # (param2 = 1). The gripper only releases on such missions.
        self.landed_state = None
        self.yaw = None                  # vehicle heading (rad, from north), needed for LOCAL_NED
        self.lpos = None                 # vehicle local position (x north, y east, z down), m from home
        self.bench = False               # set True by --force-approach
        self.armed = False
        self._last_hb = 0.0
        for msg_id, period_us in ((mavutil.mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 200000),
                                  (mavutil.mavlink.MAVLINK_MSG_ID_EXTENDED_SYS_STATE, 200000),
                                  (mavutil.mavlink.MAVLINK_MSG_ID_LOCAL_POSITION_NED, 50000),
                                  (mavutil.mavlink.MAVLINK_MSG_ID_ATTITUDE, 50000)):   # 5 / 5 / 20 / 20 Hz
            self.m.mav.command_long_send(
                self.m.target_system, self.m.target_component,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                msg_id, period_us, 0, 0, 0, 0, 0)

    def poll(self):
        """Drain incoming messages and keep our own heartbeat going."""
        now = time.time()
        if now - self._last_hb > 1.0:
            self.m.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER,
                                      mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            self._last_hb = now
        while True:
            msg = self.m.recv_match(blocking=False)
            if msg is None:
                return
            t = msg.get_type()
            if t == "GLOBAL_POSITION_INT":
                self.lat, self.lon = msg.lat / 1e7, msg.lon / 1e7
            elif t == "EXTENDED_SYS_STATE":
                self.landed_state = msg.landed_state
            elif t == "ATTITUDE":
                self.yaw = msg.yaw
            elif t == "LOCAL_POSITION_NED":
                self.lpos = (msg.x, msg.y, msg.z)
            elif t == "HEARTBEAT" and msg.get_srcComponent() == self.m.target_component:
                self.armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)

    def status(self, text, severity=mavutil.mavlink.MAV_SEVERITY_INFO):
        """Send a STATUSTEXT so the event shows in QGroundControl (via PX4 forwarding to the radio).
        Severity WARNING or worse pops up in QGC; INFO/NOTICE go to the messages list.
        Max 50 characters (MAVLink limit). Also written to the local log."""
        msg = ("DLV: " + text)[:50]
        logging.info("STATUSTEXT [%d] %s", severity, msg)
        try:
            self.m.mav.statustext_send(severity, msg.encode("ascii", "replace"))
        except Exception as e:          # never let telemetry trouble stop the script
            logging.warning("statustext send failed: %s", e)

    def send_landing_target(self, tvec_cam):
        """PX4 needs LANDING_TARGET.frame = MAV_FRAME_LOCAL_NED with the marker's absolute local
        position (metres from home): vehicle local position + marker offset rotated by heading."""
        if self.yaw is None:
            return False                # no heading yet -> cannot build a north/east offset
        fwd, right, down = cam_to_body(tvec_cam)
        n = fwd * math.cos(self.yaw) - right * math.sin(self.yaw)
        e = fwd * math.sin(self.yaw) + right * math.cos(self.yaw)
        # PX4 stores x/y/z as the target's ABSOLUTE position in local NED (origin = home), so add
        # the vehicle's own local position to the offset we measured.
        if self.lpos is not None:
            vx, vy, vz = self.lpos
        elif self.bench:
            vx = vy = vz = 0.0          # bench only: no position estimate on the desk
        else:
            return False                # in flight: never send without a real local position
        self.m.mav.landing_target_send(
            int(time.time() * 1e6), 0, mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            0.0, 0.0, math.sqrt(fwd * fwd + right * right + down * down), 0.0, 0.0,
            vx + n, vy + e, vz + down, [1, 0, 0, 0],
            mavutil.mavlink.LANDING_TARGET_TYPE_VISION_FIDUCIAL, 1)
        return True

    def load_mission_target(self, timeout=5.0):
        """Download the mission and use its last waypoint/land item as the delivery point."""
        if DELIVERY_LAT is not None and DELIVERY_LON is not None:
            self.dlat, self.dlon = DELIVERY_LAT, DELIVERY_LON
            return True
        m = self.m
        m.mav.mission_request_list_send(m.target_system, m.target_component, 0)
        cnt = m.recv_match(type="MISSION_COUNT", blocking=True, timeout=timeout)
        if cnt is None or cnt.count == 0:
            logging.warning("no mission on the Pixhawk yet")
            return False
        items = []
        for seq in range(cnt.count):
            m.mav.mission_request_int_send(m.target_system, m.target_component, seq, 0)
            it, t_end = None, time.time() + timeout
            while time.time() < t_end:
                it = m.recv_match(type="MISSION_ITEM_INT", blocking=True, timeout=timeout)
                if it is not None and it.seq == seq:
                    break
                it = None
            if it is None:
                logging.warning("mission download failed at item %d", seq)
                return False
            items.append(it)
        m.mav.mission_ack_send(m.target_system, m.target_component,
                               mavutil.mavlink.MAV_MISSION_ACCEPTED, 0)
        for idx in range(len(items) - 1, -1, -1):   # last NAV_WAYPOINT (16) / NAV_LAND (21) with coordinates
            it = items[idx]
            if it.command in (16, 21) and (it.x or it.y):
                self.dlat, self.dlon = it.x / 1e7, it.y / 1e7
                logging.info("delivery point from mission item %d: %.7f, %.7f",
                             it.seq, self.dlat, self.dlon)
                # Sanity checks on the mission itself (warnings only):
                self.precland = (it.command == 21 and int(it.param2) == 1)
                if it.command == 21:
                    if int(it.param2) == 1:
                        logging.info("LAND item: opportunistic precision landing is ENABLED")
                    else:
                        logging.warning("LAND item param2=%d: precision landing is NOT enabled in this "
                                        "mission (set it to 1 = opportunistic)", int(it.param2))
                    prev = items[idx - 1] if idx > 0 else None
                    hold = prev.param1 if prev is not None and prev.command in (16, 19) else 0
                else:
                    logging.warning("last mission item is a waypoint, not a LAND item")
                    hold = it.param1
                if hold < SEARCH_TIMEOUT_S:
                    logging.warning("only %.0f s of hold before landing but the marker search can take %.0f s "
                                    "- add a hold of at least %.0f s at the delivery point",
                                    hold, SEARCH_TIMEOUT_S, SEARCH_TIMEOUT_S + 5)
                return True
        logging.warning("mission has no waypoint/land item with coordinates")
        return False

    def dist_to_delivery(self):
        if self.lat is None or self.dlat is None:
            return None
        return dist_m(self.lat, self.lon, self.dlat, self.dlon)


# =============================== MAIN LOOP ============================
def run(args):
    px = Pixhawk()
    px.bench = args.force_approach
    cam = MarkerDetector()
    grip = Gripper(enabled=not args.no_gripper)
    tl = TrialLog()
    try:
        _run(args, px, cam, grip, tl)
    except Exception as e:
        logging.exception("script crashed")
        px.status("SCRIPT ERROR %s" % type(e).__name__, mavutil.mavlink.MAV_SEVERITY_CRITICAL)
        tl.summary["outcome"] = "SCRIPT_ERROR"
        raise
    finally:
        tl.close()


def _run(args, px, cam, grip, tl):
    state = S.WAIT_APPROACH
    search_start = 0.0
    streak = 0
    last_seen = 0.0
    last_offset = None          # (ax, ay, dist) of last good detection
    marker_lost_in_descent = False
    ground_since = None

    def go(new):
        nonlocal state
        logging.info("STATE %s -> %s", state.name, new.name)
        state = new
        tl.row(state, px, event="STATE_" + new.name)

    if not args.force_approach:
        px.load_mission_target()
    logging.info("ready. delivery=%s force=%s", (px.dlat, px.dlon), args.force_approach)
    px.poll()
    px.status("ready%s%s" % (" BENCH" if args.force_approach else "",
                             " NO-GRIP" if args.no_gripper else ""))
    tl.row(state, px, event="READY")
    was_armed = False
    last_status_log = 0.0
    last_nowp_warn = 0.0
    found_at = 0.0
    cam_fail_reported = False
    hits = deque(maxlen=CONFIRM_WINDOW)   # FIX: 1/0 per frame, sliding window instead of a strict streak
    late_confirm = False
    last_save = 0.0
    frame_dir = os.path.join(LOG_DIR, tl.name.replace(".csv", "_frames"))
    max_alt_seen = None                   # highest altitude (m) at which the marker was detected

    while state != S.DONE:
        px.poll()
        now = time.time()
        # Re-read the mission when the drone arms (the mission is final by then).
        if px.armed and not was_armed and state == S.WAIT_APPROACH and not args.force_approach:
            tl.row(state, px, event="ARMED")
            cam.open()          # FIX: open early so auto-exposure has settled before we reach the WP
            if px.load_mission_target():
                dwp = px.dist_to_delivery()
                px.status("mission loaded, WP %.0f m, GRIP %s" % (
                    dwp if dwp is not None else -1,
                    "OFF" if args.no_gripper or not px.precland else "ON"))
            else:
                px.status("NO DELIVERY POINT - no search", mavutil.mavlink.MAV_SEVERITY_WARNING)
        was_armed = px.armed
        d = px.dist_to_delivery()
        if px.armed and px.dlat is None and not args.force_approach and now - last_nowp_warn > 10:
            last_nowp_warn = now
            logging.warning("armed but no delivery point known - will not search or release")

        # ---------- WAIT_APPROACH ----------
        if state == S.WAIT_APPROACH:
            in_air = px.landed_state == LANDED_IN_AIR
            near = d is not None and d < APPROACH_RADIUS_M
            if args.force_approach or (px.armed and in_air and near):
                cam.open()
                search_start = time.time()      # start the clock after the camera is ready
                last_status_log = 0.0
                go(S.SEARCH)
                tl.summary["search_start_s"] = "%.2f" % tl.t()
                px.status("SEARCH started (%.1f m from WP)" % (d if d is not None else -1),
                          mavutil.mavlink.MAV_SEVERITY_NOTICE)
            else:
                tl.row(state, px)
                time.sleep(0.05)
                continue

        # ---------- vision (SEARCH / FOUND / NOT_FOUND while still in the air) ----------
        airborne = args.force_approach or px.landed_state == LANDED_IN_AIR
        look = state in (S.SEARCH, S.FOUND) or (
            state == S.NOT_FOUND and ALLOW_LATE_CONFIRM and airborne and ground_since is None)
        if look:
            det = cam.read()
            hits.append(1 if det is not None else 0)
            streak = sum(hits)                       # "streak" column now = hits in the window
            if cam.status == "camera read failed" and not cam_fail_reported:
                cam_fail_reported = True
                px.status("CAMERA READ FAILED", mavutil.mavlink.MAV_SEVERITY_CRITICAL)
            tl.row(state, px, det_tvec=cam.tvec if det is not None else None, streak=streak)
            # FIX: save frames so after the flight you can SEE what the camera saw
            if SAVE_FRAMES_S > 0 and cam.raw is not None and now - last_save >= SAVE_FRAMES_S:
                last_save = now
                try:
                    os.makedirs(frame_dir, exist_ok=True)
                    alt = "na" if px.lpos is None else "%.1f" % -px.lpos[2]
                    cv2.imwrite(os.path.join(frame_dir, "t%07.2f_%s_alt%s_%s.jpg" % (
                        tl.t(), state.name, alt, "HIT" if det is not None else "miss")), cam.raw)
                except Exception as e:
                    logging.warning("frame save failed: %s", e)
            if det is not None and px.lpos is not None:
                alt = -px.lpos[2]
                if max_alt_seen is None or alt > max_alt_seen:
                    max_alt_seen = alt
            if now - last_status_log >= 1.0:        # 1 Hz status so you can see what the camera sees
                last_status_log = now
                if det is not None:
                    fwd, right, down = cam_to_body(cam.tvec)
                    logging.info("seen: forward=%+.2f right=%+.2f down=%.2f m | yaw=%s | local=%s | streak %d/%d",
                                 fwd, right, down,
                                 "n/a" if px.yaw is None else "%.0f deg" % math.degrees(px.yaw),
                                 "n/a" if px.lpos is None else "(%.2f, %.2f, %.2f)" % px.lpos,
                                 streak, CONFIRM_FRAMES)
                else:
                    other = [] if cam.ids is None else cam.ids.flatten().tolist()
                    logging.info("%s%s", cam.status, f" (other IDs seen: {other})" if other else "")
            if args.show and cam.frame is not None:
                vis = cam.frame.copy()          # already has the teammate's drawings on it
                hh, ww = vis.shape[:2]
                cv2.drawMarker(vis, (ww // 2, hh // 2), (255, 255, 0), cv2.MARKER_CROSS, 30, 1)
                if det is not None:
                    fwd, right, down = cam_to_body(cam.tvec)
                    cv2.putText(vis, "forward %+.2f  right %+.2f  down %.2f m" % (fwd, right, down),
                                (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
                else:
                    cv2.putText(vis, cam.status, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
                cv2.imshow("delivery camera (q = close)", vis)
                cv2.waitKey(1)
            if det is not None:
                last_seen = now
                last_offset = det
                # FIX: once FOUND, stream on EVERY detection (before, one missed frame stopped the
                # stream until 5 more in a row arrived). Before FOUND, confirm with N of the last M frames.
                if state == S.FOUND or streak >= CONFIRM_FRAMES:
                    sent = px.send_landing_target(cam.tvec)
                    if state in (S.SEARCH, S.NOT_FOUND):
                        late_confirm = state == S.NOT_FOUND
                        logging.info("marker confirmed%s (LANDING_TARGET sent: %s)",
                                     " LATE (during descent)" if late_confirm else "", sent)
                        go(S.FOUND)
                        found_at = now
                        ground_since = None
                        ttc = now - search_start
                        fwd, right, down = cam_to_body(cam.tvec)
                        tl.summary.update(confirm_s="%.2f" % tl.t(), time_to_confirm_s="%.2f" % ttc,
                                          marker_lost="no")
                        tl.row(state, px, det_tvec=cam.tvec, streak=streak,
                               event="MARKER_CONFIRMED_LATE" if late_confirm else "MARKER_CONFIRMED")
                        px.status("MARKER %s %.1fs f%+.1f r%+.1f" % (
                                  "LATE" if late_confirm else "CONFIRMED", ttc, fwd, right),
                                  mavutil.mavlink.MAV_SEVERITY_NOTICE)
                        if not sent:
                            px.status("LANDING_TARGET NOT SENT (no pos)",
                                      mavutil.mavlink.MAV_SEVERITY_WARNING)
            else:
                if state == S.FOUND and now - last_seen > LOST_AFTER_S and not marker_lost_in_descent:
                    # Stop streaming; PX4 falls back to a normal landing after PLD_BTOUT.
                    marker_lost_in_descent = True
                    tl.summary["marker_lost"] = "yes"
                    tl.row(state, px, event="MARKER_LOST")
                    logging.warning("marker LOST (last offset %s) - no more LANDING_TARGET, "
                                    "landing continues", last_offset)
                    px.status("MARKER LOST - landing continues", mavutil.mavlink.MAV_SEVERITY_WARNING)

            if state == S.SEARCH and now - search_start > SEARCH_TIMEOUT_S:
                logging.warning("marker NOT found within %.0fs - normal landing%s", SEARCH_TIMEOUT_S,
                                ", still looking during descent" if ALLOW_LATE_CONFIRM else ", no release")
                go(S.NOT_FOUND)
                px.status("NOT FOUND in %.0fs%s" % (SEARCH_TIMEOUT_S,
                          " - still looking" if ALLOW_LATE_CONFIRM else " - no release"),
                          mavutil.mavlink.MAV_SEVERITY_WARNING)

        # ---------- landing detection (FOUND / NOT_FOUND) ----------
        if state in (S.FOUND, S.NOT_FOUND):
            if state == S.NOT_FOUND:
                tl.row(state, px)
            on_ground = px.landed_state == LANDED_ON_GROUND or (
                not px.armed and px.landed_state is not None and px.landed_state != LANDED_IN_AIR)
            if args.force_approach:
                # bench: pretend we landed --bench-hold seconds after the marker was confirmed
                on_ground = state == S.NOT_FOUND or now - found_at >= args.bench_hold
            if on_ground:
                if ground_since is None:
                    tl.row(state, px, event="ON_GROUND")
                ground_since = ground_since or now
            else:
                ground_since = None

            if ground_since and now - ground_since >= LANDED_SETTLE_S:
                tl.summary["dist_to_wp_at_landing_m"] = "" if d is None else "%.2f" % d
                tl.summary["last_offset"] = "" if last_offset is None else \
                    "ax=%.3f ay=%.3f dist=%.2f" % last_offset
                if state == S.FOUND:
                    close_enough = args.force_approach or (d is not None and d <= RELEASE_MAX_DIST_M)
                    # The mission decides: release only if its LAND item has precision landing ON
                    # (param2 = 1). Missions with precision landing off (route/detection tests, return
                    # flight, Test 2 box) never release. Bench mode (--force-approach) is not gated.
                    mission_allows = args.force_approach or px.precland is True
                    if close_enough and not mission_allows:
                        status = "NOT_DELIVERED_PRECLAND_OFF"
                        logging.info("NOT releasing: mission LAND item has precision landing off")
                        px.status("NO RELEASE: precland off in mission", mavutil.mavlink.MAV_SEVERITY_NOTICE)
                    elif close_enough:
                        if late_confirm:
                            status = "DELIVERED_LATE_CONFIRM"
                        else:
                            status = "DELIVERED_MARKER_LOST" if marker_lost_in_descent else "DELIVERED_PRECISION"
                        try:
                            grip.release()
                        except Exception as e:
                            logging.exception("gripper release failed")
                            px.status("RELEASE FAILED %s" % type(e).__name__,
                                      mavutil.mavlink.MAV_SEVERITY_CRITICAL)
                            status = "RELEASE_FAILED"
                        else:
                            tl.summary["released"] = "no (--no-gripper)" if args.no_gripper else "yes"
                            px.status("RELEASED" if not args.no_gripper else "RELEASE SKIPPED (no-gripper)",
                                      mavutil.mavlink.MAV_SEVERITY_NOTICE)
                        logging.info("%s dist_to_waypoint=%s last_offset=%s", status, d, last_offset)
                    else:
                        status = "NOT_DELIVERED_FAR"
                        logging.error("landed %.1f m from waypoint - NOT releasing", d if d else -1)
                        logging.info("NOT_DELIVERED (landed away from delivery point)")
                        px.status("NO RELEASE: landed %.0f m from WP" % (d if d else -1),
                                  mavutil.mavlink.MAV_SEVERITY_WARNING)
                else:
                    status = "NOT_DELIVERED_NO_MARKER"
                    logging.info("NOT_DELIVERED (no marker)")
                    px.status("NO RELEASE: no marker", mavutil.mavlink.MAV_SEVERITY_NOTICE)
                tl.summary["outcome"] = status
                tl.summary["max_alt_marker_seen_m"] = "" if max_alt_seen is None else "%.1f" % max_alt_seen
                tl.row(state, px, event=status)
                go(S.DONE)

        time.sleep(0.01)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--no-gripper", action="store_true", help="log instead of releasing")
    ap.add_argument("--force-approach", action="store_true", help="bench test: skip GPS/airborne checks")
    ap.add_argument("--bench-hold", type=float, default=3.0,
                    help="with --force-approach: seconds of streaming before the fake landing (default 3)")
    ap.add_argument("--show", action="store_true", help="bench: show a live camera window (needs a desktop)")
    ap.add_argument("--test-gripper", action="store_true", help="release the gripper once (no MAVLink) and exit")
    args = ap.parse_args()
    setup_logging()
    if args.test_gripper:
        input("Gripper test (NO package loaded!): press Enter to run close -> open -> close "
              "(Ctrl+C to cancel)... ")
        Gripper(enabled=True).test_cycle()
    else:
        run(args)

# ----------------------------- BENCH NOTES ----------------------------
# 1. Sign check: with the drone level and its nose pointing away from you, put the marker in
#    FRONT of the nose -> "forward" must be positive; marker to the drone's RIGHT -> "right"
#    must be positive. If not, set CAM_YAW_DEG to how the camera image is rotated vs the nose.
# 2. In the QGC MAVLink Console: `listener landing_target_pose` should show values that follow
#    the marker (x_rel north, y_rel east) while the script runs with --bench-hold 60.
# 3. PX4's docs require LANDING_TARGET.frame = MAV_FRAME_LOCAL_NED (used here). Whether your
#    firmware build includes the landing target estimator depends on the board / PX4 version.