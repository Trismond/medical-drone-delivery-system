#!/usr/bin/env python3
"""
Build the demo delivery mission as a QGroundControl .plan file.

Mission (all altitudes relative to the takeoff point):
  1. TAKEOFF            to CRUISE_ALT at the takeoff spot
  2. (optional) WAYPOINTs along the route at CRUISE_ALT   (--via LAT LON, repeatable)
  3. WAYPOINT           over the marker at CRUISE_ALT      (arrive high and safe)
  4. WAYPOINT           over the marker at SEARCH_ALT, HOLD seconds   (Pi searches here)
  5. LAND               on the marker, param2 = 1 (opportunistic precision landing)
  -> Pi releases the bottle on the ground if the marker was confirmed.

Usage (on the laptop, plain Python 3, no extra packages):
  python3 make_plan.py --home 38.5612345 -121.4234567 --marker 38.5613456 -121.4232109
  python3 make_plan.py --home ... --marker ... --via 38.56125 -121.42330 --search-alt 3.5
Then in QGC: Plan view -> File -> Open -> demo_delivery.plan -> Upload.
"""
import argparse
import json
import math
import sys

CRUISE_ALT = 10.0     # m, transit altitude (clear of trees / people)
SEARCH_ALT = 3.0      # m, hover height over the marker (from the ground range test)
HOLD_S = 30.0         # s, hover over the marker; must be longer than SEARCH_TIMEOUT_S on the Pi
ACCEPT_RADIUS = 1.0   # m, waypoint acceptance radius
MIN_HOME_DIST = 10.0  # m, takeoff spot must be outside the Pi's 5 m search radius (with margin)


def dist_m(lat1, lon1, lat2, lon2):
    dlat = math.radians(lat2 - lat1)
    dlon = math.radians(lon2 - lon1) * math.cos(math.radians((lat1 + lat2) / 2))
    return 6371000.0 * math.hypot(dlat, dlon)


def item(seq, command, params, alt):
    return {
        "AMSLAltAboveTerrain": None,
        "Altitude": alt,
        "AltitudeMode": 1,          # relative to home
        "autoContinue": True,
        "command": command,
        "doJumpId": seq,
        "frame": 3,                 # MAV_FRAME_GLOBAL_RELATIVE_ALT
        "params": params,
        "type": "SimpleItem",
    }


def check_latlon(lat, lon, name):
    if not (-90 <= lat <= 90 and -180 <= lon <= 180) or (lat == 0 and lon == 0):
        sys.exit("bad %s coordinates: %s, %s" % (name, lat, lon))


ap = argparse.ArgumentParser(description="Build the delivery demo mission (.plan for QGC)")
ap.add_argument("--home", nargs=2, type=float, required=True, metavar=("LAT", "LON"),
                help="takeoff spot (where the drone sits when you arm)")
ap.add_argument("--marker", nargs=2, type=float, required=True, metavar=("LAT", "LON"),
                help="ArUco marker position (read with the drone sitting ON the marker)")
ap.add_argument("--via", nargs=2, type=float, action="append", default=[], metavar=("LAT", "LON"),
                help="optional route waypoint at cruise altitude (repeat for more)")
ap.add_argument("--cruise-alt", type=float, default=CRUISE_ALT)
ap.add_argument("--search-alt", type=float, default=SEARCH_ALT)
ap.add_argument("--hold", type=float, default=HOLD_S)
ap.add_argument("-o", "--out", default="demo_delivery.plan")
args = ap.parse_args()

hlat, hlon = args.home
mlat, mlon = args.marker
check_latlon(hlat, hlon, "home")
check_latlon(mlat, mlon, "marker")
for v in args.via:
    check_latlon(v[0], v[1], "via")

d_home = dist_m(hlat, hlon, mlat, mlon)
if d_home < MIN_HOME_DIST:
    sys.exit("takeoff spot is only %.1f m from the marker - move it at least %.0f m away "
             "(the Pi would start searching right after takeoff)" % (d_home, MIN_HOME_DIST))
if d_home > 500:
    sys.exit("marker is %.0f m from home - that looks like a typo in the coordinates" % d_home)
if args.search_alt < 1.5 or args.search_alt > args.cruise_alt:
    sys.exit("search altitude must be between 1.5 m and the cruise altitude")
if args.hold < 20:
    print("WARNING: hold %.0f s is short - the Pi search needs time (recommend >= 25 s)" % args.hold)

NAN = None   # QGC writes NaN (e.g. "keep current yaw") as null in .plan files
items = []
seq = 1
items.append(item(seq, 22, [0, 0, 0, NAN, hlat, hlon, args.cruise_alt], args.cruise_alt)); seq += 1
for vlat, vlon in args.via:
    items.append(item(seq, 16, [0, ACCEPT_RADIUS, 0, NAN, vlat, vlon, args.cruise_alt], args.cruise_alt)); seq += 1
items.append(item(seq, 16, [0, ACCEPT_RADIUS, 0, NAN, mlat, mlon, args.cruise_alt], args.cruise_alt)); seq += 1
items.append(item(seq, 16, [args.hold, ACCEPT_RADIUS, 0, NAN, mlat, mlon, args.search_alt], args.search_alt)); seq += 1
items.append(item(seq, 21, [0, 1, 0, NAN, mlat, mlon, 0], 0)); seq += 1   # param2 = 1: opportunistic precland

plan = {
    "fileType": "Plan",
    "geoFence": {"circles": [], "polygons": [], "version": 2},
    "groundStation": "QGroundControl",
    "mission": {
        "cruiseSpeed": 5,
        "firmwareType": 12,         # PX4
        "globalPlanAltitudeMode": 1,
        "hoverSpeed": 3,
        "items": items,
        "plannedHomePosition": [hlat, hlon, 0],
        "vehicleType": 2,           # multirotor
        "version": 2,
    },
    "rallyPoints": {"points": [], "version": 2},
    "version": 1,
}
with open(args.out, "w") as f:
    json.dump(plan, f, indent=4)

print("wrote %s" % args.out)
print("  home -> marker: %.1f m" % d_home)
names = {22: "TAKEOFF", 16: "WAYPOINT", 21: "LAND (precland=1)"}
for it in items:
    p = it["params"]
    extra = ("  hold %.0f s" % p[0]) if it["command"] == 16 and p[0] else ""
    print("  %d. %-18s %.7f, %.7f  alt %.1f m%s" % (it["doJumpId"], names[it["command"]],
                                                     p[4], p[5], it["Altitude"], extra))