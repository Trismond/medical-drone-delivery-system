# Test results

Source: PX4 flight logs 133 to 175 (Oct 25 to Dec 6, 2026) and the team's end-of-project report.

## Setup

- 43 logs in total: 16 manual RC flights, and 27 mission starts. 21 of the mission starts took off, and 20 of those landed and disarmed on their own.
- Logs 168 to 175 (Dec 6) are the only flights with the Raspberry Pi delivery script running. They were flown in an open field in daylight, with no rain and no power lines or trees near the flight path.
- Each mission was uploaded and started from QGroundControl. The drone took off, flew to a delivery waypoint 1 to 32 m from the launch point, held at 1.2 to 6.1 m while the Pi searched for the ArUco marker, and landed at the delivery point.
- The marker was absent in logs 168 to 171 and placed flat at the delivery point in logs 172 to 175.
- The gripper was disabled in flight for safety (the script reported `GRIP OFF`), so release was tested on the bench.
- Landing errors are measured against the planned LAND point by GPS/EKF estimate, not by tape measure.

## Device test plan

| ID | Test | Pass rule | Result | P/F |
|:--|:--|:--|:--|:--:|
| 0 | Manual RC flight | Lifts off, responds to sticks, ends safely | 16/16 airborne, up to 56 s and 4.1 m. Roll attitude failures logged in 4 flights, 3 of them after the kill switch | P |
| 1 | GPS quality (M10N), Dec 6 flights | 3D fix throughout, HDOP < 5.0, EPH ≤ 3.0 m | 8/8; ≥ 29 satellites, HDOP ≤ 0.66, EPH ≤ 0.51 m | P |
| 2 | Autonomous takeoff and climb | ≥ 75% of mission starts | 21/27 (78%); Dec 6: 8/8. The other 6 were refused safely on the ground | P |
| 3 | Navigation to the delivery point | Nearest approach ≤ 3.0 m, no pilot takeover | 21/21; worst 1.34 m | P |
| 4 | Autonomous landing | Lands and disarms itself, within 3.0 m of the LAND point | 20/21; median 0.23 m, worst 1.45 m | P |
| 5a | Marker detection, marker present | Pi confirms within 15 s | 3/4; confirmed in 2.6 s (log 172); not found in log 175 | F |
| 5b | Marker detection, marker absent | Pi reports NOT FOUND, no release | 4/4 | P |
| 6 | Onboard autonomy (Pi 5 + Pixhawk 6X) | Pi loads mission, searches, reports to QGC with no input | 8/8 | P |
| 7 | Release mechanism, bench | Holds bottle closed, drops it cleanly when opened | 20/20 bench runs | P |

## Dec 6 flights

| Log | Delivery point (m) | Hold height (m) | Nearest approach (m) | Marker | Pi result | Landed and disarmed | Landing error (m) |
|:--|--:|--:|--:|:--|:--|:--|--:|
| 168 | 1 | 1.2 | 0.20 | Absent | Not found | Yes | 1.45 |
| 169 | 19 | 3.0 | 0.27 | Absent | Not found | Yes | 1.25 |
| 170 | 21 | 3.0 | 0.01 | Absent | Not found | Yes | 1.08 |
| 171 | 21 | 6.1 | 0.05 | Absent | Not found | Yes | 0.30 |
| 172 | 26 | 3.0 | 0.02 | Present | Confirmed, 2.6 s | No (see below) | n/a |
| 173 | 32 | 3.0 | 0.14 | Present | Found | Yes | 0.19 |
| 174 | 14 | 3.0 | 0.05 | Present | Found | Yes | 0.16 |
| 175 | 20 | 2.4 | 0.07 | Present | Not found | Yes | 0.13 |

## What went wrong

- **Log 172:** the Pi confirmed the marker, then lost it 3.6 s later and reported that landing continues. The drone touched down about 0.6 m from the waypoint and motor thrust dropped to idle, but the PX4 land detector never reported a landing. PX4 would not disarm, and the flight was ended manually.
- **Log 175:** the drone stayed within 0.4 m of the waypoint and nearly stationary for most of the 15 s search, so drift was not the cause. Marker placement relative to the GPS waypoint, lighting and camera angle are the most likely causes. I did not verify which one.
- **The 6 refused mission starts** (logs 149, 153, 163 to 165, 167): two had no valid mission loaded, three were an automatic pre-flight disarm, and one was an RC-loss and position-invalid failsafe. All ended disarmed with no damage, and none happened after the setup was corrected.
- **Log 162:** logged a roll attitude failure 2 s before touchdown but still landed on its own.

## Changes from the original test plan

The original plan called for 30 trials per test, 10 m waypoint missions, injected faults (low battery, link loss), and a precision landing on the marker followed by an in-flight release. These were not run. Missions were flown at 1.2 to 6.1 m so the camera could see the marker from the hold height. PX4 precision landing was not used.

## Dec 9 demo flight

In the public demo flight, the drone flew the delivery mission with the gripper enabled. The Pi detected the marker and the bottle was released, the first full delivery on the real drone. The flight log was not available for analysis when this was written, so it is not in the tables above. Still to confirm from the log: search time, landing distance, and whether PX4 used the Pi's landing target.

## Next steps

Improve detection at the hold height, fix the land-detection problem seen in log 172, and fly the full sequence with the gripper enabled.
