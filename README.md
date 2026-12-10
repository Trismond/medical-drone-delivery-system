# Medical Drone Delivery System ("Boiling Lobster")

Senior design capstone (CpE 191 / EEE 193B), California State University, Sacramento, 2026. Team 1, Boiling Lobsters.

An autonomous quadcopter built to fly a GPS waypoint mission to a delivery point, search for an ArUco marker with a camera, land, and release a small pill-bottle payload. A Pixhawk 6X running PX4 flies the drone. A Raspberry Pi 5 runs the camera, the marker search and the gripper.

![Drone with gripper and bottle](images/01-drone-with-payload.jpg)

[Demo video (Google Drive)](https://drive.google.com/file/d/1EYISl1mf0axtyO0RxihLnuRGJNYggNLg/view?usp=sharing)

## Where the project stands

Results come from 37 flights logged in PX4 (Oct 25 to Dec 6, 2026): 16 manual and 21 autonomous. The final eight missions (Dec 6) were the only ones with the Pi delivery script running. Positions are GPS/EKF estimates from the logs, not tape measurements, and several tests have only 4 to 8 trials, so these numbers describe what the prototype did in this test campaign. They are not a statistical success rate.

| Capability | Result | Status |
|:--|:--|:--|
| Manual (RC) flight | 16/16 flights | Met |
| Autonomous takeoff from a QGC mission | 21/27 starts; the other 6 were refused safely on the ground; 8/8 on Dec 6 | Met |
| GPS navigation to the delivery point | 21/21 within 3 m, worst 1.34 m | Met |
| Autonomous landing at the delivery point | 20/21, median error 0.23 m, worst 1.45 m | Met |
| Pi script runs unattended | 8/8 flights | Met |
| No false detection / no release without a marker | 4/4 flights | Met |
| Gripper release (bench, with bottle) | 20/20 runs | Met on bench |
| Marker found from the hold position | 3/4 flights | Partly met |
| Precision landing on the marker | Not run | Not demonstrated |
| Full delivery with bottle release | 1 flight (Dec 9 demo): marker detected and bottle released | Demonstrated once |
| Low-battery and link-loss responses | Configured in PX4, not flown | Not demonstrated |

**Dec 9 demo update:** in the public demo flight, the drone flew the mission, detected the marker, and released the bottle. This is one flight. Its log has not yet been analyzed, so it is not included in the numbers above. It is still unconfirmed whether PX4 precision-landed on the marker or landed normally near it. Details and per-flight data are in [docs/test-results.md](docs/test-results.md).

## How it works

```mermaid
flowchart LR
    QGC[QGroundControl<br/>mission upload + monitoring] -- SiK 915 MHz --> PX[Pixhawk 6X<br/>PX4: arms, flies, lands]
    PX -- MAVLink / TELEM2 --> PI[Raspberry Pi 5<br/>delivery script]
    CAM[USB camera] --> PI
    PI -- GPIO18 PWM --> GRIP[Servo gripper]
    GPS[M10N GPS] --> PX
```

- **PX4 does all flying.** The Pi never arms the drone or changes flight mode, so a Pi crash cannot command the motors.
- **Mission:** takeoff, cruise to the delivery point, hover at search altitude, then LAND with opportunistic precision landing enabled. [`software/make_plan.py`](software/make_plan.py) generates the QGroundControl `.plan` file from home and marker coordinates.
- **Delivery script:** [`software/drone_delivery.py`](software/drone_delivery.py) runs on the Pi.
  - It waits for arming, reads the delivery waypoint from the mission, and starts a 15 s ArUco search once the drone is within 5 m of it.
  - A marker counts as confirmed after 4 detections in the last 8 frames. The script then streams `LANDING_TARGET` to PX4.
  - The gripper opens only if the marker was confirmed, the drone is on the ground, it is close to the waypoint, and the mission's LAND item has precision landing enabled.
  - It reports progress to QGroundControl as `DLV:` status messages and writes a CSV log per trial, plus saved camera frames for review.
  - **Not flight-validated:** the `LANDING_TARGET` path. None of the 43 flight logs contains a landing target from the Pi.
- **Bench testing:** `python3 drone_delivery.py --force-approach --no-gripper` skips the GPS and airborne checks so the search and confirm logic can be tested on a desk. `--test-gripper` cycles the gripper with no bottle loaded.

The camera and marker-pose module (`aruco_pose_camera.py`, written by teammate Michail Yarovoy) is imported by the script but is not included in this repo.

## Hardware

| Function | Component |
|:--|:--|
| Flight controller | Pixhawk 6X (PX4) |
| Companion computer | Raspberry Pi 5 |
| Camera | Inno Maker U20CAM-1080P (USB) |
| GPS | Holybro M10N |
| Frame / propulsion | S500 frame, four 900KV 3115 motors, 65A AM32 4-in-1 ESC, 6S battery |
| Telemetry | 915 MHz SiK radio |
| RC link | ELRS receiver (CRSF) |
| Release | SG90 servo with aluminum gripper claw, driven from Pi GPIO18 |

Wiring tables are in [docs/hardware-and-wiring.md](docs/hardware-and-wiring.md).

| | | |
|:--:|:--:|:--:|
| ![Top view](images/02-top-view.jpg) | ![Side view](images/03-side-view-landing-gear.jpg) | ![Companion computer](images/04-side-view-companion-computer.jpg) |
| Top view | Side view with landing gear | Raspberry Pi 5 and GPS mast |
| ![Camera mount](images/05-camera-mount-underside.jpg) | ![Pi mount](images/06-pi-mount-above-pixhawk.jpg) | ![ESC](images/07-esc-power-board.jpg) |
| USB camera on the frame | Pi on a 3D-printed standoff above the Pixhawk | 4-in-1 ESC power board |

## Debugging notes

Most of my time went into debugging: repeated flips, a GPS that dropped out, telemetry radios, and UART wiring. The symptom-to-cause-to-fix write-up is in [docs/troubleshooting.md](docs/troubleshooting.md).

## My role

I worked on GPS and navigation, mission planning, and later flight testing and system integration.

- Configured the M10N as the primary GPS and fused it with the Pixhawk's IMU in EKF2.
- Wrote the autonomous mission plan and the safety approach plan, and tested them in PX4 SITL simulation.
- Validated the full system in hardware-in-the-loop (HITL) testing before any autonomous flight.
- Set up PX4 failsafes (land on GPS loss, low battery or RC link loss; return to launch for other faults). These were configured but not flight-tested.
- Hardware debugging: cabling, motor calibration, RC setup, flight-log analysis, GPS and radio fixes.
- Integrated the three subsystem programs (GPS mission, camera detection, release) into the Pi delivery script. Integration and flight tests went slower than planned because the pieces had been written separately.

`drone_delivery.py` and `make_plan.py` were developed with AI assistance and tested by me on the bench and in flight.

## Team

- Tris Giang: GPS and navigation, mission planning, integration, flight testing
- Michail Yarovoy: camera calibration and ArUco marker detection
- William Sedykh: flight stabilization and drone hardware
- Sydney Riley: release mechanism and hardware

Instructor: Neal Levine.

## Repository layout

```
software/   delivery script (Pi) and mission-plan generator
docs/       test results, hardware and wiring, troubleshooting notes
images/     build photos
```
