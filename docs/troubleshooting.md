# Troubleshooting notes

Most of the capstone's difficulty was debugging: the drone refused to arm or flew wrong, and the cause was often not visible from the symptom. The rule I took away is to read logs and parameters before changing hardware.

| Symptom | How I narrowed it down | Cause | Fix |
|:--|:--|:--|:--|
| Drone flipped on takeoff, repeatedly | Analyzed PX4 flight logs (motors 1 and 2 were working harder than the others). Isolated each motor, then ran a propeller test | Motors were soldered to the wrong ESC channels | Remapped the output signals in software instead of re-soldering, and logged the change. Confirmed motor directions with a propeller test |
| Vibration | n/a | Wiring | Shortened and re-soldered the wires to reduce vibration. With the RC controller set up, this led to a successful flight |
| GPS worked on the bench but was not available on the drone | Traced it to PX4 GPS parameters | After a disconnect the flight controller kept searching on stale state instead of reacquiring. A wrong serial baud rate was a second fault | Changed the settings so the GPS starts a new connection after a disconnect, and corrected the baud rate |
| Telemetry radio problems | Checked the connector wiring against the Pixhawk baseboard documentation | Faults in the low-cost clone radios | Rewired the connector from the baseboard documentation and set up the 915 MHz SiK radios |
| Raspberry Pi not talking to the Pixhawk | n/a | UART links have to be wired TX to RX, with a common ground and no shared 5 V from the Pi | Wired TELEM2 as documented in [hardware-and-wiring.md](hardware-and-wiring.md) |
| Many errors when combining the code | Fixed one at a time | Three programs (GPS mission, camera detection, release) had each worked alone but were written separately | Combined them into one Pi script. With more time I would have merged them into one tested program earlier and started full-system flight tests sooner |

## Lessons

- Read the logs and parameters before touching the hardware.
- Test each subsystem alone, then integrate.
- Plan extra time for integration and for weather (testing was lost to rain in the last weeks).
- A land-detection failure (log 172) and unreliable marker detection from the hold height (3 of 4 flights) are the open problems; see [test-results.md](test-results.md).
