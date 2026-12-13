# Pre-competition Checklist

Before each competition, there are many things we need to check on the robot during the week leading up to competition. This helps prevent issues from showing up at the worst times.

## Administrative

 - [ ] All controller mappings up to date
 - [ ] Check the driver station for Windows and NI updates
 - [ ] Prepare Driver Station setup including camera port forwarding for field calibration
 - [ ] Write down list of all field measurements needed during calibration

## Robot tasks

 - [ ] Auto routine selector tested with all routines
 - [ ] All sensors tested
 - [ ] Update WPILib and vendor libraries to the latest versions
 - [ ] Assign static IP addresses for the RoboRIO and all coprocessors

## Code quality

 - [ ] Run robot code for ~15min without restarting
 - [ ] Check that there are no/minimal unexpected loop overruns
 - [ ] Use the driver station and VisualVM to check RoboRIO CPU and memory usage (should be stable)
 - [ ] Check the aborts on the routines so we never get stuck
 - [ ] Check CAN bus utilization with the Driver Station. If > ~80%, consider slowing down status frame updating for subsystems that don't need it.

## Logging

 - [ ] Ensure every subsystem has its Trackables enabled
 - [ ] Collect a log file that emulates a match from driver practice
 - [ ] Give example log file to strategy programming
 - [ ] Run our log analysis tools on the example log file to ensure compatibility
 - [ ] Add dashboard logging for relevant trackable values (INFO or lower unless needed for every match)
