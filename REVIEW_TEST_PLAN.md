# 2027 migration review test plan

- Verify each autonomous mode starts from the selected and correctly mirrored pose; verify subsequent paths do not reset odometry. Check the delay and both field sides on both alliances.
- Exercise trench alignment on both alliances and confirm driver inputs cancel it as expected.
- Verify controller bindings work on first teleop entry and after switching modes without duplicate scheduling; check intake release and scoring together.
- Check the drivetrain simulation responds to velocity and steering commands and compare the behavior with the previous implementation.
- Verify camera log entries are present after the first frame and that replay reconstructs target data correctly for varying target counts.
- Check alerts have distinct IDs and activate and clear for the corresponding faults.
- Confirm characterization produces usable data with the current SysId workflow before running it on hardware.
- Check driver station and dashboard values, log recording, and replay with the 2027 libraries.

## Verified during review cleanup

- A separate NetworkTables client updated `/Pre-match/Wait Time`, selected the autonomous mode, and changed the field side. The robot honored a 0.2-second autonomous delay and returned the immediate command when the delay was zero.
- Simulation published the field at `/Telemetry/Field/Robot`, alerts under `/AdvantageKit/RealOutputs/Alerts`, and the selected alliance under `/AdvantageKit/RealOutputs/Pre-match/Alliance Selected`; the Elastic layout now uses those paths.
- The shared clock matches AdvantageKit's nanosecond timestamp converted to seconds. Odometry uses the same monotonic time base with CAN latency subtracted.
- The temporary integration test passed and was deleted afterward. No test source files are retained. The remaining hardware and field checks above still apply.
