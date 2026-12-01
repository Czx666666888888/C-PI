# OPS heading feedback for motion

2026-12-01. Hardware motion: UNVERIFIED. No flashing performed.

In CPI_OPS_NAV_ENABLE=1, StartTask02 skips BMI088 gyro calibration and periodic
motion sampling and disables its yaw feedback. StartTask04 remains the sole
velocity target owner. The OPS packet yaw (the upstream heading described by the
user as HW101/HWT101) drives the existing navigation heading P controller.
The received 14-byte packet contains X, Y and yaw; no independent yaw-rate field
is available. Encoder body-speed feedback and per-wheel PI remain active.

chassis_update also excludes BMI088 rate feedback, heading integration and the
unused local odometry integration whenever external pose control is enabled.
Historical non-OPS mode retains gyro sampling without startup calibration.
BMI088 device initialization in main is retained; its measurements do not
participate in OPS motion correction. No pins, motor parameters or CubeMX changes.

The existing startup selection in main still requests world +Y at 0.05 m/s for
3000 ms after KEY, ready and fresh OPS. The legacy gyro_straight API names remain.
This test does not hold XY position. No changes to its speed or duration.

Communication protections remain: CRC/frame validation, fresh pose requirement,
150 ms pose timeout, 40 ms controller lease, UART fault cancellation, no automatic
resume after link recovery, and bounded goal/correction duration.

Validation commands (from firmware):

- python -m unittest discover -s ../tests/firmware -p test_ops_navigation.py -v
  Result: 23 passed, including CRC, malformed frames, link loss and goal timeouts.
- python -m unittest discover -s ../tests/firmware -p test_ops_wiring.py -v
  Result: 4 passed, including actual task ownership and UART routing.
- python -m unittest discover -s ../tests/firmware -p test_chassis_direction.py -v
  Result: 3 passed, including forward, lateral and yaw mapping.
- ../tools/build_firmware.ps1
  Result: ARMCC 5.06u7 rebuild, 0 Errors / 14 Warnings; Code 48636,
  RO-data 1368, RW-data 1088, ZI-data 29424 bytes.
  Log: ../.local/keil-20261201-223414-838.log.

The build used the current workspace, including pre-existing local main/project
edits. Those unrelated edits are not included in this task commit. Host tests
use synthetic data and do not establish physical heading direction, latency,
traction or correction accuracy. These remain UNVERIFIED.

Follow-up: removed the BMI088 gyro calibration implementation, public declaration,
startup call and calibration-only bias storage.
Legacy gyro feedback now uses the raw gyro rate; OPS motion remains independent
of BMI088. Physical motion remains UNVERIFIED.

Follow-up validation: reran test_ops_navigation.py (23 passed) and
test_ops_wiring.py (4 passed) using the unittest discover commands above.
Keil rebuild via ../tools/build_firmware.ps1: 0 Errors / 14 Warnings,
Code 48628, RO-data 1368, RW-data 1084, ZI-data 29428 bytes.
Log: ../.local/keil-20261201-223918-495.log.
Source search for chassis_gyro_calibrate and g_gyro_wz_bias in Core/Lib: no matches.
