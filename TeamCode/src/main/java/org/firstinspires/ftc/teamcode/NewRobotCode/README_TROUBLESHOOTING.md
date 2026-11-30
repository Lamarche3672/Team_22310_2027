# Turret AprilTag Tracking Troubleshooting

Start with **State**, **Selected tx (deg)**, **Turret command**, and the two **Servo command** readings. Keep the shooter empty. If the servos fight, buzz continuously, or pull on the camera cable, release the bumper and stop the test. Turn off robot power before adjusting the linkage.

For wiring, camera settings, and calibration, see the [setup guide](README.md).

## The OpMode is missing or fails at INIT

| Symptom | What to check |
| --- | --- |
| **New Turret - AprilTag Tracking** is missing | Check the Android Studio build and redeploy the Robot Controller app. Look under TeleOp for the exact name. |
| INIT names `turretServo1` or `turretServo2` in an error | Check the active configuration for both matching names on separate **Servo** ports. The old `turret` motor entry is no longer used for this OpMode. |
| INIT names `limelight` in an error | Check the blue USB port and data cable. Wait for the camera to boot and check that the active configuration has an **Ethernet Device** named `limelight`. [Limelight 3A FTC quick start](https://docs.limelightvision.io/docs/docs-limelight/getting-started/limelight-3a#5-setup-process) |

## Read the State line

| State | What it means and what to do |
| --- | --- |
| **Enter servo calibration** | One or more positions are missing or out of range, or a servo's center is outside its left-to-right interval. Check all six values. Each center must be strictly between its two endpoints, in either numeric order. |
| **Hold gamepad 1 left bumper** | Make sure the controller is assigned to gamepad 1, press **START**, and hold its upper left bumper. |
| **Waiting for selected tag** | The OpMode has no fresh horizontal angle for `TARGET_TAG_ID`. Compare **Selected tag** with **Visible tag** and check the camera. |
| **Centered** | The horizontal error is within `DEADBAND_DEG`. To test motion, move the tag farther off-center. |
| **Tracking** | The OpMode can advance the turret command when it receives a new frame. Watch the physical turret and compare it with the command readings. |
| **Travel limit** | The position command reached an endpoint and the tag is asking for farther travel in that direction. Move the tag inward. Check calibration if the stop happens sooner than expected. |

## Camera and tag problems

- **Selected tx shows `NaN` with another tag visible.** Check `TARGET_TAG_ID`. Also check the ID filter if the intended tag fails to appear.
- **The web preview sees the tag but the Driver Station does not.** Check that `PIPELINE` matches the preview slot and **Ignore NetworkTables Index** is cleared. Check that the camera is connected to the Control Hub and the OpMode has passed START. [Pipeline setup](https://docs.limelightvision.io/docs/docs-limelight/getting-started/pipelines)
- **The tag disappears only while turning.** Look for motion blur, a tag leaving the frame, or a cable that tugs on the connector. Try viewing the full tag at rest before adjusting exposure. A missing or stale target should stop new position commands. [Limelight AprilTag settings](https://docs.limelightvision.io/docs/docs-limelight/pipeline-apriltag/apriltags)

## Servo movement problems

| Symptom | What to check |
| --- | --- |
| Both servos turn together, but the angle gets farther from zero | Release the bumper and flip `TURN_SIGN`. Redeploy and retry from center. |
| The servos fight each other or bind mid-travel | Stop. With the linkage disengaged, check that both calibration rows match the same physical left, center, and right marks. A mirrored servo may need its higher value at the left. If both ends line up but the middle binds, check the geometry before driving the linked servos again. |
| Both commands change, but one servo stays still | Verify the name-to-port mapping, connector, servo power, and position mode. With the linkage disengaged, test that servo individually using a known-good port and a small position change. |
| The servo keeps spinning instead of stopping at a commanded angle | Stop and confirm the model and operating mode. This OpMode is written for position servos. |
| The turret jumps when you first press the bumper | The first valid tracking command moves both servos to their calibrated center. Check the center values and put the mechanism at that mark before enabling tracking. |
| The turret moves a little after you release the bumper or lose the tag | The code has stopped sending updates. A positional servo can still finish reaching its last commanded position. Check that the displayed commands stop changing. |
| The turret jitters or overshoots | If jitter started after adding D, put `KD` back to zero. With stable vision and aligned servos, try lowering `KP` if it still oscillates. |
| The code shows **Centered**, but the shooter points off the bucket | This test aligns the camera horizontally with the chosen tag. Check the camera mount and verify your chosen tag before using `GOAL_TX_DEG` to correct a consistent horizontal offset. Bucket aim also depends on where that tag sits relative to the opening. |

If the issue persists, record the visible and selected IDs, **State**, **Selected tx (deg)**, and all three position commands. Include the six calibration values so someone else can reproduce the test.
