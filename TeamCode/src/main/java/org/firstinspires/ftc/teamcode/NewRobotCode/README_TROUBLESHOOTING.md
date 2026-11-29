# Turret AprilTag Tracking Troubleshooting

Start with **State**, **Selected tx (deg)**, **Ticks from center**, and **Motor power** on the Driver Station. Use **New Turret - AprilTag Tracking** and keep the shooter empty during testing. Release **gamepad 1 left bumper** and press **STOP** if the turret heads toward the frame or pulls on its cable.

For wiring, pipeline settings, and first-time encoder calibration, see the [setup guide](README.md).

## The OpMode is missing or fails during INIT

| Symptom | What to check |
| --- | --- |
| **New Turret - AprilTag Tracking** is missing | Check for Android Studio build errors. Deploy the current TeamCode to the Control Hub and look under TeleOp. The older **Turret April Tag Align** test is a different OpMode. |
| INIT fails with an error naming `turret` | In the active Driver Station configuration, check that the actual motor port is configured as a motor named `turret`. Check the hub and port number. |
| INIT fails with an error naming `limelight` | Check the data cable and blue USB port. Give the camera time to boot, rescan if necessary, and check that the active configuration has an **Ethernet Device** named `limelight`. [Limelight 3A FTC quick start](https://docs.limelightvision.io/docs/docs-limelight/getting-started/limelight-3a#5-setup-process) |

## Read the State line

| State | What it means and what to do |
| --- | --- |
| **Enter measured travel limits** | At least one limit has the wrong sign or is still zero. Set `MIN_TICKS` to the measured negative count and `MAX_TICKS` to the measured positive count, then redeploy. Camera telemetry still works in this state. |
| **Hold gamepad 1 left bumper** | Press **START**, make sure your controller is assigned to **gamepad 1**, and hold its upper left bumper. Power returns to zero when you release it. |
| **Waiting for selected tag** | The OpMode has no fresh angle for `TARGET_TAG_ID`. Compare **Selected tag** with **Visible tag** and use the camera checks below. |
| **Centered** | The angle is within `DEADBAND_DEG` of `GOAL_TX_DEG`. Zero motor power is expected here. Move the tag farther off-center to test motion. |
| **Tracking** | The code is attempting to correct the angle. Compare **Motor power** with **Ticks from center** to see whether the turret is responding. |
| **Travel limit** | The current command would move farther outward past a software limit. Move the tag toward the side that will pull the turret back inward. If the limit blocks motion early, check your center mark and measured tick limits. |

## Camera and tag checks

- **A different tag appears, but Selected tx stays `NaN`.** The camera is reporting an ID different from `TARGET_TAG_ID`. Use the intended tag, or change the constant and redeploy. Check the camera's ID filter if your intended tag never appears.
- **The Limelight web preview sees the tag, but the Driver Station shows no visible tags.** Check that `PIPELINE` matches the slot you tested and clear **Ignore NetworkTables Index** so Java can select it. Confirm the camera is plugged back into the Control Hub and the OpMode has passed START. The code rejects invalid frames, frames from a different pipeline, and results that have gone stale. [Limelight pipeline setup](https://docs.limelightvision.io/docs/docs-limelight/getting-started/pipelines) · [Limelight FTC programming guide](https://docs.limelightvision.io/docs/docs-limelight/apis/ftc-programming)
- **The tag drops out when the turret turns.** Watch the angle and check whether the whole tag stays in view. Test with the robot still, then test with slow turret motion. If the image blurs, try reducing exposure while keeping the tag detectable. If readings cut out only at certain turret angles, check cable slack and connector movement. Keep `MAX_FRAME_AGE_MS` at its default while you diagnose dropouts so the turret stops promptly when the reading freezes. [Limelight AprilTag settings](https://docs.limelightvision.io/docs/docs-limelight/pipeline-apriltag/apriltags)

## Motor, encoder, and aim checks

| Symptom | What to try |
| --- | --- |
| The turret turns away and the absolute angle grows | Release the bumper. Flip `TURN_SIGN`, redeploy, and retry briefly at the center. This changes the direction of the aiming command. |
| **Motor power** is nonzero but the turret barely moves | Check for binding and confirm the motor is wired to the configured port. If the mechanism is free and the command is below `MAX_POWER`, try a small increase in `KP` with `KD` at zero. If power is already around `0.15`, raising `KP` cannot increase the command beyond the cap. |
| The turret moves but **Ticks from center** stays fixed | Stop tracking. Check the encoder cable and confirm it is on the matching hub and port. Verify that the displayed count changes in both directions before relying on the travel limits. |
| Positive **Motor power** makes ticks decrease, or a limit allows outward motion | Stop and check the encoder direction and limit setup with the hardware team. The code expects positive power to increase ticks. Flipping `TURN_SIGN` changes how the turret aims but does not fix the motor-to-encoder relationship. |
| Travel limits work in one run and are shifted in the next | Stop the OpMode, physically return to the center mark, and press **INIT** again. Check that the count starts near zero there. Remeasure the limits if the mount, gearing, or cable routing changed. |
| The turret swings back and forth or jitters near center | Put `KD` back to zero if the problem started when you added D. With a steady tag reading, lower `KP` if the turret still oscillates. If a stationary tag's angle flickers around the edge of the deadband, check the camera mount and image first. A slightly wider `DEADBAND_DEG` can help after the reading is stable. |
| The turret keeps aiming a little to one side | Check that the camera is mounted firmly and points where you expect. `GOAL_TX_DEG` is the angle the code aims for. Once the mount is stable, a small change can correct a consistent horizontal offset in the test setup. `Centered` only reflects the selected tag's horizontal angle and does not confirm a shot will land in the bucket. |

If a symptom keeps coming back, record the **State**, selected and visible IDs, **Selected tx**, **Ticks from center**, and **Motor power** just before it happens. Include the current `PIPELINE`, `TARGET_TAG_ID`, both limits, `KP`, and `KD` so the next person can reproduce the test.
