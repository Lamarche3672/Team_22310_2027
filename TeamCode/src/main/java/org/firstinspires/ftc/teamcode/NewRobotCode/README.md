# Turret AprilTag Tracking Setup

Use this guide to configure the Limelight 3A and run **New Turret - AprilTag Tracking** for the first time. The OpMode turns the turret toward one AprilTag while you hold **gamepad 1 left bumper**. This is an aiming test. It does not run the shooter or feeder.

If a test fails, use the [troubleshooting guide](README_TROUBLESHOOTING.md).

## 1. Connect and configure the hardware

1. With robot power off, mount the Limelight firmly on the moving turret. Aim it so the whole tag fits in the camera view at your test distance. Route its USB cable with enough slack for the turret to turn in both directions without pulling or rubbing.
2. Plug the turret motor and its encoder into matching motor and encoder ports on the same REV Hub. Note the port number. Connect the Limelight 3A to the Control Hub's blue USB 3.0 port with a data-capable USB cable.
3. Open **Configure Robot** on the Driver Station and edit the active configuration. Give the turret motor port the name `turret` and select the motor model used on the robot.
4. Scan for the camera if it is missing. The Limelight appears as an **Ethernet Device** even though it connects over USB. Name it `limelight`. Save the configuration and confirm it is active. Both names must match the Java code exactly. [Limelight 3A FTC quick start](https://docs.limelightvision.io/docs/docs-limelight/getting-started/limelight-3a#5-setup-process)

## 2. Set up the AprilTag pipeline

1. Connect the Limelight to a laptop over USB and open its web interface with Limelight Hardware Manager. In **Settings**, enter your FTC team number and restart the vision client. [Limelight 3A quick start](https://docs.limelightvision.io/docs/docs-limelight/getting-started/limelight-3a)
2. Use slot **0** unless your team already has the AprilTag pipeline in another slot. Set the pipeline type to **Fiducial Markers** and the family to **AprilTag Classic 36h11**. Start at **640 × 480**. Keep the ID filter empty for initial testing, or make sure the filter includes your test tag. [Limelight AprilTag settings](https://docs.limelightvision.io/docs/docs-limelight/pipeline-apriltag/apriltags)
3. Show the test tag to the camera and confirm the web preview reports its ID. If you selected the slot manually using **Ignore NetworkTables Index**, clear that checkbox before running the robot so Java can select the pipeline. Reconnect the camera to the Control Hub. [Limelight pipeline setup](https://docs.limelightvision.io/docs/docs-limelight/getting-started/pipelines)

## 3. Check the Java settings and test the camera

Open `LimelightTrackingForTurretShooting.java` in Android Studio. The settings are near the top of the class.

| Setting | Starting value | What to do |
| --- | --- | --- |
| `PIPELINE` | `0` | Match the slot configured in the Limelight web interface. This is the pipeline number. |
| `TARGET_TAG_ID` | `35` | Enter the ID of your test tag. This is the number printed on or assigned to the tag. |
| `MIN_TICKS` and `MAX_TICKS` | `0` and `0` | Leave both at zero for the first camera test. Enter your measured travel limits in Step 4. |
| `GOAL_TX_DEG` | `0.0` | Start by aiming at the camera crosshair. |
| `TURN_SIGN` | `1` | Verify the direction in Step 5. Use `-1` if the turret turns away from the tag. |
| `KP` and `KD` | `0.010` and `0.0` | Start with proportional control. Tune after verifying the direction and stops. |
| `DEADBAND_DEG` and `MAX_POWER` | `1.0` and `0.15` | Start with the default aiming tolerance and power cap. |
| `MAX_FRAME_AGE_MS` | `200` | Keep the default while checking camera reliability. |

Build and deploy **TeamCode** from Android Studio. On the Driver Station, select **New Turret - AprilTag Tracking**, press **INIT**, then **START**. With both limits at zero, **State** should say **Enter measured travel limits**. You can check the camera while motor output is held at zero.

- Show the test tag. Its ID should appear as **Visible tag** and match **Selected tag**. **Selected tx (deg)** should show a number.
- Move the tag across the image. The angle should pass through zero near the crosshair and change sign.
- Cover the selected tag. **Selected tx (deg)** should become `NaN`, which means the OpMode has no usable angle for it.

## 4. Measure the travel limits

1. Press **STOP**, empty the shooter, and line up the turret at a repeatable center position. Mark that position on the turret and frame. Pick a center from which the turret can move in both directions.
2. Press **INIT** and stay on the INIT screen. **Ticks from center** should start near zero. The code records the encoder position at INIT as its reference.
3. With motor output at zero, measure the encoder count at a safe point in each direction. Do this by hand only if the mechanism can be moved safely with no resistance from the drive. If it cannot, have the hardware team use a controlled method to measure travel. Leave room before the frame, hard stops, and cable tension, including room for the turret to coast.
4. Put the negative reading into `MIN_TICKS` and the positive reading into `MAX_TICKS`. If the count stays fixed or the two sides give the same sign, diagnose that before enabling tracking.
5. Build and deploy again. **Line the turret up at its center mark before every INIT.** Starting from a different angle shifts both software travel limits.

## 5. Verify motor direction and stopping

1. With the turret at the center mark and the shooter empty, press **INIT** and **START**. Put the selected tag slightly off-center. Briefly hold **gamepad 1 left bumper**, then release. Repeat on the other side of the crosshair.
2. The absolute value of **Selected tx (deg)** should shrink. If it grows, release the bumper and flip `TURN_SIGN` in Java, redeploy, and repeat from the center. Separately, verify that **positive Motor power increases Ticks from center** and negative power decreases it. The software travel limits depend on that relationship.
3. While tracking, release the bumper and check that **Motor power** goes to zero. Hold it again and cover the tag. Power should go to zero when the reading drops out.
4. To test travel limiting, temporarily use narrower limits well inside the measured range. With the tag still visible, let the turret approach each temporary limit. **Travel limit** should appear and power should go to zero when the tag asks the motor to turn farther outward. Move the tag so the turret needs to turn inward and verify it can do so. Restore the measured limits and redeploy.

## 6. Tune the response

- With `KD = 0.0`, test the same starting angle from both sides. If the turret responds slowly and **Motor power** is below the cap, try increasing `KP` by a small step, such as `0.010` to `0.012`. Lower `KP` if the turret repeatedly swings back and forth across center.
- If proportional control brings the turret reliably toward the tag but it overshoots, try a small `KD` such as `0.0005`. It uses the change in angle between camera frames to ease off as the turret approaches the target. Reduce it if adding D makes the turret twitch.
- Change one setting at a time and redeploy between changes. The starting gains are bench-test values. Use the values that settle reliably on your turret.
