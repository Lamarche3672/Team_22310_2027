# Turret AprilTag Tracking Setup

This guide sets up **New Turret - AprilTag Tracking** for two position servos that rotate one turret. Confirm both units are position servos, or are set to position mode if they are programmable. The test aims horizontally at one AprilTag while you hold **gamepad 1 left bumper**. It does not run the shooter or feeder.

If a test fails, use the [troubleshooting guide](README_TROUBLESHOOTING.md).

## 1. Configure the hardware

1. With robot power off, plug the two servos into separate servo ports. In the active Driver Station configuration, add them as **Servo** devices named `turretServo1` and `turretServo2`. Match the capitalization. If you use different names, edit `SERVO_1_NAME` and `SERVO_2_NAME` in `LimelightTrackingForTurretShooting.java`.
2. Mount the Limelight firmly on the moving turret and route its data cable with slack throughout the planned travel. Plug it into the blue USB 3.0 port on the Control Hub. In **Configure Robot**, scan if needed and name the camera's **Ethernet Device** entry `limelight`. Save and activate the configuration. [Limelight 3A FTC quick start](https://docs.limelightvision.io/docs/docs-limelight/getting-started/limelight-3a#5-setup-process)

## 2. Configure the camera and check the tag

1. Open the Limelight web interface. Set the FTC team number if needed. Use a **Fiducial Markers** pipeline with the **AprilTag Classic 36h11** family. Start at **640 × 480** and keep the ID filter empty or include the test tag. Clear **Ignore NetworkTables Index** after editing so Java can select the pipeline. [Limelight AprilTag settings](https://docs.limelightvision.io/docs/docs-limelight/pipeline-apriltag/apriltags) · [Pipeline setup](https://docs.limelightvision.io/docs/docs-limelight/getting-started/pipelines)
2. In the Java file, match `PIPELINE` to the slot you used. The default is `0`. Match `TARGET_TAG_ID` to the tag in front of you. The default is `35`.
3. Leave the six servo calibration values at `Double.NaN`, build and deploy the Robot Controller app from Android Studio, and run **New Turret - AprilTag Tracking**. **Enter servo calibration** is expected. The OpMode sends no servo position commands in this state.
4. Show the test tag and confirm its ID appears under **Visible tag** and **Selected tx (deg)** shows a number. Move the tag across the image and watch the angle change sign near the center. Cover the tag and confirm the angle becomes `NaN`.

## 3. Calibrate both servos

The six calibration constants are `SERVO_1_LEFT`, `SERVO_1_CENTER`, `SERVO_1_RIGHT`, `SERVO_2_LEFT`, `SERVO_2_CENTER`, and `SERVO_2_RIGHT`. Each is a servo position command from **0.0 to 1.0**. Each column refers to the **same physical turret position** for both servos. On a mirrored mount, one row may increase from left to right while the other decreases. [FTC Servo API](https://javadoc.io/static/org.firstinspires.ftc/RobotCore/10.2.0/com/qualcomm/robotcore/hardware/Servo.html)

1. With the shooter empty, mark the turret center and two conservative travel limits. Leave clearance for the frame and camera cable.
2. With power off, disengage the linkages so the servos can be tested individually without fighting each other. With an FTC servo test, such as a temporary Blocks OpMode that sends a fixed `setPosition` value, find each servo's command for the horn or gear alignment at the turret's marked left, center, and right positions. Use the normal FTC **Forward** direction and the same servo travel settings as the tracking code. Start near center and make small adjustments.
3. Enter the six measured values in the Java file. For each servo, its center command must lie strictly between its left and right commands. The two rows must describe the same three turret positions.
4. Align both servos to their calibrated center positions, then reconnect the linkage with power off. Check that both are centered without preload. Test a small range first and watch for binding or buzzing between the endpoints. If they fight each other at intermediate positions, stop and check the horn alignment and linkage geometry.

## 4. Test tracking

1. Start with the turret at its calibrated center. Redeploy, press **INIT** and **START**, then show the selected tag. The first time you hold **gamepad 1 left bumper** with a fresh target, the OpMode commands both servos to their calibrated center, then starts tracking on subsequent frames.
2. Put the tag a little off-center and briefly hold the bumper. The absolute value of **Selected tx (deg)** should shrink. If both servos work together but the angle grows, release the bumper, flip `TURN_SIGN`, redeploy, and try again from center. If the servos fight each other, stop and recheck calibration.
3. Release the bumper or cover the tag. The OpMode stops sending new positions and the servos may finish moving to their last commanded position. **Turret command** runs from −1 at the configured left limit to +1 at the right limit. **Servo 1 command** and **Servo 2 command** are the positions sent to the servos. These values are commands, so verify the actual movement by watching the turret. [FTC Servo API](https://javadoc.io/static/org.firstinspires.ftc/RobotCore/10.2.0/com/qualcomm/robotcore/hardware/Servo.html)
4. With a narrow calibrated range, test both ends. **Travel limit** should appear if the target asks the turret to go farther outward. Move the tag inward and confirm the turret follows it back.

## 5. Tune the response

Start with `KP = 0.020` and `KD = 0.0`. Change one value at a time and redeploy. If the turret is slow, try a small increase in `KP`. If it hunts back and forth, lower `KP`. Add a small `KD` only once the turret moves in the right direction and settles reliably most of the time. Reduce it if the image angle is noisy and the turret starts twitching.

`MAX_AIM_RATE` caps how quickly the software advances the position command. `DEADBAND_DEG` sets how close to `GOAL_TX_DEG` the camera must be to show **Centered**. Neither setting replaces the calibrated left and right commands.
