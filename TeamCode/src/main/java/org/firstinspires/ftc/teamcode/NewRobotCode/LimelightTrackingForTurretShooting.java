package org.firstinspires.ftc.teamcode.NewRobotCode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "New Turret - AprilTag Tracking", group = "TeamCode")
public class LimelightTrackingForTurretShooting extends OpMode {
    private static final int PIPELINE = 0;
    private static final int TARGET_TAG_ID = 35;
    private static final long MAX_FRAME_AGE_MS = 200;

    private static final String SERVO_1_NAME = "servo1";
    private static final String SERVO_2_NAME = "servo2";

    // The columns refer to the turret's physical left, center, and right.
    // A mirrored servo can have a higher number at left than at right.
    private static final double SERVO_1_LEFT = Double.NaN;
    private static final double SERVO_1_CENTER = Double.NaN;
    private static final double SERVO_1_RIGHT = Double.NaN;
    private static final double SERVO_2_LEFT = Double.NaN;
    private static final double SERVO_2_CENTER = Double.NaN;
    private static final double SERVO_2_RIGHT = Double.NaN;

    private static final double GOAL_TX_DEG = 0.0;
    private static final int TURN_SIGN = 1;
    private static final double KP = 0.020;
    private static final double KD = 0.0;
    private static final double DEADBAND_DEG = 1.0;
    private static final double MAX_AIM_RATE = 0.25;
    private static final double MAX_STEP_SECONDS = 0.05;

    private Limelight3A limelight;
    private Servo servo1;
    private Servo servo2;
    private boolean servosCalibrated;

    // Last commanded turret position, from -1 (left) to +1 (right).
    private double turretPosition = Double.NaN;

    private double latestFrameStamp = Double.NaN;
    private double latestFrameSeenAt;
    private double previousControlStamp = Double.NaN;
    private double previousError;
    private double previousSampleTime;
    private double requestedRate;

    @Override
    public void init() {
        servo1 = hardwareMap.get(Servo.class, SERVO_1_NAME);
        servo2 = hardwareMap.get(Servo.class, SERVO_2_NAME);
        servo1.setDirection(Servo.Direction.FORWARD);
        servo2.setDirection(Servo.Direction.FORWARD);

        servosCalibrated = validCalibration(SERVO_1_LEFT, SERVO_1_CENTER, SERVO_1_RIGHT)
                && validCalibration(SERVO_2_LEFT, SERVO_2_CENTER, SERVO_2_RIGHT);

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(PIPELINE);
    }

    @Override
    public void init_loop() {
        telemetry.addLine(servosCalibrated
                ? "Line up the turret at its calibrated center before tracking"
                : "Enter servo calibration");
    }

    @Override
    public void start() {
        limelight.start();
    }

    @Override
    public void loop() {
        double now = getRuntime();
        double tx = readTargetX(limelight.getLatestResult(), now);
        String status;

        if (!servosCalibrated) {
            status = "Enter servo calibration";
        } else if (!gamepad1.right_bumper) {
            status = "Hold gamepad 1 right bumper";
        } else if (!Double.isFinite(tx)) {
            status = "Waiting for selected tag";
        } else {
            status = trackTarget(tx - GOAL_TX_DEG, now);
        }

        if (!gamepad1.right_bumper || !Double.isFinite(tx)) {
            previousControlStamp = Double.NaN;
        }

        telemetry.addData("State", status);
        telemetry.addData("Selected tag", TARGET_TAG_ID);
        telemetry.addData("Selected tx (deg)", "%.2f", tx);
        if (Double.isFinite(turretPosition)) {
            telemetry.addData("Turret command", "%.3f", turretPosition);
            telemetry.addData("Servo 1 command", "%.3f", servoPosition(turretPosition,
                    SERVO_1_LEFT, SERVO_1_CENTER, SERVO_1_RIGHT));
            telemetry.addData("Servo 2 command", "%.3f", servoPosition(turretPosition,
                    SERVO_2_LEFT, SERVO_2_CENTER, SERVO_2_RIGHT));
        }
    }

    private String trackTarget(double error, double now) {
        if (!Double.isFinite(turretPosition)) {
            commandTurretPosition(0.0);
        }

        if (latestFrameStamp != previousControlStamp) {
            double elapsed = now - previousSampleTime;
            boolean consecutiveSample = Double.isFinite(previousControlStamp)
                    && elapsed > 0.0 && elapsed <= MAX_FRAME_AGE_MS / 1000.0;
            double errorRate = consecutiveSample && elapsed >= 0.005
                    ? (error - previousError) / elapsed : 0.0;
            requestedRate = Range.clip(TURN_SIGN * (KP * error + KD * errorRate),
                    -MAX_AIM_RATE, MAX_AIM_RATE);

            previousControlStamp = latestFrameStamp;
            previousError = error;
            previousSampleTime = now;

            if (Math.abs(error) > DEADBAND_DEG && consecutiveSample) {
                double step = requestedRate * Math.min(elapsed, MAX_STEP_SECONDS);
                double nextPosition = Range.clip(turretPosition + step, -1.0, 1.0);
                if (nextPosition != turretPosition) {
                    commandTurretPosition(nextPosition);
                }
            }
        }

        if (Math.abs(error) <= DEADBAND_DEG) {
            return "Centered";
        }
        if ((turretPosition <= -1.0 && requestedRate < 0.0)
                || (turretPosition >= 1.0 && requestedRate > 0.0)) {
            return "Travel limit";
        }
        return "Tracking";
    }

    private void commandTurretPosition(double position) {
        servo1.setPosition(servoPosition(position, SERVO_1_LEFT, SERVO_1_CENTER, SERVO_1_RIGHT));
        servo2.setPosition(servoPosition(position, SERVO_2_LEFT, SERVO_2_CENTER, SERVO_2_RIGHT));
        turretPosition = position;
    }

    private static double servoPosition(double position, double left, double center, double right) {
        double endpoint = position < 0.0 ? left : right;
        return center + Math.abs(position) * (endpoint - center);
    }

    private static boolean validCalibration(double left, double center, double right) {
        return (0.0 <= left && left < center && center < right && right <= 1.0)
                || (0.0 <= right && right < center && center < left && left <= 1.0);
    }

    private double readTargetX(LLResult result, double now) {
        if (result == null || !result.isValid()
                || result.getPipelineIndex() != PIPELINE
                || result.getStaleness() > MAX_FRAME_AGE_MS) {
            return Double.NaN;
        }

        double stamp = result.getTimestamp();
        if (!Double.isFinite(stamp)) {
            return Double.NaN;
        }
        if (stamp != latestFrameStamp) {
            latestFrameStamp = stamp;
            latestFrameSeenAt = now;
        }
        if (now - latestFrameSeenAt > MAX_FRAME_AGE_MS / 1000.0) {
            return Double.NaN;
        }

        double selectedX = Double.NaN;
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            int id = tag.getFiducialId();
            double x = tag.getTargetXDegrees();
            telemetry.addData("Visible tag " + id, "tx %.2f deg", x);
            if (id == TARGET_TAG_ID) {
                selectedX = x;
            }
        }
        return selectedX;
    }

    @Override
    public void stop() {
        if (limelight != null) {
            limelight.stop();
        }
    }
}
