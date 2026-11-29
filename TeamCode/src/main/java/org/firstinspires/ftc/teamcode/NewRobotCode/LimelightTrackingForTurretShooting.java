package org.firstinspires.ftc.teamcode.NewRobotCode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "New Turret - AprilTag Tracking", group = "Test")
public class LimelightTrackingForTurretShooting extends OpMode {
    private static final int PIPELINE = 0;
    private Limelight3A limelight;
    private static final int TARGET_TAG_ID = 35;
    //change this depending on which April tags to track
    private static final long MAX_FRAME_AGE_MS = 200;
    //make this longer if limelight is inconsistent
    private double latestFrameStamp = Double.NaN;
    //Together, they let the code ask,
    // “Have I kept getting this same picture for more than 0.2 seconds?”
    // If so, the turret stops until usable camera data returns.

    private static final int MIN_TICKS = 0;
    private static final int MAX_TICKS = 0;
    private DcMotorEx turret;
    private int centerTicks;
    private double latestFrameSeenAt;

    private static final double GOAL_TX_DEG = 0.0;
    private static final int TURN_SIGN = 1;
    private static final double KP = 0.010;
    private static final double KD = 0.0;
    private static final double DEADBAND_DEG = 1.0;
    private static final double MAX_POWER = 0.15;

    private double previousControlStamp = Double.NaN;
    private double previousError;
    private double previousSampleTime;
    private double errorRate;

    @Override
    public void init() {
        turret = hardwareMap.get(DcMotorEx.class, "turret");
        turret.setPower(0);
        //were not gonna use setVelocity for this
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        //this lets PID control the power rather than an encoder
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        centerTicks = turret.getCurrentPosition();
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(PIPELINE);
    }
    @Override
    public void init_loop() {
        telemetry.addData("Ticks from center",
                turret.getCurrentPosition() - centerTicks);
    }

    @Override
    public void start() {
        limelight.start();
    }

    @Override
    public void loop() {
        double now = getRuntime();
        double tx = readTargetX(limelight.getLatestResult(), now);
        int ticks = turret.getCurrentPosition() - centerTicks;

        boolean limitsConfigured = MIN_TICKS < 0 && MAX_TICKS > 0;
        boolean trackingHeld = gamepad1.left_bumper;
        boolean hasTarget = Double.isFinite(tx);
        double power = 0.0;
        String status;

        if (!limitsConfigured) {
            status = "Enter measured travel limits";
        } else if (!trackingHeld) {
            status = "Hold gamepad 1 left bumper";
        } else if (!hasTarget) {
            status = "Waiting for selected tag";
        } else {
            double error = tx - GOAL_TX_DEG;
            power = trackingPower(error, latestFrameStamp, now);
            status = Math.abs(error) <= DEADBAND_DEG ? "Centered" : "Tracking";

            // At either limit, allow power only toward the center.
            if ((power < 0 && ticks <= MIN_TICKS)
                    || (power > 0 && ticks >= MAX_TICKS)) {
                power = 0.0;
                status = "Travel limit";
            }
        }

        // The first frame after tracking resumes starts with zero derivative.
        if (!limitsConfigured || !trackingHeld || !hasTarget) {
            previousControlStamp = Double.NaN;
        }

        turret.setPower(power);
        telemetry.addData("State", status);
        telemetry.addData("Selected tag", TARGET_TAG_ID);
        telemetry.addData("Selected tx (deg)", "%.2f", tx);
        telemetry.addData("Ticks from center", ticks);
        telemetry.addData("Motor power", "%.3f", power);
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
    //Double.NaN means there’s no usable angle.
    // That distinction matters because 0.0 means the camera can see the selected tag and it’s centered.
    // The timestamp identifies a camera frame, which lets the code detect when the same picture keeps coming back.

    private double trackingPower(double error, double frameStamp, double now) {
        if (frameStamp != previousControlStamp) {
            double dt = now - previousSampleTime;
            errorRate = 0.0;
            if (Double.isFinite(previousControlStamp)
                    && dt >= 0.005 && dt <= MAX_FRAME_AGE_MS / 1000.0) {
                errorRate = (error - previousError) / dt;
            }
            previousControlStamp = frameStamp;
            previousError = error;
            previousSampleTime = now;
        }

        if (Math.abs(error) <= DEADBAND_DEG) {
            return 0.0;
        }
        double correction = KP * error + KD * errorRate;
        return Range.clip(TURN_SIGN * correction, -MAX_POWER, MAX_POWER);
    }

    @Override
    public void stop() {
        if (turret != null) {
            turret.setPower(0);
        }
        if (limelight != null) {
            limelight.stop();
        }
    }
}