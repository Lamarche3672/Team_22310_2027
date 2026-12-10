package org.firstinspires.ftc.teamcode.FinalTeleOp.RobotSensors;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/**
 * Finds out whether the Pinpoint itself, or its cable, is what makes MAIN TELEOP lose
 * field-centric. Nothing moves in this test: no motor is touched.
 *
 * It reads the Pinpoint as fast as it can and counts every read that comes back without a
 * heading, and why. A Pinpoint that is plugged in properly should have none, so the counters
 * should stay at zero through all of this:
 *   1. keep the robot still for the first 10 seconds: that measures how much the gyro drifts
 *   2. wiggle the Pinpoint's cable at the Pinpoint end, then at the hub end, then along its
 *      length. If the count jumps while you are at one spot, that plug or that cable is it.
 *   3. pick the robot up and shake it, and knock the frame near the Pinpoint
 *   4. line the robot up against a tile seam, turn it one full turn by hand, line it up again:
 *      "turned" should read close to 360
 *
 * Gamepad 1 rumbles at the moment a dropout starts, so whoever holds it can call out which
 * plug was being touched.
 */
@TeleOp(name = "TEST: Pinpoint check", group = "Test")
public class PinpointCheck extends OpMode {
    private static final double STILL_SECONDS = 10;
    /** The gyro settles for a moment after a reset; drift is measured from here. */
    private static final double DRIFT_FROM_SECONDS = 1;
    /** Fine for a goBILDA Pinpoint over the 9 seconds measured. */
    private static final double DRIFT_LIMIT_DEGREES = 1;
    /** Longer than this without ever being ready, it is not going to come up by itself. */
    private static final double READY_WITHIN_SECONDS = 3;

    private GoBildaPinpointDriver pinpoint;
    private long startNanos;
    private long reads;

    private boolean everReady;
    private boolean inDropout;
    private long dropoutStartNanos;
    private long lastDropoutEndNanos;
    private double longestDropoutSeconds;
    private int dropouts;
    // What each dropout showed, counted once per dropout (a 2 second unplug is one, not 200).
    // A power blip shows as both: it stops answering, then comes back calibrating.
    private int notAnswering;
    private int restarting;
    private int garbled;
    private int gyroFault;
    private int noHeading;
    // Pod faults do not stop the heading, but Pedro needs both pods in auto.
    private int podFaultReads;
    private GoBildaPinpointDriver.DeviceStatus lastPodFault;
    private GoBildaPinpointDriver.DeviceStatus status;
    private boolean sawNotAnswering, sawRestart, sawGarbled, sawGyroFault, sawNoHeading;

    private double headingAtDriftStart = Double.NaN;
    private double drift = Double.NaN;
    private boolean driftSpoiled;
    private double lastHeading = Double.NaN;
    private double turnedDegrees;

    @Override
    public void init() {
        try {
            pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        } catch (RuntimeException notThere) {
            pinpoint = null;
        }
        telemetry.addLine("PINPOINT CHECK - nothing moves. Press START, then:");
        telemetry.addLine("1. keep the robot STILL for 10 s (gyro drift test)");
        telemetry.addLine("2. wiggle the Pinpoint cable: Pinpoint end, hub end, along it");
        telemetry.addLine("3. shake the robot, knock the frame near the Pinpoint");
        telemetry.addLine("4. turn it one full turn by hand: 'turned' should read about 360");
        telemetry.addLine("Gamepad 1 rumbles when a dropout starts.");
        if (pinpoint == null) telemetry.addLine("NO 'pinpoint' IN THE ROBOT CONFIG");
    }

    @Override
    public void start() {
        startNanos = System.nanoTime();
        // Same as MAIN TELEOP does at the start, and it makes a real restart easy to see:
        // the gyro has to calibrate again, which reads CALIBRATING for a moment.
        if (pinpoint != null) pinpoint.resetPosAndIMU();
    }

    @Override
    public void loop() {
        if (pinpoint == null) {
            telemetry.addLine("NOT IN THE ROBOT CONFIG: add the Pinpoint as an I2C device named 'pinpoint'"
                    + " (goBILDA Pinpoint) on the I2C port it is plugged into.");
            return;
        }
        long now = System.nanoTime();
        double seconds = (now - startNanos) / 1e9;

        pinpoint.update();
        reads++;
        status = pinpoint.getDeviceStatus();
        double heading = pinpoint.getHeading(AngleUnit.DEGREES);
        if (isPodFault(status)) {
            podFaultReads++;
            lastPodFault = status;
        }
        boolean ready = headingUsable(status) && Double.isFinite(heading);

        if (ready) {
            everReady = true;
            if (inDropout) {
                inDropout = false;
                lastDropoutEndNanos = now;
                longestDropoutSeconds = Math.max(longestDropoutSeconds, (now - dropoutStartNanos) / 1e9);
            }
            trackTurning(heading, seconds);
        } else if (everReady) {
            // Not ready before the first heading is just the start-up calibration.
            if (!inDropout) {
                inDropout = true;
                dropoutStartNanos = now;
                dropouts++;
                sawNotAnswering = sawRestart = sawGarbled = sawGyroFault = sawNoHeading = false;
                gamepad1.rumble(250);
                RobotLog.ww("PinpointCheck", "dropout %d at %.2f s: %s", dropouts, seconds, status);
                // A dropout in the still part can reset the heading, so the drift number would lie.
                if (seconds < STILL_SECONDS) driftSpoiled = true;
                lastHeading = Double.NaN;
            }
            countCause(status, heading);
        }

        show(seconds, heading, now);
    }

    private void trackTurning(double heading, double seconds) {
        if (seconds >= DRIFT_FROM_SECONDS && Double.isNaN(headingAtDriftStart)) headingAtDriftStart = heading;
        if (seconds <= STILL_SECONDS && !Double.isNaN(headingAtDriftStart)) {
            drift = Math.abs(AngleUnit.normalizeDegrees(heading - headingAtDriftStart));
        }
        // Add up the turning, so one full turn reads 360 and not 0.
        if (!Double.isNaN(lastHeading)) turnedDegrees += AngleUnit.normalizeDegrees(heading - lastHeading);
        lastHeading = heading;
    }

    private void countCause(GoBildaPinpointDriver.DeviceStatus status, double heading) {
        if (status == GoBildaPinpointDriver.DeviceStatus.NOT_READY) {
            if (!sawNotAnswering) notAnswering++;
            sawNotAnswering = true;
        } else if (status == GoBildaPinpointDriver.DeviceStatus.CALIBRATING) {
            if (!sawRestart) restarting++;
            sawRestart = true;
        } else if (status == GoBildaPinpointDriver.DeviceStatus.FAULT_BAD_READ) {
            if (!sawGarbled) garbled++;
            sawGarbled = true;
        } else if (status == GoBildaPinpointDriver.DeviceStatus.FAULT_IMU_RUNAWAY) {
            if (!sawGyroFault) gyroFault++;
            sawGyroFault = true;
        } else if (!Double.isFinite(heading)) {
            if (!sawNoHeading) noHeading++;
            sawNoHeading = true;
        }
    }

    private void show(double seconds, double heading, long now) {
        telemetry.addLine(verdict(seconds));
        telemetry.addData("Status now", status);
        telemetry.addData("Heading (deg)", "%.1f", heading);
        telemetry.addData("Reads per second", "%.0f", seconds > 0 ? reads / seconds : 0);

        if (seconds < STILL_SECONDS) {
            telemetry.addLine(String.format("KEEP STILL: %.0f s left of the drift test", STILL_SECONDS - seconds));
        } else if (driftSpoiled) {
            telemetry.addLine("Drift: not measured (it dropped out during the still part)");
        } else if (!Double.isNaN(drift)) {
            telemetry.addLine(String.format("Drift over %.0f s still: %.2f deg (fine under %.0f)",
                    STILL_SECONDS - DRIFT_FROM_SECONDS, drift, DRIFT_LIMIT_DEGREES));
        }
        telemetry.addData("Turned (deg)", "%.0f", turnedDegrees);

        telemetry.addData("Dropouts", dropouts);
        if (dropouts > 0) {
            double longest = longestDropoutSeconds;
            if (inDropout) longest = Math.max(longest, (now - dropoutStartNanos) / 1e9);
            telemetry.addData("  longest", "%.0f ms", longest * 1000);
            telemetry.addData("  not answering (cable/plug)", notAnswering);
            telemetry.addData("  restarted (lost power)", restarting);
            telemetry.addData("  garbled reads (loose plug)", garbled);
            telemetry.addData("  gyro fault", gyroFault);
            if (noHeading > 0) telemetry.addData("  no heading", noHeading);
            if (inDropout) telemetry.addLine("  DROPPED OUT RIGHT NOW");
            else telemetry.addData("  last one ended", "%.1f s ago", (now - lastDropoutEndNanos) / 1e9);
        }
        if (podFaultReads > 0) {
            telemetry.addLine("Odometry pod fault seen (" + lastPodFault + "): the heading is fine,"
                    + " but auto needs both pods. Check the pod cables.");
        }
    }

    private String verdict(double seconds) {
        if (!everReady) {
            if (seconds < READY_WITHIN_SECONDS) return "Starting up...";
            return "NEVER READY (" + status + "): it is not answering. Check the cable at both ends,"
                    + " and that the config has it on the I2C port it is really plugged into.";
        }
        if (gyroFault > 0) {
            return "GYRO FAULT: stop, start again with the robot still. If it comes back, the Pinpoint is faulty.";
        }
        if (dropouts > 0) {
            return "CONNECTION PROBLEM: " + dropouts + " dropout" + (dropouts == 1 ? "" : "s")
                    + ". Swap or reseat the cable; wiggle each end to find which.";
        }
        if (!driftSpoiled && !Double.isNaN(drift) && drift > DRIFT_LIMIT_DEGREES && seconds >= STILL_SECONDS) {
            return "GYRO DRIFTS: check nobody moved it, then run again. If it drifts again, the Pinpoint is faulty.";
        }
        if (seconds < STILL_SECONDS) return "Keep still...";
        return String.format("OK so far: no dropouts in %.0f s. Keep wiggling and shaking.", seconds);
    }

    /** The same rule MAIN TELEOP uses: only these four mean the heading cannot be trusted. */
    private static boolean headingUsable(GoBildaPinpointDriver.DeviceStatus status) {
        return status != GoBildaPinpointDriver.DeviceStatus.NOT_READY
                && status != GoBildaPinpointDriver.DeviceStatus.CALIBRATING
                && status != GoBildaPinpointDriver.DeviceStatus.FAULT_BAD_READ
                && status != GoBildaPinpointDriver.DeviceStatus.FAULT_IMU_RUNAWAY;
    }

    private static boolean isPodFault(GoBildaPinpointDriver.DeviceStatus status) {
        return status == GoBildaPinpointDriver.DeviceStatus.FAULT_X_POD_NOT_DETECTED
                || status == GoBildaPinpointDriver.DeviceStatus.FAULT_Y_POD_NOT_DETECTED
                || status == GoBildaPinpointDriver.DeviceStatus.FAULT_NO_PODS_DETECTED;
    }
}
