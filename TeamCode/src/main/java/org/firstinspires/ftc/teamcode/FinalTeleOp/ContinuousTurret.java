package org.firstinspires.ftc.teamcode.FinalTeleOp;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.PwmControl;

/** Positions a continuous-rotation turret using absolute analog angle feedback. */
final class ContinuousTurret {
    static final String ANGLE_0_NAME = "turretAngle0";
    static final String ANGLE_1_NAME = "turretAngle1";

    // Measure these at safe turret angles without commanding movement. Voltage must be
    // monotonic from right to left with no wrap between the measured limits.
    static final double RIGHT_DEGREES = -90;
    static final double LEFT_DEGREES = 90;
    // Right limit, straight ahead, and left limit readings for each channel.
    // Measured 2026-12-16, driver-side left/right, one Axon on analog 0; analog 1 unused.
    // Spin test proved +power turns toward 2.029 V, so 2.029 is the left stop.
    private static final Calibration ANGLE_0 = new Calibration(0.404, 1.222, 2.029);
    private static final Calibration ANGLE_1 = new Calibration(Double.NaN, Double.NaN, Double.NaN);

    // Verify with the MK2 programmer before running. +1 means positive power turns the turret left.
    private static final int SERVO_LEFT_SIGN = 1; // spin test 2026-12-16: +0.2 power turned the turret left

    // The Axon's stopped pulse width, measured with the MK2 programmer (1260 us on this one).
    // Power 0 must send exactly this pulse or the turret creeps; full speed stays +/-350 us away.
    static final double NEUTRAL_PULSE_WIDTH_US = 1260;
    private static final double FULL_SPEED_PULSE_DELTA_US = 350;

    private final CRServo servo;
    private final AnalogInput feedback0;
    private final AnalogInput feedback1;
    private boolean canWrite;
    private double angle = Double.NaN;
    private String fault;
    private int motionDirection;
    private long motionSince;
    private double motionAngle;
    private long outOfRangeSince;
    private long faultSince;
    private long lastReadNanos;
    private double lastAngle;
    private double rateDegPerSec;
    private java.io.PrintWriter log;
    private int logRows;
    private final double[] voltsWindow = new double[5];
    private int voltsCount;
    private long lastControlNanos;
    private double lastPower;
    private double seenLow = Double.MAX_VALUE;
    private double seenHigh = -Double.MAX_VALUE;
    private long pulseUntil;
    private double pulsePower;

    ContinuousTurret(CRServo servo, AnalogInput feedback0, AnalogInput feedback1) {
        if (servo == null) {
            throw new IllegalArgumentException("the turret CR servo (" + MainTurretTeleOp.SERVO_1_NAME
                    + ") must be configured");
        }
        if (feedback0 == null || (feedback1 != null && feedback0 == feedback1)) {
            throw new IllegalArgumentException("CR turret needs at least one Analog Input named "
                    + ANGLE_0_NAME + " (optionally a second, " + ANGLE_1_NAME + ")");
        }
        if (!(RIGHT_DEGREES > -180 && RIGHT_DEGREES < 0 && LEFT_DEGREES > 0 && LEFT_DEGREES < 180
                && ANGLE_0.validFor(feedback0) && (feedback1 == null || ANGLE_1.validFor(feedback1))
                && Math.abs(SERVO_LEFT_SIGN) == 1)) {
            throw new IllegalArgumentException("CR turret needs measured angle limits, the reader voltages and the servo direction");
        }
        this.servo = servo;
        this.feedback0 = feedback0;
        this.feedback1 = feedback1;
        if (servo instanceof PwmControl) {
            try {
                ((PwmControl) servo).setPwmRange(new PwmControl.PwmRange(
                        (int) (NEUTRAL_PULSE_WIDTH_US - FULL_SPEED_PULSE_DELTA_US),
                        (int) (NEUTRAL_PULSE_WIDTH_US + FULL_SPEED_PULSE_DELTA_US)));
            } catch (RuntimeException ignored) {
                // A hub that refuses the range keeps the SDK default; a creep will show at INIT.
            }
        }
    }

    static double voltage(AnalogInput input) {
        try {
            return input.getVoltage();
        } catch (RuntimeException unavailable) {
            return Double.NaN;
        }
    }

    double start() {
        try {
            java.io.File f = new java.io.File("/storage/emulated/0/FIRST/turret_log.csv");
            log = new java.io.PrintWriter(f);
            log.println("ms,volts,angle,target,power,rate,fault");
            logRows = 0;
        } catch (Exception ignored) {
            log = null;
        }
        readAngle(0);
        canWrite = fault == null;
        return angle;
    }

    /** Median of the last five readings: kills single-loop spikes from the drive motors. */
    private double smoothVolts(AnalogInput input, long now) {
        double raw = voltage(input);
        if (!Double.isFinite(raw)) return raw;
        if (voltsCount < voltsWindow.length) {
            voltsWindow[voltsCount++] = raw;
        } else {
            for (int i = 0; i < voltsWindow.length - 1; i++) voltsWindow[i] = voltsWindow[i + 1];
            voltsWindow[voltsWindow.length - 1] = raw;
        }
        double[] copy = new double[voltsCount];
        System.arraycopy(voltsWindow, 0, copy, 0, voltsCount);
        java.util.Arrays.sort(copy);
        return copy[copy.length / 2];
    }

    private void readAngle(long now) {
        double volts0 = smoothVolts(feedback0, now);
        if (Double.isFinite(volts0)) {
            seenLow = Math.min(seenLow, volts0);
            seenHigh = Math.max(seenHigh, volts0);
        }
        double angle0 = ANGLE_0.degrees(volts0);
        if (!Double.isFinite(angle0)) {
            if (outOfRangeSince == 0) outOfRangeSince = now;
            // Past the measured stops the reader simply reads off the end; that is a position,
            // not a broken turret. Only a long excursion is worth shutting down for.
            if (now - outOfRangeSince > 400_000_000L) {
                fault = "turret angle feedback outside calibrated travel on analog 0";
                faultSince = now;
            }
            angle = Double.NaN;
            return;
        }
        outOfRangeSince = 0;
        if (feedback1 != null) {
            double angle1 = ANGLE_1.degrees(voltage(feedback1));
            if (!Double.isFinite(angle1)) {
                fault = "turret angle feedback outside calibrated travel on analog 1";
                angle = Double.NaN;
                return;
            }
            if (Math.abs(angle0 - angle1) > 4.0) {
                fault = "turret angle readers disagree";
                angle = Double.NaN;
                return;
            }
            angle = (angle0 + angle1) / 2;
        } else {
            angle = angle0;
        }
    }

    void aim(double target, long now) {
        if (fault != null && canWrite && (fault.startsWith("turret angle feedback")
                || fault.startsWith("CR turret stalled"))) {
            // A stall is usually a momentary bind or a lost round; retry on its own.
            if (fault.startsWith("CR turret stalled") && now - faultSince < 1_000_000_000L) {
                stop();
                return;
            }
            readAngle(now);
            if (Double.isFinite(angle)) {
                fault = null;
                motionDirection = 0;
                motionSince = now;
                motionAngle = angle;
            }
        }
        if (fault == null && canWrite) {
            readAngle(now);
        }
        if (fault != null || !canWrite) {
            stop();
            return;
        }

        if (!Double.isFinite(target)) {
            fault = "invalid CR turret target angle";
            stop();
            return;
        }
        // Only trust the observed band once the turret has actually swept through some of it;
        // otherwise the very first reading would pin the target to where we started.
        if (seenHigh - seenLow > 0.05) {
            double seenLeft = ANGLE_0.degrees(seenHigh) - 1.0;
            double seenRight = ANGLE_0.degrees(seenLow) + 1.0;
            target = Math.max(seenRight, Math.min(seenLeft, target));
        }
        double error = target - angle;
        if (!Double.isFinite(error)) {
            stop();
            return;
        }
        // Actual angular rate, smoothed. Without this term the minimum power needed to break
        // friction overshoots, the error flips, and the turret hunts side to side.
        if (lastReadNanos != 0 && now > lastReadNanos) {
            double measured = (angle - lastAngle) * 1e9 / (now - lastReadNanos);
            rateDegPerSec = 0.6 * rateDegPerSec + 0.4 * measured;
        }
        lastReadNanos = now;
        lastAngle = angle;

        double power = 0;
        if (pulseUntil != 0) {
            if (now < pulseUntil) {
                power = pulsePower;
            } else {
                pulseUntil = 0;
                power = 0;
            }
        } else if (Math.abs(error) > MainTurretTeleOp.LOCKED_DEGREES && Math.abs(rateDegPerSec) < 10
                && now - lastControlNanos > 300_000_000L) {
            // Continuous control made this turret hunt, so it gets discrete pulses. But the
            // last log showed the real mechanism: a pulse leaves it ringing on the belt for
            // most of a second, and pulsing again mid-ring drives that ringing up to 20 degrees.
            // So: only pulse when it has actually stopped, keep the pulse small, and wait.
            lastControlNanos = now;
            double magnitude = Math.abs(error);
            power = Math.copySign(Math.min(0.26, 0.006 * magnitude + 0.16), error);
            pulsePower = power;
            pulseUntil = now + (long) (Math.min(250, Math.max(70, 7 * magnitude)) * 1_000_000L);
        }
        lastPower = power;
        int direction = (int) Math.signum(power);
        double travelled = (angle - motionAngle) * direction;
        if (direction == 0) {
            motionDirection = 0;
            motionSince = now;
            motionAngle = angle;
        } else if (direction != motionDirection) {
            motionDirection = direction;
            motionSince = now;
            motionAngle = angle;
        } else if (travelled >= 1) {
            motionSince = now;
            motionAngle = angle;
        } else if (now - motionSince > 1_500_000_000L) {
            fault = "CR turret stalled or lost angle feedback";
            faultSince = now;
            stop();
            return;
        }
        try {
            servo.setPower(SERVO_LEFT_SIGN * power);
        } catch (RuntimeException unavailable) {
            fault = "CR turret servo command failed";
            stop();
        }
        writeLog(now, target, SERVO_LEFT_SIGN * power);
    }

    void stop() {
        if (!canWrite) return;
        neutral(servo);
    }

    private void writeLog(long now, double target, double power) {
        if (log == null || logRows++ > 20000) return;
        log.printf("%d,%.4f,%.2f,%.2f,%.3f,%.1f,%s%n", now / 1000000L, voltage(feedback0), angle,
                target, power, rateDegPerSec, fault == null ? "" : fault);
        if (logRows % 50 == 0) log.flush();
    }

    void finish() {
        if (log != null) {
            log.flush();
            log.close();
            log = null;
        }
    }

    private static void neutral(CRServo output) {
        try {
            output.setPower(0);
        } catch (RuntimeException unavailable) {
            // A later loop can retry if the hub returns.
        }
    }

    double angle() {
        return fault == null ? angle : Double.NaN;
    }

    String fault() {
        return fault;
    }

    private static final class Calibration {
        private final double right;
        private final double center;
        private final double left;

        Calibration(double right, double center, double left) {
            this.right = right;
            this.center = center;
            this.left = left;
        }

        boolean validFor(AnalogInput input) {
            double low = Math.min(right, left);
            double high = Math.max(right, left);
            return low > 0 && high < input.getMaxVoltage()
                    && center - low >= 0.1 && high - center >= 0.1;
        }

        double degrees(double volts) {
            if (!(volts >= Math.min(right, left) && volts <= Math.max(right, left))) return Double.NaN;
            double leftFraction = (volts - center) / (left - center);
            return leftFraction >= 0 ? leftFraction * LEFT_DEGREES
                    : (volts - center) / (right - center) * RIGHT_DEGREES;
        }
    }
}
