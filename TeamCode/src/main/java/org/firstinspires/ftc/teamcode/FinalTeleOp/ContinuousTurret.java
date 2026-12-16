package org.firstinspires.ftc.teamcode.FinalTeleOp;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.PwmControl;

import java.io.File;
import java.io.IOException;
import java.io.PrintWriter;
import java.util.Locale;

/** Feedback control for the single CR Axon on the turret. Left is positive. */
final class ContinuousTurret {
    // Measured 2026-12-16 at right, straight ahead, and left. Stop short of these positions.
    static final double RIGHT_DEGREES = -85;
    static final double LEFT_DEGREES = 85;
    static final double NEUTRAL_PULSE_WIDTH_US = 1260;

    private static final double RIGHT_VOLTS = 0.404;
    private static final double CENTER_VOLTS = 1.222;
    private static final double LEFT_VOLTS = 2.029;
    private static final double MAX_POWER = 0.24;
    private static final long FEEDBACK_SETTLE_NANOS = 220_000_000L;
    private static final long NO_PROGRESS_NANOS = 650_000_000L;

    private final CRServo servo;
    private final AnalogInput reader;
    private double angle = Double.NaN;
    private double volts = Double.NaN;
    private double rate;
    private double lastPower;
    private double stillAngle;
    private long stillSince;
    private long lastSample;
    private long progressSince;
    private double progressAngle;
    private boolean ready;
    private boolean sendingPower;
    private String fault;
    private PrintWriter log;
    private int logRows;

    ContinuousTurret(CRServo servo, AnalogInput reader) {
        if (servo == null || reader == null) {
            throw new IllegalArgumentException("CR turret needs turretServo1 and turretAngle0");
        }
        if (!(servo instanceof PwmControl)) {
            throw new IllegalArgumentException("turretServo1 cannot set its measured neutral pulse");
        }
        ((PwmControl) servo).setPwmRange(new PwmControl.PwmRange(
                NEUTRAL_PULSE_WIDTH_US - 350, NEUTRAL_PULSE_WIDTH_US + 350));
        this.servo = servo;
        this.reader = reader;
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
            log = new PrintWriter(new File("/storage/emulated/0/FIRST/turret_log.csv"));
            log.println("ms,volts,angle,target,power,rate,fault");
        } catch (IOException ignored) {
            log = null;
        }
        updateFeedback(System.nanoTime());
        return angle();
    }

    static double angleFor(double volts) {
        if (!(volts >= RIGHT_VOLTS - 0.025 && volts <= LEFT_VOLTS + 0.025)) return Double.NaN;
        double span = volts >= CENTER_VOLTS ? LEFT_VOLTS - CENTER_VOLTS : CENTER_VOLTS - RIGHT_VOLTS;
        return (volts - CENTER_VOLTS) * 90 / span;
    }

    private boolean updateFeedback(long now) {
        if (fault != null) return false;
        volts = voltage(reader);
        double measured = angleFor(volts);
        if (!Double.isFinite(measured)) return fail("turret angle feedback out of range");

        if (!ready) {
            if (stillSince == 0 || Math.abs(measured - stillAngle) > 3) {
                stillSince = now;
                stillAngle = measured;
            }
            ready = now - stillSince >= FEEDBACK_SETTLE_NANOS;
        } else if (lastSample != 0 && now > lastSample) {
            double dt = (now - lastSample) / 1e9;
            double delta = measured - angle;
            if ((sendingPower && dt > 0.25) || Math.abs(delta) > 6 + 140 * dt) {
                return fail("turret angle jumped or feedback update was delayed");
            }
            rate = 0.65 * rate + 0.35 * delta / dt;
        }
        angle = measured;
        lastSample = now;
        return ready;
    }

    void drive(double stick, long now) {
        update(Double.NaN, Double.isFinite(stick) ? stick * MAX_POWER : 0, now);
    }

    void aim(double target, long now) {
        update(target, 0, now);
    }

    private void update(double target, double manualPower, long now) {
        if (!updateFeedback(now)) {
            if (fault != null) stop();
            writeLog(now, target);
            return;
        }
        double power = manualPower;
        if (Double.isFinite(target)) {
            double error = target - angle;
            if (Math.abs(error) > MainTurretTeleOp.LOCKED_DEGREES) {
                // Reduce power while the turret is already moving toward the target. Coast at
                // neutral if the rate term calls for braking.
                double drive = Math.copySign(1, error);
                power = drive * Math.max(0, 0.020 * Math.abs(error) - 0.004 * rate * drive);
            }
        }
        power = Math.max(-MAX_POWER, Math.min(MAX_POWER, power));
        double travel = power > 0 ? LEFT_DEGREES - angle : angle - RIGHT_DEGREES;
        power *= Math.max(0, Math.min(1, travel / 8.0));

        if (Math.abs(power) > 0.07) {
            double direction = Math.signum(power);
            double progress = (angle - progressAngle) * direction;
            if (!sendingPower || Math.signum(lastPower) != direction || progress >= 1) {
                progressAngle = angle;
                progressSince = now;
            } else if (progress < -3 || now - progressSince > NO_PROGRESS_NANOS) {
                fail("turret stalled or moved opposite its command");
                writeLog(now, target);
                return;
            }
        } else {
            progressSince = now;
            progressAngle = angle;
        }
        writePower(power);
        writeLog(now, target);
    }

    private void writePower(double power) {
        if (!sendingPower && power == 0) return;
        sendingPower = true;
        try {
            servo.setPower(power);
            lastPower = power;
            sendingPower = power != 0;
        } catch (RuntimeException unavailable) {
            fail("turret servo command failed");
        }
    }

    private boolean fail(String reason) {
        fault = reason;
        stop();
        return false;
    }

    void stop() {
        if (!sendingPower) return;
        try {
            servo.setPower(0);
            lastPower = 0;
            sendingPower = false;
        } catch (RuntimeException unavailable) {
            // Retry neutral on the next loop if the Hub answers again.
        }
    }

    private void writeLog(long now, double target) {
        if (log == null || logRows++ > 40_000) return;
        log.printf(Locale.US, "%d,%.4f,%.2f,%.2f,%.3f,%.1f,%s%n",
                now / 1_000_000L, volts, angle, target, lastPower, rate, fault == null ? "" : fault);
        if (logRows % 50 == 0) log.flush();
    }

    void finish() {
        stop();
        if (log != null) {
            log.close();
            log = null;
        }
    }

    double angle() {
        return fault == null ? angle : Double.NaN;
    }

    String fault() {
        return fault;
    }

    String status() {
        return ready ? null : "Hold turret still while angle feedback settles";
    }
}
