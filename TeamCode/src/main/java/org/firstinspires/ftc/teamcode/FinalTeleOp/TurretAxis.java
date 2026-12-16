package org.firstinspires.ftc.teamcode.FinalTeleOp;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import java.io.File;
import java.io.FileInputStream;
import java.io.IOException;
import java.io.PrintWriter;
import java.util.Locale;
import java.util.Properties;

/** Hardware and logging for the single geared MINI MK2. No motion during INIT. */
final class TurretAxis {
    // Install only after verifying the specific Axon with CR firmware.
    private static final File CR_PROFILE = new File("/storage/emulated/0/FIRST/turret_cr.properties");

    final TurretMotion motion;
    private final AnalogInput reader;
    private final Servo servo;
    private final CRServo cr;
    private final PwmControl pwm;
    private final int leftSign;
    private double volts = Double.NaN;
    private boolean active;
    private PrintWriter log;
    private long lastLog;
    private int rows;

    TurretAxis(Servo servo, CRServo cr, AnalogInput reader) {
        this(servo, cr, reader, cr == null ? null : readCalibration());
    }

    private static Properties readCalibration() {
        Properties settings = new Properties();
        try (FileInputStream in = new FileInputStream(CR_PROFILE)) {
            settings.load(in);
        } catch (IOException | SecurityException unavailable) {
            throw new IllegalArgumentException("missing turret_cr.properties - calibrate CR first");
        }
        return settings;
    }

    TurretAxis(Servo servo, CRServo cr, AnalogInput reader, Properties settings) {
        if ((servo == null) == (cr == null)) throw new IllegalArgumentException("check turretServo1 type");
        if (reader == null) throw new IllegalArgumentException("missing turretAngle0");
        Object output = cr != null ? cr : servo;
        if (!(output instanceof PwmControl)) throw new IllegalArgumentException("turretServo1 needs PWM control");
        this.servo = servo;
        this.cr = cr;
        this.reader = reader;
        pwm = (PwmControl) output;
        motion = new TurretMotion(cr != null);
        if (cr != null) {
            double neutralUs;
            try {
                neutralUs = Double.parseDouble(settings.getProperty("neutralUs", ""));
                leftSign = Integer.parseInt(settings.getProperty("leftSign", ""));
            } catch (NumberFormatException invalid) {
                throw new IllegalArgumentException("check CR neutralUs and leftSign");
            }
            if (!(neutralUs >= 850 && neutralUs <= 2150 && (leftSign == 1 || leftSign == -1))) {
                throw new IllegalArgumentException("measure CR stop pulse and left direction first");
            }
            cr.setDirection(DcMotorSimple.Direction.FORWARD);
            pwm.setPwmRange(new PwmControl.PwmRange(neutralUs - 350, neutralUs + 350));
        } else {
            leftSign = 0;
            servo.setDirection(Servo.Direction.FORWARD);
            pwm.setPwmRange(new PwmControl.PwmRange(500, 2500));
        }
    }

    String mode() {
        return cr == null ? "Servo" : "CR";
    }

    void start() {
        if (active || motion.fault != null) return;
        try {
            log = new PrintWriter(new File("/storage/emulated/0/FIRST/turret_log.csv"));
            log.println("ms,volts,angle,target,power,position_us,mode,fault");
        } catch (IOException | SecurityException unavailable) {
            log = null;
        }
        active = true;
        motion.start(System.nanoTime());
        send(); // wake the injector before waiting for its analog output
    }

    void update(double target, double stick, long now) {
        if (active && motion.fault == null) {
            volts = voltage(reader);
            motion.update(now, volts, target, stick);
            if (motion.fault == null) send();
        }
        if (motion.fault != null) disable();
        if (log != null && rows < 40000 && (now - lastLog >= 50_000_000L || motion.fault != null)) {
            lastLog = now;
            log.printf(Locale.US, "%d,%.4f,%.2f,%.2f,%.3f,%.1f,%s,%s%n",
                    now / 1_000_000L, volts, motion.angle, motion.target, motion.power,
                    cr == null ? motion.positionUs : Double.NaN, mode(), motion.fault == null ? "" : motion.fault);
            if (++rows % 20 == 0 || motion.fault != null) log.flush();
            if (motion.fault != null) closeLog();
        }
    }

    private void send() {
        try {
            if (cr != null) cr.setPower(motion.power * leftSign);
            else servo.setPosition((Math.round(motion.positionUs) - 500) / 2000.0);
        } catch (RuntimeException failure) {
            motion.fail("servo write failed");
            disable();
        }
    }

    private void disable() {
        if (!active) return;
        if (cr != null) {
            try { cr.setPower(0); } catch (RuntimeException ignored) { /* still disable PWM */ }
        }
        try {
            pwm.setPwmDisable();
            active = false;
        } catch (RuntimeException unavailable) {
            motion.fail("PWM disable failed");
            // Fault path retries next loop.
        }
    }

    void stop() {
        disable();
        closeLog();
    }

    private void closeLog() {
        if (log != null) log.close();
        log = null;
    }

    double volts() {
        return volts;
    }

    double estimate() {
        return motion.ready ? motion.angle : Double.NaN;
    }

    static double voltage(AnalogInput input) {
        try {
            return input == null ? Double.NaN : input.getVoltage();
        } catch (RuntimeException unavailable) {
            return Double.NaN;
        }
    }
}
