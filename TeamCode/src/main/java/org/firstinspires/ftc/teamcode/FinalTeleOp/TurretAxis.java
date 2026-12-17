package org.firstinspires.ftc.teamcode.FinalTeleOp;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.lynx.LynxNackException;
import com.qualcomm.hardware.lynx.commands.core.LynxGetServoEnableCommand;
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
    private final double neutralUs;
    private double volts = Double.NaN;
    private boolean active, stopped, baseline;
    private long baselineStart, steadySince;
    private double reference = Double.NaN;
    private PrintWriter log;
    private long lastLog;
    private double lastVolts;
    private long lastSample, faultTime;
    private int rows;
    private boolean outputOff;
    interface OffCheck { boolean disabled(); }
    private final OffCheck checkOff;

    static TurretAxis onHub(CRServo servo, AnalogInput sensor, LynxModule hub) {
        if (servo==null || servo.getPortNumber()!=0 || hub.getModuleAddress()!=2 ||
                !hub.getConnectionInfo().equals(servo.getController().getConnectionInfo()))
            throw new IllegalArgumentException("Check Expansion Hub 2, servo 0");
        return new TurretAxis(null,servo,sensor,readCalibration(),()->{
            try {
                return !new LynxGetServoEnableCommand(hub,0).sendReceive().isEnabled();
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
                return false;
            } catch (LynxNackException e) {
                return false;
            }
        });
    }

    TurretAxis(Servo servo, CRServo cr, AnalogInput reader) {
        this(servo, cr, reader, cr == null ? null : readCalibration());
    }

    private static Properties readCalibration() {
        Properties settings = new Properties();
        try (FileInputStream in = new FileInputStream(CR_PROFILE)) {
            settings.load(in);
            if (!"MINIMK2-CR-1".equals(settings.getProperty("calibration")))
                throw new IllegalArgumentException("Run TURRET CR CALIBRATION first");
        } catch (IOException | SecurityException unavailable) {
            throw new IllegalArgumentException("missing turret_cr.properties - calibrate CR first");
        }
        return settings;
    }

    TurretAxis(Servo servo, CRServo cr, AnalogInput reader, Properties settings) {
        this(servo,cr,reader,settings,()->!((PwmControl)cr).isPwmEnabled());
    }

    TurretAxis(Servo servo, CRServo cr, AnalogInput reader, Properties settings, OffCheck checkOff) {
        this.checkOff=checkOff;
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
            pwm.setPwmDisable();
        } else {
            neutralUs = Double.NaN;
            leftSign = 0;
            servo.setDirection(Servo.Direction.FORWARD);
            pwm.setPwmRange(new PwmControl.PwmRange(500, 2500));
        }
    }

    String mode() {
        return cr == null ? "Servo" : "CR";
    }

    void start() {
        if (stopped || active || baseline || motion.fault != null) return;
        try {
            File current = new File("/storage/emulated/0/FIRST/turret_log.csv");
            if (current.isFile() && !current.renameTo(new File(current.getParentFile(), "turret_previous.csv"))) {
                throw new IOException("Cannot rotate turret log");
            }
            log = new PrintWriter(current);
            log.println("ms,volts,angle,target,power,pulse_us,mode,fault,stick,blocked_side,rotation_deg,previous_v,dt_ms,event");
        } catch (IOException | SecurityException unavailable) {
            log = null;
        }
        if (cr != null) {
            baseline = true;
            baselineStart = System.nanoTime();
            return;
        }
        active = true;
        motion.start(System.nanoTime());
        send();
    }

    boolean checkingBaseline() { return baseline; }

    // If the reader is already live, record its resting angle before PWM.
    // A cold injector may instead hold the line at zero until the first pulse.
    private void sampleBaseline(long now) {
        double a = TurretMotion.continuousDegrees(volts);
        if (now-baselineStart >= 2_000_000_000L) {
            motion.fail("sensor moving before neutral");
        } else if (Double.isFinite(a)) {
            if (!Double.isFinite(reference) || now<=lastSample || now-lastSample>100_000_000L
                    || Math.abs(TurretMotion.wrap(a-reference))>.75) {
                reference = a;
                steadySince = now;
            }
            if (now-steadySince < 250_000_000L) return;
        } else if (Double.isFinite(reference) || !(volts>=0 && volts<=.002)) {
            motion.fail("invalid feedback before neutral");
        } else if (now-baselineStart < 250_000_000L) return;
        baseline = false;
        if (motion.fault!=null) return;
        motion.start(now);
        motion.update(now, volts, Double.NaN, 0);
        active = true;
        send();
    }

    void update(double target, double stick, long now) {
        update(target, stick, now, false);
    }

    void update(double target, double stick, long now, boolean retryClick) {
        if (stopped) return;
        double previousV = lastSample==0 ? Double.NaN : volts;
        boolean retry = false;
        if (!active && motion.fault != null && log != null && !motion.watchNeutral) {
            if (now-faultTime > 1_000_000_000L) closeLog();
            else volts = voltage(reader);
        }
        if (!active && motion.watchNeutral) {
            volts = voltage(reader);
            retry = motion.observeOff(now, volts, retryClick && stick==0 && Double.isNaN(target));
            if (retry) {
                active = true;
                faultTime = 0;
                send();
            }
        }
        boolean wasOff = outputOff;
        boolean sampling = baseline;
        if (sampling) {
            volts = voltage(reader);
            sampleBaseline(now);
        }
        double intervalMs = lastSample==0 ? 0 : (now-lastSample)/1e6;
        lastSample = now;
        if (!sampling && !retry && active && motion.fault == null) {
            volts = voltage(reader);
            motion.update(now, volts, target, stick);
            if (motion.fault == null) send();
        }
        if (motion.fault != null) disable();
        boolean nearReset = motion.crossedReset || Math.abs(volts-lastVolts)>2.5
                || (motion.power!=0 && (volts<.30 || volts>3.0));
        boolean off = motion.fault != null && !active;
        if (off && faultTime==0) faultTime=now;
        if (log != null && rows < 40000 && (wasOff!=outputOff || motion.checkingIdle() || now-lastLog>=50_000_000L || !motion.ready && !motion.retryReady || nearReset
                || motion.fastSweep || motion.verifiedStep || motion.checkingReset())) {
            lastLog = now;
            lastVolts = volts;
            log.printf(Locale.US, "%d,%.4f,%.2f,%.2f,%.3f,%.1f,%s,%s,%.3f,%d,%.2f,%.4f,%.2f,%s%n",
                    now / 1_000_000L, volts, (off || baseline) && cr!=null ? TurretMotion.continuousDegrees(volts) : motion.angle,
                    motion.target, motion.power,
                    off || outputOff || baseline ? 0 : cr == null ? motion.positionUs : crPulse(), mode(), motion.fault == null ? "" : motion.fault,
                    stick, motion.blockedSide, motion.rotation, previousV, intervalMs,
                    baseline ? "before PWM" : sampling && active ? "first neutral" :
                    retry ? "neutral recheck" : motion.retryReady ? "off stable" : motion.watchNeutral ? "off watching"
                            : off ? "disabled" : motion.checkingIdle() ? "idle check" : outputOff ? "idle PWM off"
                            : motion.crossedReset ? "wrap" : motion.blockedSide!=0 ? "blocked"
                            : motion.checkingReset() ? "check reset" : motion.verifiedStep ? "sweep verified" : motion.stalledMs>=120 ? "no progress" : motion.fastSweep ? "fast sweep" : "");
            if (++rows % 20 == 0 || faultTime==now || retry) log.flush();
        }
    }

    private double crPulse() {
        return Math.round(neutralUs + 350 * motion.power * leftSign);
    }

    private void send() {
        try {
            if (cr != null && motion.canPark()) {
                if (!outputOff) {
                    pwm.setPwmDisable();
                    outputOff = true;
                    if (!checkOff.disabled()) {
                        motion.fail("idle PWM off unconfirmed");
                        disable();
                        return;
                    }
                    motion.parked = true;
                }
                return;
            }
            if (cr != null) {
                outputOff = false;
                pwm.setPulseWidth(crPulse());
            }
            else servo.setPosition((Math.round(motion.positionUs) - 500) / 2000.0);
        } catch (RuntimeException failure) {
            motion.fail("servo write failed");
            disable();
        }
    }

    private void disable() {
        if (!active) return;
        if (outputOff && motion.parked) { active=false; return; }
        if (cr != null && !outputOff) {
            try { pwm.setPulseWidth(neutralUs); } catch (RuntimeException ignored) { /* still disable PWM */ }
        }
        try {
            pwm.setPwmDisable();
            active = false;
        } catch (RuntimeException unavailable) {
            motion.watchNeutral = false;
            motion.fail("PWM disable failed");
            // Fault path retries next loop.
        }
    }

    void stop() {
        stopped = true;
        baseline = false;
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
