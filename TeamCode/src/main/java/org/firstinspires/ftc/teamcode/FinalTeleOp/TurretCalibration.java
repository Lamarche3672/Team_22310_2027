package org.firstinspires.ftc.teamcode.FinalTeleOp;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.lynx.LynxNackException;
import com.qualcomm.hardware.lynx.commands.core.LynxGetServoEnableCommand;
import com.qualcomm.hardware.lynx.commands.core.LynxGetServoPulseWidthCommand;
import java.io.File;
import java.io.IOException;
import java.io.FileOutputStream;
import java.util.Properties;
import java.io.PrintWriter;


@TeleOp(name="TURRET CR CALIBRATION", group="Testing")
public final class TurretCalibration extends LinearOpMode {
    // End early at three degrees of indicated movement.
    private static final int JOG_US = 80, JOG_MS = 65;
    private PwmControl pwm;
    private LynxModule hub;
    private int port;

    private void verifyOutput(int requested) {
        try {
            int pulse = new LynxGetServoPulseWidthCommand(hub,port).sendReceive().getPulseWidth();
            boolean enabled = new LynxGetServoEnableCommand(hub,port).sendReceive().isEnabled();
            report.println("# requested="+requested+" hub_us="+pulse+" enabled="+enabled);
            if (!enabled || pulse!=requested) throw new IllegalStateException("Hub pulse mismatch");
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
            throw new IllegalStateException("Stopped");
        } catch (LynxNackException e) {
            throw new IllegalStateException("Hub refused pulse readback");
        }
    }
    private AnalogInput sensor;
    private PrintWriter report;
    private long start;
    private double origin = Double.NaN;

    private double sample(int offset) {
        double voltage = TurretAxis.voltage(sensor);
        double angle = TurretMotion.degrees(voltage);
        report.println(((System.nanoTime()-start)/1000000)+","+(1500+offset)+","+angle+","+voltage);
        return angle;
    }

    private double settledOrigin() {
        long last = System.nanoTime(), since = last;
        double anchor = Double.NaN;
        int count = 0;
        while (opModeIsActive() && System.nanoTime()-start < 350000000L) {
            double angle = sample(0);
            long now = System.nanoTime();
            if (now-last > 80000000L) throw new IllegalStateException("Startup feedback delayed");
            last = now;
            if (!Double.isFinite(angle) || Math.abs(angle)>55) {
                if (count>=3) throw new IllegalStateException("Lost startup feedback or outside center");
                count=0;
            } else if (count==0 || Math.abs(angle-anchor)>1.5) {
                if (count>=3) throw new IllegalStateException("Startup drift at 1500 us");
                anchor=angle;
                since=now;
                count=1;
            } else if (++count>=6 && now-since>=100000000L) {
                return angle;
            }
            sleep(10);
        }
        throw new IllegalStateException("No stable angle near center");
    }

    private double phase(int offset, int duration, double limit) {
        double base = sample(0), angle = base;
        if (!Double.isFinite(base) || Math.abs(base) > 55) throw new IllegalStateException("Check sensor and center turret");
        long begin = System.nanoTime(), last = begin;
        if (!opModeIsActive()) throw new IllegalStateException("Stopped");
        try {
            pwm.setPulseWidth(1500 + offset);
            verifyOutput(1500 + offset);
            while (opModeIsActive()) {
                angle = sample(offset);
                long now = System.nanoTime();
                if (!Double.isFinite(angle)) throw new IllegalStateException("Lost angle feedback");
                if (Math.abs(angle-origin)>9) throw new IllegalStateException("Outside 9 degree test range");
                if (now-last>80000000L) throw new IllegalStateException("Feedback delayed over 80 ms");
                last = now;
                if (Math.abs(angle-base)>limit) {
                    if (offset==0) throw new IllegalStateException("Drift at 1500 us");
                    break;
                }
                if (now-begin>=duration*1000000L) break;
                sleep(offset == 0 ? 10 : 4);
            }
            if (!opModeIsActive()) throw new IllegalStateException("Stopped");
            return angle;
        } finally {
            pwm.setPulseWidth(1500);
        }
    }

    private double jogAndSettle(int offset, double from, int holdMs) {
        phase(offset,JOG_MS,3);
        // The sensor can still show travel after the neutral command.
        long begin=System.nanoTime(), last=begin;
        verifyOutput(1500);
        double low=Double.POSITIVE_INFINITY, high=Double.NEGATIVE_INFINITY;
        while (opModeIsActive()) {
            double angle=sample(0);
            long now=System.nanoTime();
            if (!Double.isFinite(angle) || now-last>80000000L)
                throw new IllegalStateException("Missing or delayed feedback after jog");
            if (Math.abs(angle-origin)>9 || Math.abs(angle-from)>9 || Math.abs(angle)>65)
                throw new IllegalStateException("Outside jog travel margin");
            last=now;
            if (now-begin>=180000000L) {
                low=Math.min(low,angle);
                high=Math.max(high,angle);
                if (high-low>1.5) throw new IllegalStateException("Continued drift after jog");
                if (now-begin>=(180L+holdMs)*1000000L) return angle;
            }
            sleep(5);
        }
        throw new IllegalStateException("Stopped");
    }

    @Override public void runOpMode() {
        CRServo servo = hardwareMap.get(CRServo.class,"turretServo1");
        sensor = hardwareMap.get(AnalogInput.class,"turretAngle0");
        port = servo.getPortNumber();
        hub = hardwareMap.get(LynxModule.class, "Expansion Hub 2");
        if (port!=0 || hub.getModuleAddress()!=2) throw new IllegalStateException("Check turret wiring");
        pwm = (PwmControl) servo;
        servo.setDirection(DcMotorSimple.Direction.FORWARD);
        pwm.setPwmDisable();
        telemetry.addLine("Clear turret. START: 4 s neutral, then two 65 ms jogs (1420 / 1580 us).");
        telemetry.update();
        waitForStart();
        if (!opModeIsActive()) return;
        File dir = new File("/sdcard/FIRST");
        String result;
        int sign=0;
        try (PrintWriter log = new PrintWriter(new File(dir,"turret_calibration.csv"))) {
            File profile = new File(dir,"turret_cr.properties");
            if (profile.exists() && !profile.renameTo(new File(dir,"turret_cr-"+System.currentTimeMillis()+".bak")))
                throw new IOException("Cannot back up previous profile");
            report=log;
            log.println("ms,pulse_us,angle,volts");
            start=System.nanoTime();
            try {
                pwm.setPulseWidth(1500);
                origin=settledOrigin();
                double a=phase(0,4000,1.5);
                if (Math.abs(a-origin)>1.5) throw new IllegalStateException("Startup drift");
                double b=jogAndSettle(-JOG_US,a,600);
                if (Math.abs(b-a)<1) throw new IllegalStateException("No clear response at 1420 us");
                double c=jogAndSettle(JOG_US,b,1200);
                if (Math.abs(c-b)<1 || (b-a)*(c-b)>=0 || Math.abs(c-a)>4)
                    throw new IllegalStateException("Direction or return inconclusive");
                sign=c>b?1:-1;
                result="PASS neutralUs=1500 leftSign="+sign;
            } catch (RuntimeException error) {
                result="STOP: "+error.getMessage();
            } finally {
                pwm.setPwmDisable();
            }
            log.println(result);
            if (log.checkError()) throw new IOException("Log write failed");
            if (sign!=0 && opModeIsActive()) {
                Properties settings = new Properties();
                settings.setProperty("calibration","MINIMK2-CR-1");
                settings.setProperty("neutralUs","1500");
                settings.setProperty("leftSign",Integer.toString(sign));
                File temp = new File(dir,"turret_cr.tmp");
                try (FileOutputStream out = new FileOutputStream(temp)) {
                    settings.store(out,"MINI MK2 direction and neutral");
                    out.getFD().sync();
                }
                if (!temp.renameTo(profile)) throw new IOException("Cannot install calibration");
            }
        } catch (IOException | RuntimeException ex) {
            result="STOP: "+ex.getMessage();
        }
        telemetry.addLine(result);
        telemetry.update();
        while (opModeIsActive()) sleep(100);
    }
}
