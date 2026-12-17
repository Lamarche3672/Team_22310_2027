package org.firstinspires.ftc.teamcode.FinalTeleOp;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.PwmControl;
import java.io.IOException;
import java.io.PrintWriter;

@TeleOp(name="TURRET NEUTRAL CHECK", group="Testing")
public final class TurretNeutralCheck extends LinearOpMode {
    @Override public void runOpMode() {
        AnalogInput sensor = hardwareMap.get(AnalogInput.class, "turretAngle0");
        PwmControl pwm = (PwmControl)hardwareMap.get(CRServo.class, "turretServo1");
        pwm.setPwmDisable();
        telemetry.addLine("Clear turret. START checks 1500 us only. No direction tests.");
        telemetry.update();
        waitForStart();
        if (!opModeIsActive()) return;
        String result="End of short pulse";
        try (PrintWriter out=new PrintWriter("/sdcard/FIRST/turret_neutral.csv")) {
            out.println("ms,command_us,volts");
            long start=System.nanoTime();
            double base=Double.NaN;
            for (int i=0;i<15 && opModeIsActive();i++) {
                double v=TurretAxis.voltage(sensor);
                out.println((System.nanoTime()-start)/1000000+",0,"+v);
                double a=TurretMotion.degrees(v);
                if (Double.isFinite(a)) {
                    if (Math.abs(a)>55 || (Double.isFinite(base) && Math.abs(a-base)>1.5))
                        throw new IllegalStateException("Center turret and verify sensor");
                    base=a;
                } else if (!(v>=0 && v<0.05) || Double.isFinite(base)) {
                    throw new IllegalStateException("Invalid baseline");
                }
                sleep(10);
            }
            if (!opModeIsActive()) return;
            long begin=System.nanoTime(), last=begin;
            try {
                pwm.setPulseWidth(1500);
                while (opModeIsActive() && System.nanoTime()-begin < 200000000L) {
                    double v=TurretAxis.voltage(sensor);
                    long now=System.nanoTime();
                    out.println((now-start)/1000000+",1500,"+v);
                    double a=TurretMotion.degrees(v);
                    if (now-last>80000000L) { result="Delayed reading"; break; }
                    last=now;
                    if (!Double.isFinite(a)) {
                        if (Double.isFinite(base) || !(v>=0 && v<0.05) || now-begin>50000000L) {
                            result="No valid feedback"; break;
                        }
                    } else {
                        if (!Double.isFinite(base)) base=a;
                        if (Math.abs(a)>55 || Math.abs(a-base)>1.5) {
                            result="Angle changed"; break;
                        }
                    }
                    sleep(5);
                }
            } finally {
                pwm.setPwmDisable();
            }
            for (int i=0;i<65 && opModeIsActive();i++) {
                double v=TurretAxis.voltage(sensor);
                out.println((System.nanoTime()-start)/1000000+",0,"+v);
                sleep(10);
            }
            out.println(result);
            if(out.checkError()) result="Log write failed";
        } catch (IOException | RuntimeException e) {
            result=e.getMessage();
        }
        telemetry.addData("Output off",result);
        telemetry.update();
        while (opModeIsActive()) sleep(100);
    }
}
