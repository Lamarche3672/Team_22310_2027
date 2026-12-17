package org.firstinspires.ftc.teamcode.FinalTeleOp;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.PwmControl;
import java.io.FileInputStream;
import java.io.IOException;
import java.io.PrintWriter;
import java.util.Properties;

@TeleOp(name="TURRET RETURN RIGHT",group="Testing")
public final class TurretReturn extends LinearOpMode {
    @Override public void runOpMode() {
        CRServo servo=hardwareMap.get(CRServo.class,"turretServo1");
        AnalogInput sensor=hardwareMap.get(AnalogInput.class,"turretAngle0");
        PwmControl pwm=(PwmControl)servo;
        pwm.setPwmDisable();
        Properties profile=new Properties();
        try (FileInputStream file=new FileInputStream("/sdcard/FIRST/turret_cr.properties")) {
            profile.load(file);
        } catch (IOException e) {
            telemetry.addLine("Missing calibration");
            telemetry.update();
            return;
        }
        if (servo.getPortNumber()!=0 || !"MINIMK2-CR-1".equals(profile.getProperty("calibration"))
                || !"1500".equals(profile.getProperty("neutralUs")) || !"1".equals(profile.getProperty("leftSign"))) {
            telemetry.addLine("Wrong port or calibration");
            telemetry.update();
            return;
        }
        telemetry.addLine("Only if it went LEFT past the limit and the RIGHT path is clear.");
        telemetry.addLine("Check cable slack. Hands clear. Release controls before START.");
        telemetry.addData("Angle voltage", TurretAxis.voltage(sensor));
        telemetry.update();
        waitForStart();
        if (!opModeIsActive()) return;
        TurretReturnControl control=new TurretReturnControl();
        String result;
        try (PrintWriter out=new PrintWriter("/sdcard/FIRST/turret_return.csv")) {
            out.println("ms,volts,pulse_us");
            long start=System.nanoTime(), next=0;
            int applied=0;
            try {
                while (opModeIsActive() && !control.finished()) {
                    double v=TurretAxis.voltage(sensor);
                    long ms=(System.nanoTime()-start)/1000000L;
                    boolean released=!gamepad1.left_bumper && !gamepad1.dpad_right;
                    boolean held=gamepad1.left_bumper && gamepad1.dpad_right &&
                            !gamepad1.dpad_left && !gamepad1.dpad_up && !gamepad1.dpad_down;
                    int pulse=control.update(ms,v,released,held);
                    if (pulse!=applied) {
                        if (pulse==0) pwm.setPwmDisable();
                        else pwm.setPulseWidth(pulse);
                        applied=pulse;
                    }
                    out.println(ms+","+v+","+pulse);
                    if (pulse!=1420 && ms>=next) {
                        telemetry.addLine(control.status);
                        telemetry.addData("Volts", "%.3f", v);
                        telemetry.update();
                        out.flush();
                        next=ms+150;
                    }
                    sleep(5);
                }
            } finally {
                pwm.setPwmDisable();
            }
            result=control.status;
            out.println(result);
        } catch (IOException | RuntimeException error) {
            result=error.getMessage();
        }
        telemetry.addData("Return off",result);
        telemetry.update();
        while (opModeIsActive()) sleep(100);
    }
}
