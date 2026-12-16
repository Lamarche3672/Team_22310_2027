package org.firstinspires.ftc.teamcode.FinalTeleOp;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.PwmControl;

/**
 * Direction finder: START spins the turret CR servo at +0.2 power for a second and logs
 * the analog reader before and after to /sdcard/FIRST/turret_spin_test.txt. Watch which
 * way the turret turns and report it.
 */
@Disabled
@TeleOp(name = "TURRET SPIN TEST", group = "TeamCode")
public class TurretSpinTest extends LinearOpMode {
    private static final String OUT_PATH = "/storage/emulated/0/FIRST/turret_spin_test.txt";

    @Override
    public void runOpMode() throws InterruptedException {
        AnalogInput reader = hardwareMap.tryGet(AnalogInput.class, MainTurretTeleOp.CR_ANGLE_0_NAME);
        CRServo servo = hardwareMap.tryGet(CRServo.class, MainTurretTeleOp.SERVO_1_NAME);
        if (reader == null || servo == null) {
            telemetry.addLine("missing " + (reader == null ? MainTurretTeleOp.CR_ANGLE_0_NAME : MainTurretTeleOp.SERVO_1_NAME));
            telemetry.update();
            return;
        }
        if (servo instanceof PwmControl) {
            ((PwmControl) servo).setPwmRange(new PwmControl.PwmRange(910, 1610));
        }
        telemetry.addLine("START = +0.2 power for 1s. Watch the turret.");
        telemetry.update();
        waitForStart();
        double before = reader.getVoltage();
        servo.setPower(0.2);
        sleep(1000);
        servo.setPower(0);
        double after = reader.getVoltage();
        String line = String.format("before_V=%.3f after_V=%.3f%n", before, after);
        telemetry.addLine(line);
        telemetry.update();
        try (java.io.FileWriter out = new java.io.FileWriter(new java.io.File(OUT_PATH), true)) {
            out.write(line);
        } catch (java.io.IOException ignored) {
        }
        sleep(3000);
    }
}
