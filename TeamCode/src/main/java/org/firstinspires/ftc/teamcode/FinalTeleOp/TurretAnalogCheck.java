package org.firstinspires.ftc.teamcode.FinalTeleOp;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Servo;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;

/**
 * Wiring checker for turret angle readers. Reads both analog inputs and the
 * turret servo presence about five times a second, shows them on telemetry, and
 * writes the same line to /sdcard/FIRST/turret_analog_check.txt so it can be read
 * over USB without a Driver Station. Stop the OpMode to end logging.
 */
@Utility(name = "Turret Analog Check", description = "Read the turret angle inputs with outputs idle")
public class TurretAnalogCheck extends LinearOpMode {
    private static final String OUT_PATH = "/storage/emulated/0/FIRST/turret_analog_check.txt";

    @Override
    public void runOpMode() throws InterruptedException {
        AnalogInput a0 = hardwareMap.tryGet(AnalogInput.class, MainTurretTeleOp.CR_ANGLE_0_NAME);
        AnalogInput a1 = hardwareMap.tryGet(AnalogInput.class, MainTurretTeleOp.CR_ANGLE_1_NAME);
        boolean found = hardwareMap.tryGet(CRServo.class, MainTurretTeleOp.SERVO_1_NAME) != null
                || hardwareMap.tryGet(Servo.class, MainTurretTeleOp.SERVO_1_NAME) != null;
        StringBuilder problems = new StringBuilder();
        if (a0 == null) problems.append("missing analog input " + MainTurretTeleOp.CR_ANGLE_0_NAME + "; ");
        if (!found) problems.append("missing servo " + MainTurretTeleOp.SERVO_1_NAME + "; ");
        if (a1 == null) telemetry.addLine("Only one reader (" + MainTurretTeleOp.CR_ANGLE_0_NAME + ") - fine, channel 1 unused.");
        telemetry.addLine(problems.length() == 0 ? "Required devices found. Injector may be off." : "PROBLEMS: " + problems);
        telemetry.addLine("START logs to FIRST/turret_analog_check.txt");
        telemetry.update();
        waitForStart();

        try (FileWriter out = new FileWriter(new File(OUT_PATH))) {
            out.write("elapsed_ms,angle0_V,angle1_V,difference_V,servo_found\n");
            long t0 = System.nanoTime();
            while (opModeIsActive()) {
                double v0 = TurretAxis.voltage(a0);
                double v1 = TurretAxis.voltage(a1);
                String line = String.format("%.0f,%.3f,%.3f,%.3f,%s%n",
                        (System.nanoTime() - t0) / 1e6, v0, v1, v0 - v1, found);
                telemetry.addData("angle0 (V)", "%.3f", v0);
                telemetry.addData("angle1 (V)", "%.3f", v1);
                telemetry.addData("file", OUT_PATH);
                telemetry.update();
                out.write(line);
                out.flush();
                idle();
            }
        } catch (IOException e) {
            telemetry.addLine("Could not write log file: " + e);
            telemetry.update();
        }
    }
}
