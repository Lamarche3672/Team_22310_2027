package org.firstinspires.ftc.teamcode.FinalTeleOp;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.VoltageUnit;
import org.firstinspires.ftc.teamcode.FinalAuto.pedro.PedroTuning.Constants;
import org.firstinspires.ftc.teamcode.Shared.IntakeAndIndex;

import java.io.FileWriter;
import java.io.IOException;
import java.io.PrintWriter;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;
import java.util.StringJoiner;
import java.util.function.DoubleSupplier;

@TeleOp(name = "ROBOT DIAGNOSTICS", group = "Testing")
public class RobotDiagnostics extends LinearOpMode {
    private static final String REPORT = "/sdcard/FIRST/robot_diagnostics.csv";
    private static final long RUN_MS = 60_000;

    @Override
    public void runOpMode() throws InterruptedException {
        AnalogInput angle0 = hardwareMap.tryGet(AnalogInput.class, MainTurretTeleOp.CR_ANGLE_0_NAME);
        AnalogInput angle1 = hardwareMap.tryGet(AnalogInput.class, MainTurretTeleOp.CR_ANGLE_1_NAME);
        GoBildaPinpointDriver pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class,
                Constants.localizerConfig.name.get());
        Limelight3A camera = hardwareMap.tryGet(Limelight3A.class, "limelight");
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        hubs.sort(Comparator.comparingInt(LynxModule::getModuleAddress));

        telemetry.addLine("START records 60 seconds with outputs idle by default.");
        telemetry.addData("Angle 0 config", connection(angle0));
        telemetry.addData("Angle 1 config", connection(angle1));
        telemetry.update();
        waitForStart();
        if (!opModeIsActive()) return;

        // Start camera polling only. Use its current pipeline, and read the Pinpoint as configured.
        if (camera != null) camera.start();
        try (PrintWriter report = new PrintWriter(new FileWriter(REPORT))) {
            writeHeader(report, angle0, angle1, pinpoint, camera, hubs);
            long start = System.nanoTime();
            while (opModeIsActive()) {
                long elapsed = (System.nanoTime() - start) / 1_000_000;
                if (elapsed >= RUN_MS) break;

                double v0 = angle0 == null ? Double.NaN : TurretAxis.voltage(angle0);
                double v1 = angle1 == null ? Double.NaN : TurretAxis.voltage(angle1);
                report.printf(Locale.US, "%d,%.3f,%.3f,%.1f,%s,%s,%s",
                        elapsed, v0, v1, TurretMotion.continuousDegrees(v0), false,
                        inputs(gamepad1), inputs(gamepad2));
                writePinpoint(report, pinpoint);
                writeCamera(report, camera);
                for (LynxModule hub : hubs) writeHub(report, hub);
                report.println();
                if (report.checkError()) throw new IOException("Could not write the diagnostics report");

                telemetry.addData("Turret analog 0 / 1 (V)", "%.3f / %.3f", v0, v1);
                telemetry.addData("Gamepad 1 Y / right stick X", "%s / %.2f", gamepad1.y, gamepad1.right_stick_x);
                telemetry.addData("Recording", "%d / 60 seconds", elapsed / 1_000);
                telemetry.update();
                sleep(100);
            }
            telemetry.addLine("Diagnostics saved. Tap STOP.");
        } catch (IOException | RuntimeException error) {
            telemetry.addData("Diagnostics error", error.getMessage());
        } finally {
            if (camera != null) camera.pause();
        }
        telemetry.update();
        while (opModeIsActive()) sleep(100);
    }

    private void writeHeader(PrintWriter report, AnalogInput angle0, AnalogInput angle1,
                             GoBildaPinpointDriver pinpoint, Limelight3A camera, List<LynxModule> hubs) {
        report.println("# Robot diagnostics started " + System.currentTimeMillis());
        report.println("# turretAngle0: " + connection(angle0));
        report.println("# turretAngle1: " + connection(angle1));
        report.println("# Pinpoint: " + connection(pinpoint));
        report.println("# Limelight: " + connection(camera));
        report.println("# gamepad fields: id|left x|left y|right x|right y|left trigger|right trigger|held buttons");
        for (String name : new String[]{MainTurretTeleOp.SERVO_1_NAME, MainTurretTeleOp.SERVO_2_NAME,
                IntakeAndIndex.GATE_NAME}) {
            CRServo continuous = hardwareMap.tryGet(CRServo.class, name);
            Servo positional = hardwareMap.tryGet(Servo.class, name);
            report.println("# " + name + ": " + (continuous == null
                    ? "positional " + connection(positional) : "CR " + connection(continuous)));
        }
        for (DcMotor motor : hardwareMap.getAll(DcMotor.class)) {
            report.println("# Motor " + hardwareMap.getNamesOf(motor) + ": " + connection(motor));
        }
        report.print("elapsed_ms,turret_0_V,turret_1_V,calibrated_turret_deg,neutral_pwm_on,gamepad1,gamepad2,"
                + "pinpoint_status,pinpoint_x_in,pinpoint_y_in,pinpoint_heading_deg,pinpoint_x_ticks,pinpoint_y_ticks,"
                + "limelight_connected,limelight_pipeline,limelight_valid,limelight_age_ms,limelight_tx_deg,"
                + "limelight_ty_deg,limelight_tag_ids");
        for (LynxModule hub : hubs) {
            String prefix = ",hub" + hub.getModuleAddress() + "_";
            report.print(prefix + "input_V" + prefix + "current_A" + prefix + "bulk_ok");
            for (int port = 0; port < 4; port++) report.print(prefix + "analog" + port + "_V");
            for (int port = 0; port < 4; port++) {
                report.print(prefix + "motor" + port + "_ticks" + prefix + "motor" + port + "_ticks_s");
            }
        }
        report.println();
        report.flush();
    }

    private static void writeHub(PrintWriter report, LynxModule hub) {
        LynxModule.BulkData data = hub.getBulkData();
        boolean available = !data.isFake();
        report.printf(Locale.US, ",%.3f,%.3f,%s",
                read(() -> hub.getInputVoltage(VoltageUnit.VOLTS)),
                read(() -> hub.getCurrent(CurrentUnit.AMPS)), available);
        for (int port = 0; port < 4; port++) {
            report.printf(Locale.US, ",%.3f", available ? data.getAnalogInputVoltage(port) : Double.NaN);
        }
        for (int port = 0; port < 4; port++) {
            if (available) report.printf(Locale.US, ",%d,%d",
                    data.getMotorCurrentPosition(port), data.getMotorVelocity(port));
            else report.print(",,");
        }
    }

    private static void writePinpoint(PrintWriter report, GoBildaPinpointDriver pinpoint) {
        if (pinpoint == null) {
            report.print(",missing,,,,,");
            return;
        }
        try {
            pinpoint.update();
            report.printf(Locale.US, ",%s,%.3f,%.3f,%.2f,%d,%d", pinpoint.getDeviceStatus(),
                    pinpoint.getPosX(DistanceUnit.INCH), pinpoint.getPosY(DistanceUnit.INCH),
                    pinpoint.getHeading(AngleUnit.DEGREES), pinpoint.getEncoderX(), pinpoint.getEncoderY());
        } catch (RuntimeException unavailable) {
            report.print(",read_error,,,,,");
        }
    }

    private static void writeCamera(PrintWriter report, Limelight3A camera) {
        boolean connected = camera != null && camera.isConnected();
        LLResult frame = connected ? camera.getLatestResult() : null;
        if (frame == null) {
            report.print("," + connected + ",,,,,,");
            return;
        }
        StringJoiner tags = new StringJoiner("|");
        for (FiducialResult tag : frame.getFiducialResults()) tags.add(Integer.toString(tag.getFiducialId()));
        report.printf(Locale.US, ",%s,%d,%s,%d,%.2f,%.2f,%s", connected, frame.getPipelineIndex(),
                frame.isValid(), frame.getStaleness(), frame.getTx(), frame.getTy(), tags);
    }

    private static String connection(HardwareDevice device) {
        return device == null ? "missing" : device.getConnectionInfo();
    }

    private static double read(DoubleSupplier reading) {
        try {
            return reading.getAsDouble();
        } catch (RuntimeException unavailable) {
            return Double.NaN;
        }
    }

    private static String inputs(Gamepad pad) {
        StringJoiner buttons = new StringJoiner("+");
        if (pad.y) buttons.add("Y");
        if (pad.a) buttons.add("A");
        if (pad.x) buttons.add("X");
        if (pad.b) buttons.add("B");
        if (pad.left_bumper) buttons.add("LB");
        if (pad.right_bumper) buttons.add("RB");
        if (pad.left_stick_button) buttons.add("LS");
        if (pad.right_stick_button) buttons.add("RS");
        if (pad.dpad_up) buttons.add("UP");
        if (pad.dpad_down) buttons.add("DOWN");
        if (pad.dpad_left) buttons.add("LEFT");
        if (pad.dpad_right) buttons.add("RIGHT");
        if (pad.start) buttons.add("START");
        if (pad.back) buttons.add("BACK");
        return String.format(Locale.US, "%d|%.2f|%.2f|%.2f|%.2f|%.2f|%.2f|%s",
                pad.getGamepadId(), pad.left_stick_x, pad.left_stick_y, pad.right_stick_x,
                pad.right_stick_y, pad.left_trigger, pad.right_trigger, buttons);
    }
}
