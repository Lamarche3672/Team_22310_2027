package org.firstinspires.ftc.teamcode.FinalTeleOp;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.util.RobotLog;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.lynx.LynxNackException;
import com.qualcomm.hardware.lynx.commands.core.LynxGetServoEnableCommand;
import com.qualcomm.hardware.lynx.commands.core.LynxGetServoPulseWidthCommand;

/** Bench measurement only. Disconnect the servo before routing the PWM lead to the MK2 input. */
@com.qualcomm.robotcore.eventloop.opmode.Disabled
@TeleOp(name="TURRET SIGNAL TEST", group="Testing")
public final class TurretSignalTest extends LinearOpMode {
    static final int NEUTRAL_US = 1500;

    static final class Gate {
        private long last, since;
        private boolean sampled, released;
        boolean sending;
        String end;

        boolean update(long now, double volts, boolean held, boolean active) {
            if (end != null) return false;
            if (!active) end = "Stopped";
            else if (!(volts >= 0 && volts <= .002)) end = "Check servo isolation and analog 0";
            else if (sampled && (now <= last || now-last > 100_000_000L)) end = "Sample delay";
            else if (sending) {
                if (!held || now-since >= 3_000_000_000L) end = "Complete";
            } else if (!held) {
                if (!sampled) since = now;
                if (now-since >= 250_000_000L) released = true;
            } else if (released) {
                sending = true;
                since = now;
            } else since = now;
            last = now;
            sampled = true;
            if (end != null) sending = false;
            return sending;
        }
    }

    @Override public void runOpMode() throws InterruptedException {
        CRServo servo = hardwareMap.get(CRServo.class, "turretServo1");
        PwmControl pwm = (PwmControl) servo;
        pwm.setPwmDisable();
        AnalogInput sensor = hardwareMap.get(AnalogInput.class, "turretAngle0");
        LynxModule hub = hardwareMap.get(LynxModule.class, "Expansion Hub 2");
        int port = servo.getPortNumber();
        if (port != 0 || hub.getModuleAddress()!=2 || !hub.getConnectionInfo().equals(servo.getController().getConnectionInfo()))
            throw new IllegalStateException("Check turret port");
        telemetry.addLine("MK2 INPUT ONLY. Disconnect the turret servo. Leave A released.");
        telemetry.addLine("START keeps output off. Then hold GP1 A for a single 1500 us test.");
        telemetry.update();
        waitForStart();
        Gate gate = new Gate();
        String result = "Stopped";
        int reported = -1;
        boolean issued = false, enabled = false, offConfirmed = false;
        long began = 0;
        try {
            while (opModeIsActive()) {
                double v = TurretAxis.voltage(sensor);
                boolean send = gate.update(System.nanoTime(), v, gamepad1.a, opModeIsActive());
                if (gate.end != null) {
                    result = gate.end;
                    break;
                }
                if (send && !issued) {
                    if (isStopRequested() || !gamepad1.a) break;
                    began = System.nanoTime();
                    pwm.setPulseWidth(NEUTRAL_US);
                    issued = true;
                    reported = new LynxGetServoPulseWidthCommand(hub,port).sendReceive().getPulseWidth();
                    enabled = new LynxGetServoEnableCommand(hub,port).sendReceive().isEnabled();
                    if (reported != NEUTRAL_US || !enabled) {
                        result = "Unexpected Hub output";
                        break;
                    }
                }
                telemetry.addLine(send ? "1500 us to MK2. Release A to stop." :
                        gate.released ? "Servo disconnected? Hold GP1 A for up to 3 s." : "Release A. Checking analog 0.");
                telemetry.update();
                sleep(10);
            }
        } catch (LynxNackException failure) {
            result = "Hub readback failed";
        } finally {
            pwm.setPwmDisable();
            long elapsedMs = issued ? (System.nanoTime()-began)/1_000_000L : 0;
            try {
                if (!Thread.currentThread().isInterrupted()) {
                    offConfirmed = !new LynxGetServoEnableCommand(hub,port).sendReceive().isEnabled();
                    if (!offConfirmed) pwm.setPwmDisable();
                }
            } catch (LynxNackException unavailable) {
                offConfirmed = false;
            } catch (InterruptedException stopped) {
                Thread.currentThread().interrupt();
            }
            RobotLog.ii("TurretSignal", "issued=%b requested_us=%d hub_us=%d enabled=%b duration_ms=%d off_confirmed=%b result=%s",
                    issued, NEUTRAL_US, reported, enabled, elapsedMs, offConfirmed, result);
        }
        telemetry.addData(offConfirmed ? "Output off" : "Output unconfirmed - STOP", result);
        if (reported>=0) telemetry.addData("Hub readback (us)",reported);
        telemetry.update();
        while (opModeIsActive()) sleep(100);
    }
}
