package org.firstinspires.ftc.teamcode.Shared;

import com.qualcomm.robotcore.exception.TargetPositionNotSetException;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * The intake roller and the index belt (the "upside-down treadmill" that carries pollen from
 * the intake up to the flywheels). Teleop and autonomous both drive them through this class,
 * so the directions and speeds are written down in exactly one place.
 *
 * Callers say what they want in plain terms:
 *   intake:  +1 = pull pollen in, -1 = push it back out
 *   index:   +1 = carry pollen toward the shooter, -1 = back toward the intake
 * and this class turns that into motor powers.
 *
 * Call update() every loop: powers are ramped up over a fraction of a second instead of
 * jumping, because a motor going from 0 to full in one step pulls a current spike that the
 * battery feels. Slowing down and stopping are immediate.
 *
 * The turret robot also has a GATE: a servo (REV Smart Robot Servo) that stops pollen just
 * before the flywheels. It is optional, and it follows what the belt is doing, so every
 * OpMode gets it right without knowing about it:
 *   feeding the shooter, or spitting out   gate open (feeding: the belt waits for it to swing)
 *   intake (loading)                        gate shut: pollen queue up against it
 *   belt stopped                            gate shuts GATE_STAYS_OPEN_SECONDS later
 * The gate does not move until the first command after START, so nothing moves during INIT.
 */
public final class IntakeAndIndex {
    public static final double INTAKE_POWER = 0.95;
    /** Feeding the shooter is the one job where the belt cannot be too quick: full power. */
    public static final double INDEX_FEED_POWER = 1.0;
    /**
     * Spitting pollen back out: the belt runs backwards at the same power as the intake
     * roller, so the two move pollen at the same rate and nothing bunches up between them.
     * It was 0.25 for a while, and that was not enough to turn the belt at all.
     */
    public static final double INDEX_OUTTAKE_POWER = INTAKE_POWER;

    /**
     * Loading (intake held, gate shut): the belt carries pollen up to the gate at this. Not full
     * power on purpose: once pollen are queued against the gate the belt just slips over them,
     * and the index is a stiff belt (6.4 A running empty). Holding it under full power keeps
     * that from sitting on the battery for as long as the intake is held.
     */
    public static final double INDEX_LOAD_POWER = 0.7;

    // ---- the gate in front of the flywheels
    public static final String GATE_NAME = "gate_servo";
    /** Servo positions (0 to 1) for gate shut and open. Set them on the robot: see the readme. */
    public static final double GATE_SHUT = 0.5;
    public static final double GATE_OPEN = 0.2;
    /**
     * After the belt stops, the gate stays open this long. The pauses between pollen in an auto
     * volley are shorter than this, so the gate does not snap shut on a pollen halfway through.
     */
    public static final double GATE_STAYS_OPEN_SECONDS = 1.0;
    /**
     * How long the gate takes to swing open. When it opens for a shot the belt waits this long:
     * pollen shoved at a half-open gate jam it, and the gate is the slower of the two.
     */
    public static final double GATE_SWING_SECONDS = 0.15;

    // On this robot a NEGATIVE index motor power carries pollen toward the shooter.
    private static final double INDEX_TOWARD_SHOOTER = -1.0;

    /** Full power is reached in 1/8 of a second (slower on a tired battery). */
    private static final double POWER_RISE_PER_SECOND = 8.0;
    private static final double INDEX_RISE_PER_SECOND = 12.0;

    // Writing a power is a message to the hub, and most loops it has not changed. Small changes
    // are skipped, but everything is re-sent a few times a second in case a hub restarted.
    private static final double WRITE_THRESHOLD = 0.01;
    private static final long RESEND_NANOS = 250_000_000L;

    private final DcMotor intakeMotor;
    private final DcMotor indexMotor;
    private final Battery battery;
    /** null when this robot has no gate. */
    private final Servo gate;

    private double wantedIntake;
    private double wantedIndex;
    private double intakePower;
    private double indexPower;
    private long lastUpdateNanos;
    private double writtenIntake = Double.NaN;
    private double writtenIndex = Double.NaN;
    private long writtenNanos;

    private boolean gateInUse;
    private long gateOpenUntilNanos;
    private long gateOpenedNanos;
    private double writtenGate = Double.NaN;
    private long gateWrittenNanos;
    /** Belt creep asked for by intake() while the gate was still open; update() starts it. */
    private double pendingCreep = Double.NaN;

    public IntakeAndIndex(HardwareMap hardwareMap, Battery battery) {
        this.battery = battery;
        intakeMotor = hardwareMap.get(DcMotor.class, "intake_motor");
        indexMotor = hardwareMap.get(DcMotor.class, "index_motor");
        intakeMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        indexMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        configure();
        gate = hardwareMap.tryGet(Servo.class, GATE_NAME);
        stop();
    }

    private void configure() {
        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        indexMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    /**
     * The general command. Both values are -1 to 1, see the class comment for directions. The
     * belt moving either way opens the gate: forward is a shot, backward is spitting out (a
     * pollen stuck at the flywheels has to be able to come back past it).
     */
    public void command(double intake, double index) {
        pendingCreep = Double.NaN;
        set(intake, index);
        if (index != 0) holdGateOpen(System.nanoTime());
    }

    private void holdGateOpen(long now) {
        if (!isGateOpen(now)) gateOpenedNanos = now;
        gateOpenUntilNanos = now + (long) (GATE_STAYS_OPEN_SECONDS * 1e9);
    }

    private void set(double intake, double index) {
        intake = clamp(intake, -1.0, 1.0);
        index = clamp(index, -1.0, 1.0);
        wantedIntake = intake * INTAKE_POWER;
        wantedIndex = INDEX_TOWARD_SHOOTER * (index >= 0 ? index * INDEX_FEED_POWER : index * INDEX_OUTTAKE_POWER);
        gateInUse = true;
    }

    /**
     * Pull pollen in. indexCreep (0 to 1) runs the belt too, so pollen pack toward the shooter.
     * The gate shuts, so they stop just short of the flywheels.
     *
     * Straight after a shot or an outtake the gate is still open on its timer. Shutting it
     * then caught the pollen that was halfway through, with the belt pushing the next one in
     * behind it. So the roller starts at once, but the belt and the gate wait for the timer,
     * exactly as when every button is let go, and update() starts the belt after that.
     */
    public void intake(double indexCreep) {
        double creep = clamp(indexCreep, 0.0, 1.0);
        if (isGateOpen(System.nanoTime())) {
            set(1.0, 0.0);
            pendingCreep = creep;
            return;
        }
        pendingCreep = Double.NaN;
        set(1.0, creep);
        gateOpenUntilNanos = 0;
    }

    /**
     * Push pollen into the flywheels. scale (0 to 1) comes from FlywheelControl.feedScale(). The
     * gate stays open for as long as this is called, even while scale is 0 between pollen: the
     * shooter menu's "Feed off" pause can be longer than GATE_STAYS_OPEN_SECONDS.
     */
    public void feed(double scale) {
        pendingCreep = Double.NaN;
        set(1.0, clamp(scale, 0.0, 1.0));
        holdGateOpen(System.nanoTime());
    }

    /** Spit everything back out the way it came in. */
    public void outtake() {
        command(-1.0, -1.0);
    }

    /**
     * Motors off at once. The gate is left to its timer: an auto volley stops straight after a
     * pollen has been pushed, and that pollen may be halfway through the gate. update() shuts it
     * a moment later, or the next intake does.
     */
    public void stop() {
        pendingCreep = Double.NaN;
        wantedIntake = 0;
        wantedIndex = 0;
        intakePower = 0;
        indexPower = 0;
        long now = System.nanoTime();
        write(now, true);
        writeGate(now);
    }

    /** Call every loop. */
    public void update() {
        long now = System.nanoTime();
        double dt = lastUpdateNanos == 0 ? 0.0 : Math.min(0.05, (now - lastUpdateNanos) / 1e9);
        lastUpdateNanos = now;
        if (!Double.isNaN(pendingCreep) && !isGateOpen(now)) intake(pendingCreep);
        double maxRise = POWER_RISE_PER_SECOND * battery.accelLimit() * dt;
        intakePower = ramp(intakePower, wantedIntake, maxRise);
        // A pollen that arrives slowly sits against the flywheels and drags them, so the belt
        // gets up to speed quicker than the intake and the battery guard does not slow it.
        // Not instantly, though: the belt is stiff enough to pull 6 A, and a step from 0 to
        // full on top of the flywheels is one more shove at a battery that has browned out.
        double index = wantedIndex;
        boolean towardShooter = wantedIndex * INDEX_TOWARD_SHOOTER > 0;
        if (gate != null && towardShooter && isGateOpen(now) && now - gateOpenedNanos < GATE_SWING_SECONDS * 1e9) {
            index = 0;
        }
        indexPower = ramp(indexPower, index, INDEX_RISE_PER_SECOND * dt);
        write(now, false);
        writeGate(now);
    }

    /** Speeding up is limited; slowing down, stopping and reversing-through-zero are not. */
    private static double ramp(double current, double target, double maxRise) {
        if (target * current < 0) current = 0.0;
        if (Math.abs(target) <= Math.abs(current)) return target;
        return current + clamp(target - current, -maxRise, maxRise);
    }

    private void write(long now, boolean always) {
        boolean resend = always || now - writtenNanos >= RESEND_NANOS;
        if (!resend && !changed(intakePower, writtenIntake) && !changed(indexPower, writtenIndex)) return;
        try {
            intakeMotor.setPower(intakePower);
            indexMotor.setPower(indexPower);
            writtenIntake = intakePower;
            writtenIndex = indexPower;
            writtenNanos = now;
        } catch (TargetPositionNotSetException hubReset) {
            HubReset.forget(intakeMotor, indexMotor);
            writtenNanos = 0;
            try {
                configure();
                intakeMotor.setPower(intakePower);
                indexMotor.setPower(indexPower);
            } catch (TargetPositionNotSetException stillDown) {
                // The hub is still coming back. update() tries again next loop.
            }
        }
    }

    /** Worth sending: a real change, or any change to exactly 0 (stopping must never be skipped). */
    private static boolean changed(double power, double written) {
        return Double.isNaN(written) || (power != written && (power == 0 || Math.abs(power - written) >= WRITE_THRESHOLD));
    }

    private void writeGate(long now) {
        if (gate == null || !gateInUse) return;
        double position = isGateOpen(now) ? GATE_OPEN : GATE_SHUT;
        if (position != writtenGate || now - gateWrittenNanos >= RESEND_NANOS) {
            gate.setPosition(position);
            writtenGate = position;
            gateWrittenNanos = now;
        }
    }

    private boolean isGateOpen(long now) {
        return gateOpenUntilNanos != 0 && now < gateOpenUntilNanos;
    }

    /** "open", "shut", "not moved yet", or null when this robot has no gate. */
    public String gateState() {
        if (gate == null) return null;
        if (!gateInUse) return "not moved yet";
        return isGateOpen(System.nanoTime()) ? "open" : "shut";
    }

    public double intakePower() {
        return intakePower;
    }

    public double indexPower() {
        return indexPower;
    }

    private static double clamp(double value, double low, double high) {
        return Math.max(low, Math.min(high, value));
    }
}
