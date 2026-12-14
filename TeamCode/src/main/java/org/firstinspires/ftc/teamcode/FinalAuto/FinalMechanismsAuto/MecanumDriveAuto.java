package org.firstinspires.ftc.teamcode.FinalAuto.FinalMechanismsAuto;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.exception.TargetPositionNotSetException;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.FinalAuto.pedro.PedroTuning.Constants;
import org.firstinspires.ftc.teamcode.FinalAuto.pedro.PedroTuning.PinpointGuard;
import org.firstinspires.ftc.teamcode.Shared.HiveAim;
import org.firstinspires.ftc.teamcode.Shared.HubReset;

/**
 * The drive for autonomous: Pedro Pathing's Follower, wrapped in commands that cannot hang.
 *
 * Pedro on its own will keep trying to finish a path forever. In a match that means a robot
 * pinned against a wall with the motors pushing until the buzzer. Every drive command here
 * ends on one of three things: it arrived, it ran out of time, or it stopped moving.
 */
public class MecanumDriveAuto {

    // "Settled" = on the spot and nearly at rest. Used before shooting and when parking.
    public static final double SETTLED_DISTANCE_INCHES = 1.5;
    public static final double SETTLED_HEADING_DEGREES = 3.0;
    public static final double SETTLED_SPEED_INCHES_PER_SECOND = 2.0;
    public static final double SETTLED_TURN_DEGREES_PER_SECOND = 10.0;

    // "Stalled" = meant to be driving but barely moving for STALLED_MS: blocked by a wall or
    // another robot. The drive gives up and the routine moves on.
    public static final double STALLED_SPEED_INCHES_PER_SECOND = 1.0;
    public static final double STALLED_TURN_DEGREES_PER_SECOND = 5.0;
    public static final double STALLED_MS = 600;

    /**
     * Pedro turns a speed limit into a fixed motor power (about 0.009 x inches per second).
     * Under 24 in/s that is below what a mecanum drive needs to move at all, so slower limits
     * are bumped up to this.
     */
    public static final double SLOWEST_RELIABLE_INCHES_PER_SECOND = 24;

    // Keeping a slow drive at the speed asked for (see followSlowly). The limit handed to
    // Pedro goes up by SPEED_KEEPER_GAIN in/s for every in/s too slow, each second, up to
    // SPEED_KEEPER_MAX_BOOST times the speed asked for. It is left alone while the robot is
    // getting going and once it is close enough to the end to be slowing down on purpose.
    public static final double SPEED_KEEPER_GAIN = 2.0;
    public static final double SPEED_KEEPER_MAX_BOOST = 2.0;
    public static final double SPEED_KEEPER_START_SECONDS = 0.4;
    public static final double SPEED_KEEPER_END_INCHES = 8;

    /**
     * Without a Pinpoint reading for this long, stop driving. Shorter gaps are bridged (see
     * PinpointGuard.state()); stopping dead on every missed read made the robot stutter along
     * its paths. At full speed 0.25 s is about 24 inches driven on a guess, which is as far as
     * a guess should go.
     */
    public static final double BLIND_SECONDS = PinpointGuard.MAX_GUESS_SECONDS;

    // Camera aim. A reading that wants a turn bigger than this is more likely the wrong tag
    // (or a reflection) than a real error, so it is ignored.
    public static final double MAX_AIM_CORRECTION_DEGREES = 25;
    public static final double AIMED_DEGREES = 1.5;
    public static final double AIMED_TURN_DEGREES_PER_SECOND = 20;
    /** No hive in view after this long: stop looking and shoot on the route heading. */
    public static final double AIM_GIVE_UP_MS = 400;

    private Follower follower;
    private DcMotorEx[] driveMotors = new DcMotorEx[0];
    private String aimNote = "";
    private boolean blind;
    private int blindStops;
    // The slow path being held at its speed right now, if any (see followSlowly).
    private SpeedKeeper speedKeeper;
    // The Pinpoint reads NOT_READY while it calibrates at INIT; those are not missed reads.
    private long missedAtSetup;
    // Set by stopForGood(): the Pinpoint is gone, so nothing in here drives again.
    private boolean stoppedForGood;

    public void init(HardwareMap hardwareMap, Pose startPose) {
        follower = Constants.create(hardwareMap);
        driveMotors = new DcMotorEx[] {
                hardwareMap.get(DcMotorEx.class, Constants.drivetrainConfig.frontLeftName.get()),
                hardwareMap.get(DcMotorEx.class, Constants.drivetrainConfig.frontRightName.get()),
                hardwareMap.get(DcMotorEx.class, Constants.drivetrainConfig.backLeftName.get()),
                hardwareMap.get(DcMotorEx.class, Constants.drivetrainConfig.backRightName.get())};
        follower.setPose(startPose);
        follower.update();
        blind = false;
        blindStops = 0;
        stoppedForGood = false;
        missedAtSetup = follower.localizer instanceof PinpointGuard
                ? ((PinpointGuard) follower.localizer).skippedReads() : 0;
    }

    /**
     * For when the Pinpoint is gone for the rest of the OpMode. Brakes, and from then on
     * update() does nothing and every drive command ends straight away, instead of sitting
     * out its timeout on a position that has stopped changing. The rest of the auto (the
     * volleys) carries on without the drive.
     */
    public void stopForGood() {
        stop();
        stoppedForGood = true;
    }

    /** False after stopForGood(), or if init() never got as far as a working Pinpoint. */
    public boolean canDrive() {
        return follower != null && !stoppedForGood;
    }

    /** Call every loop: reads the Pinpoint and drives the motors. */
    public void update() {
        if (!canDrive()) return;
        try {
            step();
        } catch (TargetPositionNotSetException hubReset) {
            recoverFromHubReset();
        }
    }

    private void step() {
        // While the Pinpoint is not answering, the position is only a guess, and Pedro would
        // keep driving on it. After BLIND_SECONDS brake instead, and keep reading; if it does
        // not come back within a second PinpointGuard throws, and AutoBase stops driving for
        // good (see stopForGood()) but keeps shooting.
        Localizer localizer = follower.localizer;
        if (localizer instanceof PinpointGuard && ((PinpointGuard) localizer).blindSeconds() >= BLIND_SECONDS) {
            if (!blind) blindStops++;
            blind = true;
            localizer.update();
            follower.drivetrain.stop(true);
            return;
        }
        blind = false;
        follower.update();
    }

    private void recoverFromHubReset() {
        // The hub restarted and forgot the motor setup. Send it again.
        HubReset.forget(driveMotors);
        try {
            for (DcMotorEx motor : driveMotors) {
                motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            }
            // Pedro remembers the last power it sent each wheel and skips "the same" value.
            // The refused write is in that memory, so zero everything through Pedro: the
            // next update() then really sends the powers again.
            if (follower != null) follower.drivetrain.stop(true);
        } catch (TargetPositionNotSetException stillDown) {
            // Still coming back. Tried again on the next refusal.
        }
    }

    public Pose pose() {
        return follower.pose();
    }

    public Follower follower() {
        return follower;
    }

    public void stop() {
        if (follower == null) return;
        // STOP skips the end of whatever command was running, so put the speed limit back
        // here too. It is shared by every OpMode until the app restarts.
        if (speedKeeper != null) speedKeeper.end();
        try {
            // follower.stop() only changes Pedro's mode; the motors are zeroed explicitly
            // because nothing else will run after this at the end of an OpMode.
            follower.stop();
            follower.drivetrain.stop();
        } catch (TargetPositionNotSetException hubReset) {
            recoverFromHubReset();
            for (DcMotorEx motor : driveMotors) {
                try {
                    motor.setPower(0);
                } catch (TargetPositionNotSetException stillDown) {
                    // The SDK zeroes everything itself when the OpMode ends.
                }
            }
        }
    }

    // ------------------------------------------------------------------ commands

    /** Follows a path. Ends when it arrives, when timeoutMs is up, or when the robot is stuck. */
    public Command follow(Path path, double timeoutMs) {
        return follow(path, timeoutMs, null);
    }

    private Command follow(Path path, double timeoutMs, SpeedKeeper keeper) {
        long[] startedNanos = new long[1];
        long[] lastMovedNanos = new long[1];
        return new CommandBuilder()
                .setStart(() -> {
                    if (!canDrive()) return;
                    if (keeper != null) keeper.beforeFollow();
                    follower.follow(path);
                    startedNanos[0] = System.nanoTime();
                    lastMovedNanos[0] = startedNanos[0];
                    if (keeper != null) keeper.start();
                })
                .setExecute(() -> {
                    if (keeper != null && canDrive()) keeper.update();
                })
                .setDone(() -> {
                    if (!canDrive()) return true;
                    long now = System.nanoTime();
                    if (isMoving()) lastMovedNanos[0] = now;
                    return follower.atParametricEnd()
                            || now - startedNanos[0] >= timeoutMs * 1e6
                            || now - lastMovedNanos[0] >= STALLED_MS * 1e6;
                })
                .setEnd(reason -> {
                    // Gave up part way: hold where we are, so the motors stop pushing at
                    // whatever is in the way.
                    if (canDrive() && follower.following() && !follower.atParametricEnd()) {
                        follower.hold(follower.pose());
                    }
                    if (keeper != null) keeper.end();
                });
    }

    /**
     * Like follow(), with a top speed. Used while intaking so pollen are not bulldozed.
     *
     * Pedro turns the speed into a fixed motor power and never checks what speed that gives.
     * On a real robot (friction, a tired battery, pollen dragging) that was well under the
     * speed asked for, and on a bad run the robot crawled and gave up before it reached the
     * garden. So while this path runs, the speed handed to Pedro is raised whenever the robot
     * is slower than asked, and comes back down once it catches up.
     */
    public Command followSlowly(Path path, double inchesPerSecond, double timeoutMs) {
        double speed = Math.max(inchesPerSecond, SLOWEST_RELIABLE_INCHES_PER_SECOND);
        return follow(path.with(Constants.foresightConfig.maxVelocityConstraint.at(speed)), timeoutMs,
                new SpeedKeeper(speed));
    }

    /** Holds a slow path at its speed. See followSlowly(). */
    private final class SpeedKeeper {
        private final double wanted;
        private double limit;
        private double limitBefore;
        private Path path;
        private long startNanos;
        private long lastNanos;

        SpeedKeeper(double wanted) {
            this.wanted = wanted;
        }

        /** Pedro's own limit, to put back afterwards. The path sets its own when it starts. */
        void beforeFollow() {
            limitBefore = Constants.foresightConfig.maxVelocityConstraint.get();
            speedKeeper = this;
        }

        void start() {
            path = follower.currentPath();
            limit = wanted;
            startNanos = System.nanoTime();
            lastNanos = startNanos;
        }

        void update() {
            long now = System.nanoTime();
            double seconds = (now - lastNanos) / 1e9;
            lastNanos = now;
            // Braked for the Pinpoint: the speed reading is stale and the robot is held still
            // on purpose, so adding power for it would only make it lurch when it lets go.
            if (blind) return;
            if (!follower.following() || follower.currentPath() != path || follower.atParametricEnd()) return;
            if ((now - startNanos) / 1e9 < SPEED_KEEPER_START_SECONDS) return;
            if (follower.remainingDistance() < SPEED_KEEPER_END_INCHES) return;
            if (follower.algorithm() instanceof Foresight && ((Foresight) follower.algorithm()).isBraking()) return;
            double speed = Math.abs(follower.tangentialVelocity());
            limit += SPEED_KEEPER_GAIN * (wanted - speed) * seconds;
            limit = Math.max(wanted, Math.min(wanted * SPEED_KEEPER_MAX_BOOST, limit));
            Constants.foresightConfig.maxVelocityConstraint.set(limit);
        }

        /**
         * The raised limit must never outlive this path. Only puts it back if this path really
         * started: a sequence that is cut short also ends the steps it never reached, and those
         * have no limit to put back.
         */
        void end() {
            if (speedKeeper != this) return;
            speedKeeper = null;
            Constants.foresightConfig.maxVelocityConstraint.set(limitBefore);
        }
    }

    public Command waitUntilSettled(Pose target, double timeoutMs) {
        // Once the drive is stopped for good there is nothing left to settle.
        return waitUntil(() -> !canDrive() || isSettledAt(target)).raceWith(waitMs(timeoutMs));
    }

    public Command stopCommand() {
        return instant(this::stop);
    }

    /** Actively hold the current spot (so a bump while shooting is pushed back against). */
    public Command holdCommand() {
        return instant(() -> {
            if (canDrive()) follower.hold(follower.pose());
        });
    }

    /**
     * Turns on the spot to face the hive, using the camera's aim heading, and stays held
     * there. If the camera has nothing (no Limelight, hive not in view, or a reading we do
     * not believe) the robot keeps the heading the route gave it and this ends quickly.
     */
    public Command aimAtHive(HiveAim aim, double timeoutMs) {
        if (aim == null) return instant(() -> aimNote = "no camera");
        long[] startedNanos = new long[1];
        Pose[] spot = new Pose[1];
        double[] target = {Double.NaN};
        return new CommandBuilder()
                .setStart(() -> {
                    startedNanos[0] = System.nanoTime();
                    target[0] = Double.NaN;
                    if (!canDrive()) {
                        aimNote = "drive stopped, shot without turning";
                        return;
                    }
                    spot[0] = follower.pose();
                    aimNote = "looking for the hive";
                })
                .setExecute(() -> {
                    if (!canDrive() || !aim.hasAim()) return;
                    double wanted = aim.aimHeading();
                    double correction = Angle.normalizeSigned(wanted - spot[0].heading());
                    if (Math.abs(correction) > Math.toRadians(MAX_AIM_CORRECTION_DEGREES)) {
                        aimNote = String.format("camera wanted %.0f deg, too much - ignored", Math.toDegrees(correction));
                        return;
                    }
                    // Only re-aim when the camera's answer has really moved; re-issuing the
                    // hold every loop would keep restarting Pedro's turn.
                    if (Double.isNaN(target[0]) || Math.abs(Angle.normalizeSigned(wanted - target[0])) > Math.toRadians(0.5)) {
                        target[0] = wanted;
                        follower.hold(spot[0].withHeading(wanted));
                        aimNote = String.format("camera aim, turned %.1f deg", Math.toDegrees(correction));
                    }
                })
                .setDone(() -> {
                    if (!canDrive()) return true;
                    double elapsedMs = (System.nanoTime() - startedNanos[0]) / 1e6;
                    if (elapsedMs >= timeoutMs) return true;
                    if (Double.isNaN(target[0])) {
                        if (elapsedMs < AIM_GIVE_UP_MS) return false;
                        if (aimNote.startsWith("looking")) aimNote = "hive not in view, shot on route heading";
                        return true;
                    }
                    double off = Math.abs(Angle.normalizeSigned(target[0] - follower.pose().heading()));
                    return off <= Math.toRadians(AIMED_DEGREES)
                            && Math.abs(follower.velocity().omega) <= Math.toRadians(AIMED_TURN_DEGREES_PER_SECOND);
                });
    }

    // ------------------------------------------------------------------ questions
    // After stopForGood() these still answer from the last pose the Pinpoint gave: the robot
    // braked right there and has not been driven since. With no Pinpoint at all from the
    // start, nothing is known, so the answer is always no.

    public boolean isMoving() {
        if (follower == null) return false;
        Velocity velocity = follower.velocity();
        return Math.hypot(velocity.vx, velocity.vy) > STALLED_SPEED_INCHES_PER_SECOND
                || Math.abs(velocity.omega) > Math.toRadians(STALLED_TURN_DEGREES_PER_SECOND);
    }

    public boolean isNear(Pose target, double inches) {
        return follower != null && follower.pose().distance(target) <= inches;
    }

    public boolean isFacing(Pose target, double degrees) {
        return follower != null
                && Math.abs(Angle.normalizeSigned(target.heading() - follower.pose().heading()))
                <= Math.toRadians(degrees);
    }

    public boolean isSettledAt(Pose target) {
        if (follower == null) return false;
        Pose pose = follower.pose();
        Velocity velocity = follower.velocity();
        return pose.distance(target) <= SETTLED_DISTANCE_INCHES
                && Math.abs(Angle.normalizeSigned(target.heading() - pose.heading())) <= Math.toRadians(SETTLED_HEADING_DEGREES)
                && Math.hypot(velocity.vx, velocity.vy) <= SETTLED_SPEED_INCHES_PER_SECOND
                && Math.abs(velocity.omega) <= Math.toRadians(SETTLED_TURN_DEGREES_PER_SECOND);
    }

    public void addTelemetry(Telemetry telemetry) {
        // Not set up yet (the Pinpoint was not ready at INIT): AutoBase says why.
        if (follower == null) return;
        Pose pose = follower.pose();
        telemetry.addData("x / y (in)", "%.1f / %.1f", pose.x(), pose.y());
        telemetry.addData("heading (deg)", "%.1f", Math.toDegrees(pose.heading()));
        if (follower.currentPath() != null) {
            telemetry.addData("Distance left on path (in)", "%.1f", follower.distanceToEndpoint());
        }
        if (!aimNote.isEmpty()) telemetry.addData("Last aim", aimNote);
        if (follower.localizer instanceof PinpointGuard) {
            long missed = ((PinpointGuard) follower.localizer).skippedReads() - missedAtSetup;
            if (missed > 0) {
                telemetry.addData("Pinpoint", "%d reads missed, stopped %d time%s for it. Check its cable.",
                        missed, blindStops, blindStops == 1 ? "" : "s");
            }
        }
    }
}
