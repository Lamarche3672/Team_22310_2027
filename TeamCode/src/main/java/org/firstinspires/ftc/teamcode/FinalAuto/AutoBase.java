package org.firstinspires.ftc.teamcode.FinalAuto;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.behaviors.EndCondition;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.FinalAuto.FinalMechanismsAuto.FlywheelAuto;
import org.firstinspires.ftc.teamcode.FinalAuto.FinalMechanismsAuto.IndexIntakeAuto;
import org.firstinspires.ftc.teamcode.FinalAuto.FinalMechanismsAuto.MecanumDriveAuto;
import org.firstinspires.ftc.teamcode.FinalAuto.FinalMechanismsAuto.Volley;
import org.firstinspires.ftc.teamcode.Shared.AutoHandoff;
import org.firstinspires.ftc.teamcode.Shared.Battery;
import org.firstinspires.ftc.teamcode.Shared.HiveAim;
import org.firstinspires.ftc.teamcode.Shared.HubReset;
import org.firstinspires.ftc.teamcode.FinalAuto.pedro.PedroTuning.PinpointGuard;


/**
 * Everything the four scoring autos have in common. A real auto (RedAllianceStrong, ...)
 * only has to say where it starts, where it parks, and what it does in between.
 *
 * What this class guarantees, whatever the routine does:
 *   - the robot is parked before the buzzer: at PARK_DEADLINE_MS the scoring routine is cut
 *     off wherever it is and the robot drives to the parking spot
 *   - intake and flywheels are off at the end, on STOP, and if anything crashes
 *   - a missing intake, flywheel or camera does not stop the auto. It still drives and parks.
 *   - losing the Pinpoint stops the driving, not the auto: it still shoots what it can from
 *     where it is (the preloads at least).
 *
 * Blue autos are the red ones turned half a turn about the middle of the field, so each
 * route is written once, in red coordinates.
 */
public abstract class AutoBase extends LinearOpMode {

    /** How long to wait for the robot to come to rest on a spot before moving on anyway. */
    protected static final double SETTLE_TIMEOUT_MS = 1500;
    protected static final double PARK_TIMEOUT_MS = 4000;
    /** Autonomous is 30 s. Nothing new is driven after this point. */
    private static final double STOP_DRIVING_AT_MS = 29000;
    /** Only shoot if the robot faces within this many degrees of where the route says. */
    protected static final double SHOOT_AIM_DEGREES = 10;
    // At 25 s whatever is still being scored is cut off and the robot parks. The park drive
    // then has until STOP_DRIVING_AT_MS, which is 4 s: the longest park we have takes about 3.
    protected static final double PARK_DEADLINE_MS = 25000;
    private static final double PARK_ALREADY_THERE_INCHES = 1;
    /** A park drive that gives up further than this from the spot is tried again. */
    private static final double PARK_CLOSE_ENOUGH_INCHES = 3;
    /** No new try at parking after this; a try that is still going stops at STOP_DRIVING_AT_MS. */
    private static final double LAST_PARK_TRY_MS = 28500;
    // A robot that is properly stuck would otherwise shove at full stall current try after try
    // until the end, which is how a hub browns out. Three goes, with a breath in between for
    // whatever was in the way to move, covers a robot crossing the line.
    private static final int PARK_TRIES = 3;
    private static final double PARK_RETRY_PAUSE_MS = 300;
    private static final double FIELD_MIDDLE_INCHES = 72;

    protected final MecanumDriveAuto drive = new MecanumDriveAuto();
    protected final IndexIntakeAuto intake = new IndexIntakeAuto();
    protected final FlywheelAuto flywheel = new FlywheelAuto();
    protected Battery battery;
    /** The camera aim. Null when there is no Limelight; then autos shoot on the route heading alone. */
    protected HiveAim aim;
    protected final ElapsedTime autoTimer = new ElapsedTime();
    protected String currentStep = "Waiting for start";
    // Why the auto is running without the drive, for the top of the screen. Null while it drives.
    private String noDriveNote;

    protected abstract String autoName();

    protected abstract Pose startPose();

    protected abstract Pose parkPose();

    /** The scoring part of the routine. Parking is added after it automatically. */
    protected abstract Command scoringRoutine();

    protected boolean isBlueAlliance() {
        return false;
    }

    /** Use this to make every pose, so the same route works for both alliances. */
    protected final PoseFactory alliancePoseFactory() {
        PoseFactory red = PoseFactory.degrees();
        return isBlueAlliance() ? red.rotateAround(FIELD_MIDDLE_INCHES, FIELD_MIDDLE_INCHES, 180) : red;
    }

    public Command autoRoutine() {
        return sequential(
                // raceWith: whichever finishes first ends the other. So at the deadline the
                // scoring routine is interrupted and we fall through to parking.
                scoringRoutine().raceWith(waitMs(PARK_DEADLINE_MS)),
                instant(this::stopMechanisms),

                step("Park", sequential(
                        parkUntilThere(),
                        drive.waitUntilSettled(parkPose(), SETTLE_TIMEOUT_MS),
                        drive.stopCommand())),
                instant(() -> currentStep = "Done"));
    }

    /**
     * Parks, and tries again if it did not get there. A park drive gives up when the robot is
     * stuck for 0.6 s (a bump, another robot), and that used to end parking for good even with
     * seconds left. Now while the robot is more than PARK_CLOSE_ENOUGH_INCHES off the spot,
     * a new park drive starts from wherever it is, up to PARK_TRIES goes and LAST_PARK_TRY_MS.
     * Each try has its own timeout and the whole thing is cut off at STOP_DRIVING_AT_MS, so it
     * cannot hang.
     */
    private Command parkUntilThere() {
        Command attempt = park();
        boolean[] finished = new boolean[1];
        boolean[] trying = new boolean[1];
        int[] tries = new int[1];
        long[] nextTryNanos = new long[1];
        return new CommandBuilder()
                .setStart(() -> {
                    finished[0] = false;
                    tries[0] = 1;
                    trying[0] = true;
                    attempt.start();
                })
                .setExecute(() -> {
                    if (finished[0]) return;
                    boolean cutOff = !drive.canDrive() || autoTimer.milliseconds() >= STOP_DRIVING_AT_MS;
                    if (trying[0]) {
                        boolean tryOver = attempt.done();
                        if (!tryOver && !cutOff) {
                            attempt.execute();
                            return;
                        }
                        attempt.end(tryOver ? EndCondition.NATURALLY : EndCondition.INTERRUPTED);
                        trying[0] = false;
                        nextTryNanos[0] = System.nanoTime() + (long) (PARK_RETRY_PAUSE_MS * 1e6);
                    }
                    if (cutOff || !worthParkingAgain(tries[0])) {
                        finished[0] = true;
                    } else if (System.nanoTime() >= nextTryNanos[0]) {
                        // park() is lazy, so starting it again plans a new path from here.
                        tries[0]++;
                        trying[0] = true;
                        attempt.start();
                    }
                })
                .setDone(() -> finished[0])
                .setEnd(reason -> {
                    if (trying[0]) attempt.end(reason);
                    trying[0] = false;
                    finished[0] = true;
                });
    }

    private boolean worthParkingAgain(int triesSoFar) {
        return triesSoFar < PARK_TRIES
                && drive.canDrive()
                && autoTimer.milliseconds() < LAST_PARK_TRY_MS
                && drive.pose().distance(parkPose()) > PARK_CLOSE_ENOUGH_INCHES;
    }

    private Command park() {
        // lazy: the path is built when parking starts, from wherever the robot is by then.
        return lazy(() -> {
            // Pinpoint lost: there is no telling where the robot is, so it stays put.
            if (!drive.canDrive()) return null;
            Pose here = drive.pose();
            Pose spot = parkPose();
            if (here.distance(spot) <= PARK_ALREADY_THERE_INCHES) return null;
            // The park drive may use whatever is left of the auto (up to a second before the
            // buzzer), not just PARK_TIMEOUT_MS. From the start side the park spot is a long
            // way off, and a routine that finished early should not give up on parking early.
            // parkUntilThere() stops it at STOP_DRIVING_AT_MS whatever this says.
            double untilTheEnd = STOP_DRIVING_AT_MS - autoTimer.milliseconds();
            return drive.follow(Paths.line(here, spot).linear(here, spot), Math.max(PARK_TIMEOUT_MS, untilTheEnd));
        });
    }

    /** Names a part of the routine; the name shows on the Driver Station while it runs. */
    protected final Command step(String name, Command command) {
        return sequential(instant(() -> currentStep = name), command);
    }

    /**
     * One volley: aim with the camera if it can see the hive, spin up, feed, stop.
     * Pass FlywheelAuto.HIGH_VELOCITY to shoot at the team's set speed (the one on the teleop
     * screen), or any other number for a spot that needs its own.
     */
    protected final Command volley(double velocity) {
        return Volley.shoot(flywheel, intake, drive, aim, velocity);
    }

    protected final void stopMechanisms() {
        intake.stop();
        flywheel.stop();
    }

    /**
     * Sets up everything except the drive. Returns the lines to show for anything that is
     * missing, or an empty string when it is all there.
     */
    public final String initMechanisms(HardwareMap map) {
        String missing = "";
        battery = new Battery(map);
        try {
            intake.init(map, battery);
        } catch (RuntimeException e) {
            missing += "INTAKE OFF: " + e.getMessage() + "\n";
        }
        try {
            flywheel.init(map, battery);
        } catch (RuntimeException e) {
            missing += "FLYWHEEL OFF: " + e.getMessage() + "\n";
        }
        // Intake and flywheels both gone is nearly always the Expansion Hub, not the names.
        if (!missing.isEmpty()) {
            String hub = HubReset.missingHubNote(map);
            if (hub != null) missing = hub + "\n";
        }
        try {
            HiveAim camera = new HiveAim();
            camera.init(map);
            aim = camera;
        } catch (RuntimeException e) {
            aim = null;
            missing += "CAMERA AIM OFF: " + e.getMessage() + "\n";
        }
        return missing;
    }

    /** Sets the drive up at the start pose. Returns null if it is ready, or what is wrong. */
    private String setUpDrive(Pose start) {
        // START must not sit behind a try that waits for the Pinpoint (see PinpointGuard).
        PinpointGuard.stopWaitingWhen(this::isStarted);
        try {
            drive.init(hardwareMap, start);
            return null;
        } catch (RuntimeException notReady) {
            return messageOf(notReady);
        } finally {
            PinpointGuard.stopWaitingWhen(null);
        }
    }

    // Some exceptions have no message, and a null here would read as "no problem".
    private static String messageOf(RuntimeException error) {
        return error.getMessage() != null ? error.getMessage() : error.toString();
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        HubReset.clear();
        // Remembered by MAIN TELEOP, which starts a few seconds after this ends.
        HiveAim.blueAlliance = isBlueAlliance();
        HiveAim.matchStart();
        try {
            telemetry.addLine("Starting... keep the robot STILL");
            telemetry.update();

            String missing = initMechanisms(hardwareMap);

            Pose start = startPose();
            // A Pinpoint that is not READY in time is shown and tried again below, the same
            // as one that drops out later. Before, it crashed the OpMode right here.
            String problem = setUpDrive(start);
            String recovered = null;
            while (opModeInInit()) {
                // The robot can sit in INIT for minutes. If the Pinpoint glitches in that
                // time, set it up again instead of letting the whole auto die before START.
                if (problem == null) {
                    try {
                        drive.update();
                    } catch (IllegalStateException glitch) {
                        problem = setUpDrive(start);
                        // Keep what happened on the screen: it is ready again, but somebody
                        // should still look at that cable before the match.
                        if (problem == null) recovered = messageOf(glitch);
                    }
                }
                // Not set up: there is no pose to read, and the camera must not trust one.
                boolean driveOk = problem == null;
                if (aim != null) aim.update(driveOk ? drive.pose().heading() : 0, driveOk);

                // Each try sets the gyro up again, which needs the robot still.
                telemetry.addLine(driveOk ? "READY - " + autoName()
                        : "NOT READY (trying again, keep the robot STILL): " + problem);
                if (recovered != null) telemetry.addLine("Set up again after a fault: " + recovered);
                if (!missing.isEmpty()) telemetry.addLine(missing);
                telemetry.addLine("Load 4 pollen. Robot on the start position.");
                telemetry.addData("Should read about", "x %.0f, y %.0f, heading %.0f",
                        start.x(), start.y(), Math.toDegrees(start.heading()));
                drive.addTelemetry(telemetry);
                if (aim != null) telemetry.addData("Camera", aim.view());
                telemetry.addData("Shooter", flywheel.describeSettings());
                telemetry.update();

                if (problem != null) {
                    // Still not set up. Try again now that the problem is on the screen
                    // (a try can take up to 5 s).
                    String fault = problem;
                    problem = setUpDrive(start);
                    if (problem == null) recovered = fault;
                }
                sleep(50);
            }
            if (!opModeIsActive()) return;

            // The match starts NOW (INIT may have been minutes ago), so the hive is in its
            // starting position from this moment.
            HiveAim.matchStart();
            autoTimer.reset();
            if (problem != null) {
                // Started with no working Pinpoint. Run the auto without the drive, the same
                // as losing the Pinpoint at 0 s: the drive commands end at once and the
                // preloads still fire.
                drive.stopForGood();
                noDriveNote = "NO PINPOINT at START: not driving, still shooting\n" + problem;
            }
            schedule(autoRoutine());

            while (opModeIsActive()) {
                // Order matters: read the sensors, let the mechanisms react, then let the
                // routine decide what happens next.
                if (drive.canDrive()) {
                    try {
                        drive.update();
                    } catch (IllegalStateException pinpointGone) {
                        // A whole second without the Pinpoint (see PinpointGuard). There is
                        // no telling where the robot is now, so stop driving for the rest of
                        // the auto instead of driving blind. Everything else keeps going:
                        // shooting from where it is does not need odometry.
                        drive.stopForGood();
                        noDriveNote = String.format("PINPOINT LOST at %.1f s: stopped driving, still shooting",
                                autoTimer.seconds()) + "\n" + messageOf(pinpointGone);
                    }
                }
                boolean driving = drive.canDrive();
                if (aim != null) aim.update(driving ? drive.pose().heading() : 0, driving);
                flywheel.update();
                intake.update();
                Scheduler.execute();

                if (noDriveNote != null) telemetry.addLine(noDriveNote);
                String hubWarning = HubReset.warning();
                if (hubWarning != null) telemetry.addLine(hubWarning);
                if (!missing.isEmpty()) telemetry.addLine(missing);
                telemetry.addData("Step", currentStep);
                telemetry.addData("Time (s)", "%.1f", autoTimer.seconds());
                drive.addTelemetry(telemetry);
                if (aim != null) telemetry.addData("Camera", aim.view());
                flywheel.addTelemetry(telemetry);
                intake.addTelemetry(telemetry);
                telemetry.update();
            }
        } catch (RuntimeException error) {
            // Pressing STOP while the Pinpoint is still starting throws from inside the
            // driver. That is not an error worth a red popup, so only real ones are passed on.
            if (!isStopRequested()) throw error;
        } finally {
            try {
                Scheduler.reset();
                stopMechanisms();
                if (aim != null) aim.stop();
                // Tell teleop which way the robot ended up facing (see AutoHandoff).
                AutoHandoff.save(drive.pose().heading(), isBlueAlliance());
            } catch (RuntimeException noPose) {
                // The drive never got as far as having a pose. Teleop just starts as usual.
            } finally {
                drive.stop();
            }
        }
    }
}
