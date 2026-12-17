/*
GAMEPAD 1 (mechanisms)
RIGHT TRIGGER: Intake + index together: pollen are carried up and wait at the gate
LEFT TRIGGER: Spit everything out (intake, index and shooter run backwards, gate open)
RIGHT BUMPER (hold): Spin up the shooter
LEFT BUMPER (hold): Shoot: gate opens, intake + index push pollen into the shooter
LEFT STICK BUTTON: after START, click with centered sticks to begin the neutral check
Y: Turret AUTO / MANUAL (starts in MANUAL)
RIGHT STICK left/right: AUTO = nudge the aim left / right (kept for the match). MANUAL = turn the turret
RIGHT STICK BUTTON: AUTO = nudge back to 0. MANUAL = turret straight ahead
BACK: Shooter tuning menu (same as MAIN TELEOP)

GAMEPAD 2 (driving)
LEFT STICK: Drive
RIGHT STICK: Turn
LEFT TRIGGER (hold): Turn the robot to face the hive (for when the turret can't reach it)
RIGHT TRIGGER (hold): Slow mode
START (tap): Make current direction forward

BEFORE START (either gamepad): X = blue alliance, B = red alliance
*/

package org.firstinspires.ftc.teamcode.FinalTeleOp;

import com.pedropathing.revhub.localizers.PinpointConfig;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.FinalAuto.pedro.PedroTuning.Constants;
import org.firstinspires.ftc.teamcode.FinalTeleOp.FinalMechanisms.MecanumDriveFinal;
import org.firstinspires.ftc.teamcode.FinalTeleOp.FinalMechanisms.Shooter;
import org.firstinspires.ftc.teamcode.Shared.Battery;
import org.firstinspires.ftc.teamcode.Shared.HiveAim;
import org.firstinspires.ftc.teamcode.Shared.HubReset;
import org.firstinspires.ftc.teamcode.Shared.IntakeAndIndex;
import org.firstinspires.ftc.teamcode.Shared.ShotTable;

import java.util.OptionalDouble;

/**
 * The match teleop for the turret robot. Driving and the shooter work like MAIN TELEOP. The
 * differences: the shooter sits on a turret that points itself at our hive, so nobody has to
 * turn the robot to shoot; and the intake and index always run together, with a gate in front
 * of the flywheels that holds the pollen until LEFT BUMPER (see Shared/IntakeAndIndex).
 *
 * One Axon MINI MK2 uses turretAngle0 for feedback in both Servo and CR mode.
 * The config must match its installed firmware. The hood sets the launch angle, and this teleop adjusts flywheel speed for
 * the distance to the hive (Shared/ShotTable). The drive team teaches it with a few real shots
 * on the shooter menu's "Shot here" line. Until they have, it uses the set speed.
 *
 * Where to point it, best first:
 *   1. The Limelight (fixed to the chassis, looking out the front). Whenever it sees our hive,
 *      that picture says which way the hive is and how far, and the hive gets pinned to a spot
 *      on the Pinpoint's x/y map.
 *   2. Odometry. When the camera can't see the hive (the robot faces somewhere else, which with
 *      a turret is most of the time), the turret keeps aiming at that spot from wherever the
 *      Pinpoint says the robot is now, driving and turning included. The next picture corrects
 *      the spot, so a little odometry drift never builds up while the hive is in view.
 *   Without x/y (an odometry pod unplugged) it falls back to the camera plus the gyro, the same
 *   trick the auto aim uses: right while turning, but it can't follow the robot driving sideways.
 *
 * TurretAxis handles hardware, TurretMotion handles feedback, and HiveSpot tracks the hive.
 *
 * Everything is optional, like in MAIN TELEOP: a missing turret, camera, intake or shooter
 * switches that one thing off with a message and the rest still works. With no turret at all
 * this behaves like MAIN TELEOP.
 */
@TeleOp(name = "MAIN TURRET TELEOP", group = "TeamCode")
public class MainTurretTeleOp extends OpMode {

    // ======================= TURRET SETUP: check these on the robot =======================

    static final String SERVO_1_NAME = "turretServo1";
    static final String CR_ANGLE_0_NAME = "turretAngle0";
    static final String CR_ANGLE_1_NAME = "turretAngle1";
    static final String SERVO_2_NAME = "turretServo2";

    /**
     * How far behind its command the turret runs (servo delay). It is aimed this far into the
     * future so it stays on the hive while the robot turns, and it is how the code judges when
     * the turret has got there.
     */
    static final double TURRET_LAG_SECONDS = 0.05;

    /**
     * The turret centre's forward and left offsets from the Pinpoint's tracking point, in
     * inches. A few inches matter when the hive is close, so measure them once the turret is on.
     */
    static final double TURRET_FORWARD_INCHES = 0;
    static final double TURRET_LEFT_INCHES = 0;

    // ======================= AIMING =======================

    /** Shots always land a bit to one side? Positive aims further RIGHT, degrees. */
    static final double TURRET_AIM_OFFSET_DEGREES = 0;
    /** How far the right stick can nudge the aim in either direction in AUTO. */
    static final double MAX_NUDGE_DEGREES = 10;
    /**
     * LOCKED when the turret is this close to the hive. The cell opening is 20 inches wide,
     * about 5 degrees either side at 8 feet, so 2 leaves room.
     */
    static final double LOCKED_DEGREES = TurretMotion.TOLERANCE;

    private static final double TRIGGER_HELD = 0.3;
    private static final double TRIGGER_PRESSED = 0.1;

    private Battery battery;
    private final MecanumDriveFinal drive = new MecanumDriveFinal();
    private IntakeAndIndex intakeIndex;
    private final Shooter shooter = new Shooter();
    private final HiveAim aim = new HiveAim();
    private TurretAxis turret;
    private AnalogInput turretAngle0;
    private AnalogInput turretAngle1;
    // Camera forward offset, camera left offset, and guessed range before a measurement, in inches.
    private final HiveSpot hive = new HiveSpot(0, 0, 80);

    private boolean intakeOk;
    private boolean shooterOk;
    private boolean aimOk;
    /** What is switched off and why, shown on the Driver Station for the whole match. */
    private String problems = "";

    // Odometry. The drive reads the Pinpoint every loop; this only borrows its x and y.
    private GoBildaPinpointDriver pinpoint;
    private boolean podsSetUp;
    private boolean odometryOk;
    private double robotX;
    private double robotY;
    private int lastPictureCount;
    /** The last loop with a good x/y, and with a good heading. */
    private long odometryNanos;
    private long headingNanos;
    /**
     * A missed read or two is normal (the drive rides them out too). For this long the last good
     * x, y and heading are used, so the turret does not twitch to a different answer for a loop.
     */
    private static final long READ_HOLD_NANOS = 250_000_000L;
    private int restartsHandled;

    // Turret state from one loop to the next.
    private boolean turretAuto, stickArmed;
    private boolean centering;
    private boolean yWasDown;
    private boolean stickButtonWasDown;
    private double nudgeDegrees;
    private int wasOutOfReach;
    private long outOfReachBuzzNanos;
    private long lastLoopNanos;

    // START (the SDK calls it "options") sets field-forward when it is tapped ON ITS OWN.
    // START + A and START + B are how gamepads are paired, and those must not count.
    private boolean startHeld;
    private boolean startAlone;

    // Same idea for picking red with B before the match (START + B pairs gamepad 2).
    private final boolean[] redHeld = new boolean[2];
    private final boolean[] redPressClean = new boolean[2];

    private boolean wasFieldRelative;
    private boolean lostFieldRelative;
    private boolean wasAimed;
    private final ElapsedTime loopTimer = new ElapsedTime();

    @Override
    public void init() {
        HubReset.clear();

        // AUTO bulk caching: each hub answers all of a loop's reads with one request.
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        battery = new Battery(hardwareMap);

        //----------PLAYER ONE-------------

        try {
            intakeIndex = new IntakeAndIndex(hardwareMap, battery);
            intakeOk = true;
            if (intakeIndex.gateState() == null) {
                problems += "GATE OFF: no \"" + IntakeAndIndex.GATE_NAME + "\" in the config. RIGHT TRIGGER only runs"
                        + " the intake roller, or the belt would push pollen into the flywheels\n";
            }
        } catch (RuntimeException e) {
            problems += "INTAKE OFF: " + e.getMessage() + "\n";
        }
        try {
            shooter.init(hardwareMap, battery);
            shooter.useShotTable(ShotTable.load());
            shooterOk = true;
        } catch (RuntimeException e) {
            problems += "FLYWHEEL OFF: " + e.getMessage() + "\n";
        }
        // Both of those failing at once is nearly always the Expansion Hub, not the names.
        if (!intakeOk && !shooterOk) {
            String hub = HubReset.missingHubNote(hardwareMap);
            if (hub != null) problems = hub + "\n";
        }

        try {
            turretAngle0 = hardwareMap.tryGet(AnalogInput.class, CR_ANGLE_0_NAME);
            turretAngle1 = hardwareMap.tryGet(AnalogInput.class, CR_ANGLE_1_NAME);
            if (hardwareMap.tryGet(Servo.class, SERVO_2_NAME) != null
                    || hardwareMap.tryGet(CRServo.class, SERVO_2_NAME) != null) {
                throw new IllegalArgumentException("second Axon needs paired calibration");
            }
            if (hardwareMap.tryGet(Servo.class, SERVO_1_NAME) != null) {
                throw new IllegalArgumentException("MINI MK2 now needs Continuous Rotation Servo config");
            }
            turret = TurretAxis.onHub(hardwareMap.tryGet(CRServo.class, SERVO_1_NAME),
                    turretAngle0, hardwareMap.get(LynxModule.class,"Expansion Hub 2"));
        } catch (RuntimeException e) {
            problems += "TURRET OFF: " + e.getMessage() + "\n";
        }

        //----------PLAYER TWO-------------

        // Before the drive's init, because that zeroes the Pinpoint.
        setUpOdometryPods();
        // The drive is the one thing we cannot do without, so it is allowed to stop INIT.
        drive.init(hardwareMap, battery);
        try {
            aim.init(hardwareMap);
            aimOk = true;
        } catch (RuntimeException e) {
            problems += "CAMERA OFF (turret: Y for MANUAL and aim it with the right stick): " + e.getMessage() + "\n";
        }
        if (turret != null && !podsSetUp) {
            problems += "TURRET: no x/y from the Pinpoint, so it can only hold the hive's direction for a moment"
                    + " after the camera loses it\n";
        }
    }

    /**
     * The drive only uses the Pinpoint's gyro, which needs no setup. The turret also needs x and
     * y, and for those the Pinpoint must know where its pods are, which kind they are and which
     * way they count. These are the tuned numbers the autos use (Constants.java), handed over
     * the same way Pedro does it, so teleop and auto measure the field the same.
     */
    private void setUpOdometryPods() {
        podsSetUp = false;
        PinpointConfig pods = Constants.localizerConfig;
        pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class, pods.name.get());
        if (pinpoint == null || !Constants.LOCALIZER_TUNED) return;
        try {
            pinpoint.setOffsets(pods.xPodOffset.get(), pods.yPodOffset.get(), pods.offsetUnits.get());
            OptionalDouble ticks = pods.ticksPerUnit.get();
            if (ticks.isPresent()) {
                pinpoint.setEncoderResolution(ticks.getAsDouble(), pods.encoderResolutionUnit.get());
            } else {
                pinpoint.setEncoderResolution(pods.podType.get());
            }
            pinpoint.setEncoderDirections(pods.xPodDirection.get(), pods.yPodDirection.get());
            podsSetUp = true;
        } catch (RuntimeException notAnswering) {
            // The Pinpoint is there but did not take the settings. The turret falls back to the
            // camera and gyro; the drive does not care.
        }
    }

    @Override
    public void init_loop() {
        drive.updateHeading();
        chooseAlliance(gamepad1, 0);
        chooseAlliance(gamepad2, 1);
        telemetry.addLine("ALLIANCE: " + HiveAim.allianceName() + "   (X = blue, B = red)");
        telemetry.addLine("Keep robot STILL during calibration; wait for Pinpoint READY.");
        if (shooterOk) telemetry.addLine(shooter.describeSpeeds());
        if (turret != null) {
            telemetry.addData("Turret", turret.motion.fullRotation()
                    ? "CR / START leaves turret off" : "Servo / MANUAL / start straight ahead");
        }
        if (turretAngle0 != null) telemetry.addData("Turret analog 0 (V)", "%.3f", TurretAxis.voltage(turretAngle0));
        if (turretAngle1 != null) telemetry.addData("Turret analog 1 (V)", "%.3f", TurretAxis.voltage(turretAngle1));
        addDriveTelemetry();
        telemetry.update();
    }

    /** X = blue, B = red. After an auto the alliance is already set, so this is only a backup. */
    private void chooseAlliance(Gamepad gamepad, int index) {
        if (gamepad.x && !gamepad.start) HiveAim.blueAlliance = true;

        // B counts on release, and only if START was never down during the press.
        boolean red = gamepad.b;
        if (red && !redHeld[index]) redPressClean[index] = !gamepad.start;
        if (red && gamepad.start) redPressClean[index] = false;
        if (!red && redHeld[index] && redPressClean[index]) HiveAim.blueAlliance = false;
        redHeld[index] = red;
    }

    @Override
    public void start() {
        turretAuto = centering = stickArmed = false;
        yWasDown = gamepad1.y;
        stickButtonWasDown = gamepad1.right_stick_button;
        nudgeDegrees = 0;
        if (turret != null) turret.standby();
        // Tell the driver straight away if field-centric is not available.
        if (!drive.isFieldRelative()) {
            gamepad2.rumble(800);
            lostFieldRelative = true;
        }
        lastPictureCount = aim.pictureCount();
        lastLoopNanos = 0;
    }

    @Override
    public void loop() {
        long now = System.nanoTime();
        double dt = lastLoopNanos == 0 ? 0 : Math.min(0.1, (now - lastLoopNanos) / 1e9);
        lastLoopNanos = now;

        // Sensors first, so everything below works from the same fresh readings.
        drive.updateHeading();
        readOdometry(now);
        if (aimOk) aim.update(drive.rawHeading(), drive.isHeadingReady());
        takeNewPicture();

        //----------PLAYER ONE-------------

        // The shooter runs before the index so the index knows, this loop, whether the
        // flywheels are still turning backwards after an outtake.
        double feedScale = 1.0;
        if (shooterOk) {
            updateShotDistance();
            shooter.loop(telemetry, gamepad1);
            feedScale = shooter.feedScale();
        }
        if (intakeOk) runIntake(feedScale);
        if (turret != null) runTurret(dt, now);

        //----------PLAYER TWO-------------

        double forward = -gamepad2.left_stick_y;   // pushing a stick up reads negative
        double strafe = gamepad2.left_stick_x;
        double rotate = gamepad2.right_stick_x;

        boolean start = gamepad2.options;
        if (start && !startHeld) startAlone = true;
        if (start && (gamepad2.a || gamepad2.b)) startAlone = false;
        if (!start && startHeld && startAlone) drive.resetFieldHeading();
        startHeld = start;

        drive.setSlow(gamepad2.right_trigger > TRIGGER_HELD);

        // LEFT TRIGGER turns the robot to the hive, for when it is out of the turret's reach.
        // In AUTO the robot's nose goes to the hive, which also puts the camera on it and the
        // turret back in the middle of its travel. In MANUAL it is the shooter, at whatever
        // angle the turret was left at, that gets pointed at the hive.
        boolean aiming = gamepad2.left_trigger > TRIGGER_HELD;
        double shooterOffset = turret != null && !turretAuto && Double.isFinite(turret.estimate())
                ? Math.toRadians(turret.estimate()) : 0;
        double aimPower = Double.NaN;
        // While the up cell is out of view, the map accounts for driving since the last picture.
        boolean cameraOnTarget = aimOk && aim.seesHive() && aim.hasAim() && !aim.aimingAtDownCell();
        if (aiming && !cameraOnTarget) aimPower = turnTowardRememberedHive(shooterOffset);
        boolean turningFromMap = Double.isFinite(aimPower);
        if (aimOk) {
            if (aiming && !turningFromMap && !aim.aimingAtDownCell()) {
                aimPower = aim.rotatePower(drive.rawHeading() + shooterOffset, drive.headingRate(), drive.isHeadingReady());
            } else {
                aim.release();
            }
        }
        if (!Double.isFinite(aimPower)) {
            drive.driveField(forward, strafe, rotate, false);
        } else {
            drive.driveField(forward, strafe, aimPower, true);
        }
        boolean aimed = aiming && aimOk && !aim.aimingAtDownCell() && aim.isAimed();
        if (aimed && !wasAimed) gamepad2.rumble(150);
        wasAimed = aimed;

        // One long buzz when field-centric is lost, two short ones when it comes back.
        boolean fieldRelative = drive.isFieldRelative();
        if (wasFieldRelative && !fieldRelative) {
            gamepad2.rumble(800);
            lostFieldRelative = true;
        } else if (!wasFieldRelative && fieldRelative && lostFieldRelative) {
            gamepad2.rumbleBlips(2);
            lostFieldRelative = false;
        }
        wasFieldRelative = fieldRelative;

        String aimStatus = turningFromMap ? "turning toward the hive using odometry" : aimOk ? aim.status(aiming) : "OFF";
        telemetry.addData("AIM (" + HiveAim.allianceName() + " hive)", aimStatus);
        if (drive.isSlow()) telemetry.addLine("SLOW MODE");
        addDriveTelemetry();
        telemetry.addData("Loop time (ms)", "%.0f", loopTimer.milliseconds());
        loopTimer.reset();
    }

    // ------------------------------------------------------------------ odometry and camera

    /**
     * Reads x and y from the Pinpoint (the drive has just updated it) and remembers them, so the
     * hive spot can be worked out from where the robot was when a picture was taken.
     */
    private void readOdometry(long now) {
        // A Pinpoint that restarted (its cable blipped) comes back with its x/y map wiped and
        // its pod settings gone. Send the settings again, and let the camera find the hive
        // afresh in the new map. Once per restart, by the drive's count: going by "needs START"
        // missed a second restart that came before anyone tapped START.
        int restarts = drive.pinpointRestarts();
        if (restarts != restartsHandled) {
            hive.reset();
            odometryNanos = 0;
            headingNanos = 0;
            aim.resetHeading(now);
            setUpOdometryPods();
            restartsHandled = restarts;
        }

        if (drive.isHeadingReady()) headingNanos = now;
        GoBildaPinpointDriver.DeviceStatus status = drive.getHeadingStatus();
        boolean podsWorking = status != GoBildaPinpointDriver.DeviceStatus.FAULT_X_POD_NOT_DETECTED
                && status != GoBildaPinpointDriver.DeviceStatus.FAULT_Y_POD_NOT_DETECTED
                && status != GoBildaPinpointDriver.DeviceStatus.FAULT_NO_PODS_DETECTED;
        if (pinpoint == null || !podsSetUp || !podsWorking) {
            // No x/y, or a pod unplugged mid-match: spots worked out with it mean nothing now.
            if (odometryNanos != 0) hive.reset();
            odometryNanos = 0;
            odometryOk = false;
            return;
        }
        if (drive.isHeadingReady()) {
            double x = pinpoint.getPosX(DistanceUnit.INCH);
            double y = pinpoint.getPosY(DistanceUnit.INCH);
            if (Double.isFinite(x) && Double.isFinite(y)) {
                robotX = x;
                robotY = y;
                odometryNanos = now;
                hive.notePose(now, x, y, drive.rawHeading());
            }
        }
        // A missed read is not a lost map: the spot is kept and the last x/y used for a moment.
        odometryOk = odometryNanos != 0 && now - odometryNanos <= READ_HOLD_NANOS;
    }

    /** Hands a new picture of the hive to the spot on the map. */
    private void takeNewPicture() {
        if (!aimOk) return;
        int count = aim.pictureCount();
        if (count == lastPictureCount) return;
        lastPictureCount = count;
        if (odometryOk) {
            hive.onPicture(aim.pictureNanos(), aim.pictureBearing(), aim.pictureDistance(),
                    aim.pictureTags(), aim.pictureTrust(), aim.targetCell(), aim.pictureOfDownCell());
        }
    }

    /**
     * Which way the turret has to point (degrees from straight ahead, left positive) for the
     * shooter to face the hive, looking lookahead seconds into the future. NaN if we do not
     * know where the hive is. Offsets and the nudge are not in it yet.
     */
    private double hiveTurretDegrees(double lookahead, long now) {
        if (headingNanos != 0 && now - headingNanos <= READ_HOLD_NANOS) {
            double heading = drive.rawHeading() + drive.headingRate() * lookahead;
            double bearing = Double.NaN;
            if (odometryOk && hive.isKnown()) {
                double cos = Math.cos(heading);
                double sin = Math.sin(heading);
                double turretX = robotX + TURRET_FORWARD_INCHES * cos - TURRET_LEFT_INCHES * sin;
                double turretY = robotY + TURRET_FORWARD_INCHES * sin + TURRET_LEFT_INCHES * cos;
                if (lookahead > 0) {
                    double[] velocity = hive.velocity(now);
                    turretX += velocity[0] * lookahead;
                    turretY += velocity[1] * lookahead;
                }
                bearing = Math.atan2(hive.y() - turretY, hive.x() - turretX);
            } else if (aimOk && aim.hasAim() && !aim.aimingAtDownCell()) {
                bearing = aim.aimHeading();
            }
            if (Double.isFinite(bearing)) return Math.toDegrees(AngleUnit.normalizeRadians(bearing - heading));
        }
        // No gyro to hold a direction with. The camera is fixed to the chassis, so while it can
        // see the hive the angle it reads is the turret angle (right is negative for the turret).
        if (aimOk && aim.seesHive() && !aim.aimingAtDownCell()) return -aim.offDegrees();
        return Double.NaN;
    }

    /**
     * Tells the shooter how far the hive is from the turret, for the shot speed. The spot on the
     * map is best: it is steadier than any one picture and still there with the hive off to the
     * side. When it is still only the starting guess, the camera's own distance (two tags in
     * view) beats it. The guess is passed on as a guess: the speed can use it, but no shot can
     * be saved against it.
     */
    private void updateShotDistance() {
        double fromMap = Double.NaN;
        boolean mapSure = false;
        if (odometryOk && hive.isKnown()) {
            double heading = drive.rawHeading();
            double turretX = robotX + TURRET_FORWARD_INCHES * Math.cos(heading) - TURRET_LEFT_INCHES * Math.sin(heading);
            double turretY = robotY + TURRET_FORWARD_INCHES * Math.sin(heading) + TURRET_LEFT_INCHES * Math.cos(heading);
            fromMap = Math.hypot(hive.x() - turretX, hive.y() - turretY);
            mapSure = hive.distanceIsSure(turretX, turretY);
        }
        double fromCamera = aimOk ? aim.distanceInches() : Double.NaN;
        if (mapSure) shooter.setShotDistance(fromMap, true);
        else if (Double.isFinite(fromCamera)) shooter.setShotDistance(fromCamera, true);
        else shooter.setShotDistance(fromMap, false);
    }

    /**
     * Turn power toward the spot odometry remembers (positive = turn right, like the stick), or
     * NaN if there is none. A plain version of the auto aim's turn: it only has to get the hive
     * in front of the camera, and the auto aim does the fine part from there.
     */
    private double turnTowardRememberedHive(double shooterOffset) {
        if (!odometryOk || !hive.isKnown() || !drive.isHeadingReady()) return Double.NaN;
        double bearing = Math.atan2(hive.y() - robotY, hive.x() - robotX);
        double error = AngleUnit.normalizeRadians(bearing - drive.rawHeading() - shooterOffset);
        double turnLeft = HiveAim.KP * error - HiveAim.KD * drive.headingRate();
        return -Math.max(-HiveAim.MAX_TURN_POWER, Math.min(HiveAim.MAX_TURN_POWER, turnLeft));
    }

    // ------------------------------------------------------------------ intake, index and gate

    /**
     * The intake and the index always run together. LEFT TRIGGER (spit out) beats LEFT BUMPER
     * (shoot), which beats RIGHT TRIGGER (intake), the same order as MAIN TELEOP.
     *
     * @param feedScale 1 from the shooter normally, 0 between pollen when the shooter menu's
     *                  "Feed off" is set, and 0 just after an outtake while the flywheels are
     *                  still turning backwards.
     */
    private void runIntake(double feedScale) {
        boolean outtake = gamepad1.left_trigger > TRIGGER_PRESSED;
        boolean shoot = gamepad1.left_bumper;
        boolean intake = gamepad1.right_trigger > TRIGGER_PRESSED;
        if (outtake) {
            intakeIndex.outtake();
        } else if (shoot) {
            // Gate open, belt and intake roller both pushing, so the last pollen gets up too.
            intakeIndex.feed(feedScale);
        } else if (intake) {
            // Without the gate nothing holds the pollen back, so the belt stays still.
            intakeIndex.intake(intakeIndex.gateState() == null ? 0 : IntakeAndIndex.INDEX_LOAD_POWER);
        } else {
            intakeIndex.command(0, 0);
        }
        intakeIndex.update();

        String gate = intakeIndex.gateState();
        telemetry.addData("Intake / index power", "%.2f / %.2f%s", intakeIndex.intakePower(), intakeIndex.indexPower(),
                gate == null ? "" : ", gate " + gate);
        if (shoot && !outtake && feedScale < 1.0 && shooterOk && shooter.isCoasting()) {
            telemetry.addLine("Index is waiting: flywheels still turning backwards");
        }
    }

    // ------------------------------------------------------------------ turret buttons

    private void runTurret(double dt, long now) {
        if (turret.waitingForArm()) {
            turret.armInput(now, gamepad1.left_stick_button,
                    Math.abs(gamepad1.right_stick_x)<=.15 && Math.abs(gamepad1.right_stick_y)<=.15
                    && Math.abs(gamepad1.left_stick_x)<=.15 && Math.abs(gamepad1.left_stick_y)<=.15
                    && !gamepad1.y && !gamepad1.start && !gamepad1.right_stick_button
                    && !gamepad1.left_bumper && !gamepad1.right_bumper
                    && gamepad1.left_trigger<=.1 && gamepad1.right_trigger<=.1);
        }
        if (!turret.motion.ready || turret.motion.fault!=null || turret.motion.checkingIdle()) stickArmed = false;
        else if (Math.abs(gamepad1.right_stick_x)<=.15 && Math.abs(gamepad1.right_stick_y)<=.15
                && !gamepad1.right_stick_button && !gamepad1.y) stickArmed = true;
        boolean enabled = stickArmed;
        if (!enabled) turretAuto = centering = false;
        if (enabled && gamepad1.y && !gamepad1.start && !yWasDown) {
            turretAuto = !turretAuto;
            centering = false;
            gamepad1.rumbleBlips(turretAuto ? 2 : 1);
        }
        yWasDown = gamepad1.y;

        double stick = gamepad1.right_stick_x;
        if (!Double.isFinite(stick) || Math.abs(stick) <= 0.15) stick = 0;
        else stick = Math.copySign((Math.abs(stick) - 0.15) / 0.85, stick);
        boolean click = gamepad1.right_stick_button && !stickButtonWasDown;
        stickButtonWasDown = gamepad1.right_stick_button;

        double wanted = Double.NaN;
        if (turretAuto) {
            double bearing = hiveTurretDegrees(TURRET_LAG_SECONDS, now);
            if (click) nudgeDegrees = 0;
            if (Double.isFinite(bearing)) {
                if (!click) nudgeDegrees = Math.max(-MAX_NUDGE_DEGREES,
                        Math.min(MAX_NUDGE_DEGREES, nudgeDegrees + stick * 8 * dt));
                wanted = bearing - TURRET_AIM_OFFSET_DEGREES - nudgeDegrees;
            }
        } else {
            if (stick != 0) centering = false;
            else if (enabled && click) centering = true;
            if (centering) wanted = 0;
        }
        boolean retry = click && turret.motion.retryReady && Math.abs(gamepad1.right_stick_x)<=.15
                && Math.abs(gamepad1.right_stick_y)<=.15 && !gamepad1.y && !gamepad1.start;
        turret.update(wanted, turretAuto || !enabled ? 0 : -stick, now, retry);
        TurretMotion motion = turret.motion;
        if (motion.checkingIdle()) stickArmed = turretAuto = centering = false;
        if (centering && motion.settled(now)) centering = false;

        int outOfReach = turretAuto && motion.ready ? motion.outOfReach : 0;
        if (outOfReach != 0 && wasOutOfReach == 0 && now - outOfReachBuzzNanos > 2_000_000_000L) {
            gamepad2.rumble(300);
            outOfReachBuzzNanos = now;
        }
        wasOutOfReach = outOfReach;
        String status = motion.retryReady ? "OFF: if clear, click centered right stick once to recheck neutral"
                : motion.watchNeutral ? "OFF: checking for movement"
                : motion.fault != null ? "OFF: " + motion.fault
                : turret.waitingForArm() ? "OFF: clear turret, center sticks, click GP1 LEFT stick for neutral check"
                : turret.checkingBaseline() ? "Output off, checking sensor"
                : motion.checkingIdle() ? "PWM off, checking sensor. Release stick and Y"
                : !motion.ready ? "Checking neutral"
                : !stickArmed ? "Release right stick and Y for MANUAL"
                : motion.blockedSide != 0 ? (motion.blockedSide>0 ? "Left blocked. Move right" : "Right blocked. Move left")
                : motion.parked && !turretAuto && !centering ? "MANUAL: idle, PWM off. Right stick to turn"
                : motion.fastSweep ? "MANUAL: fast sweep"
                : centering ? "MANUAL: centering"
                : turretStatus(Double.isFinite(wanted) ? hiveTurretDegrees(0, now) : Double.NaN, outOfReach, now);
        telemetry.addData("TURRET", turret.mode() + " / " + status);
        telemetry.addData("Turret analog 0 (V)", "%.3f", turret.volts());
        if (turretAngle1 != null) telemetry.addData("Turret analog 1 (V)", "%.3f", TurretAxis.voltage(turretAngle1));
        if (motion.ready) {
            telemetry.addData("Measured angle", describeAngle(motion.angle));
            if (motion.fullRotation()) telemetry.addData("Net turns", "%.2f", motion.rotation/360);
            if (Double.isFinite(wanted)) telemetry.addData("Turret target", describeAngle(motion.target));
            if (turretAuto) telemetry.addData("Nudge (+right)", "%.1f", nudgeDegrees);
        }
    }

    private String turretStatus(double hiveNowDegrees, int outOfReach, long now) {
        if (!turretAuto) return "MANUAL: right stick turns it, click = straight ahead. Y = back to AUTO";
        if (!Double.isFinite(hiveNowDegrees)) {
            return aimOk ? "AUTO, waiting for the hive: point the robot at it once (gamepad 2 LEFT TRIGGER)"
                    : "AUTO, but no camera: Y for MANUAL";
        }
        if (outOfReach != 0) {
            return "HIVE OUT OF REACH: driver, turn the robot " + (outOfReach > 0 ? "LEFT" : "RIGHT")
                    + " (or hold LEFT TRIGGER)";
        }
        String source;
        if (odometryOk && hive.isKnown()) {
            // "camera" only while its pictures are going into the spot: a view of just the down
            // cell is not, and then the aim really is coming from odometry.
            double ago = hive.secondsSinceSeen(now);
            source = ago < 0.5 ? "camera" : String.format("odometry, camera saw it %.0f s ago", ago);
        } else if (headingNanos != 0 && now - headingNanos <= READ_HOLD_NANOS && aim.hasAim()) {
            source = "camera + gyro, no x/y";
        } else {
            source = "camera only, no gyro";
        }
        double distance = odometryOk && hive.isKnown() ? Math.hypot(hive.x() - robotX, hive.y() - robotY) : Double.NaN;
        String howFar = Double.isFinite(distance) ? String.format(", %.0f in%s", distance, hive.distanceIsSure(robotX, robotY) ? "" : " (guess)") : "";
        double wantedNow = TurretMotion.wrap(hiveNowDegrees - TURRET_AIM_OFFSET_DEGREES - nudgeDegrees);
        double toGo = Math.abs(TurretMotion.wrap(wantedNow - turret.estimate()));
        boolean reachableNow = turret.motion.fullRotation() || wantedNow <= TurretMotion.LEFT + LOCKED_DEGREES && wantedNow >= TurretMotion.RIGHT - LOCKED_DEGREES;
        return (turret.motion.settled(now) && toGo <= LOCKED_DEGREES && reachableNow ? "LOCKED" : String.format("turning, %.0f deg to go", toGo))
                + " (" + source + howFar + ")";
    }

    private static String describeAngle(double degrees) {
        if (Math.abs(degrees) < 0.5) return "straight ahead";
        return String.format("%.0f deg %s", Math.abs(degrees), degrees > 0 ? "left" : "right");
    }

    private void addDriveTelemetry() {
        if (!problems.isEmpty()) telemetry.addLine(problems);
        String hubWarning = HubReset.warning();
        if (hubWarning != null) telemetry.addLine(hubWarning);
        telemetry.addData("Pinpoint", drive.getHeadingStatus());
        telemetry.addData("Field heading (deg)", drive.getFieldHeadingDegrees());
        telemetry.addData("Drive", drive.getDriveStatus());
        String pinpointHistory = drive.pinpointHistory();
        if (pinpointHistory != null) telemetry.addLine(pinpointHistory);
        drive.addPowerTelemetry(telemetry);
        telemetry.addLine("START (gamepad 2): make current robot direction field-forward");
    }

    @Override
    public void stop() {
        if (turret != null) turret.stop();
        //----------PLAYER ONE-------------

        if (intakeIndex != null) intakeIndex.stop();
        shooter.stop();

        //----------PLAYER TWO-------------

        drive.stop();
        aim.stop();
    }

    // ===================================================================== where the hive is

    /**
     * The hive as a spot on the Pinpoint's x/y map, in inches. The camera only ever says two
     * things about it: which way it is (good to about a degree) and roughly how far (from how
     * far apart the tags look, which reads up to 40% long when the sticker is seen from the
     * side). So each picture is kept as two lines:
     *
     *   "the hive is somewhere on this line"  (from where the camera was, the way it looked)
     *   "about this far along it"             (believed much less)
     *
     * and the spot is the point that fits all the recent lines best. Pictures from one place
     * all cross at the right direction, but only the distance says how far along. Pictures
     * from two different places cross each other at the hive itself, so as soon as the robot
     * has moved a little the spot is pinned down by the angles alone and the distance hardly
     * matters any more. That is what keeps the odometry aim right after the camera loses it.
     *
     * Older pictures fade as the robot drives (odometry drifts with distance driven, not with
     * time) and, slowly, with time. While the camera can see the hive it sends 30 pictures a
     * second, so the newest view takes over within a few tenths of a second anyway. Between
     * pictures the spot does not move: the robot's own x/y says which way it is from wherever
     * the robot has got to.
     *
     * A hive tip (the other cell becomes the target) or a Pinpoint restart wipes it. A picture
     * of only the down cell does not: it is skipped.
     */
    static final class HiveSpot {
        // How much each reading is believed (one standard deviation). Only the ratios matter.
        /** The bearing to the middle of the sticker with two or more tags in view. */
        private static final double BEARING_ERROR_DEGREES = 1.0;
        /**
         * With one tag in view the bearing may be to that tag instead of the sticker's middle,
         * and the outer tags are 6.5 in from it. One tag at the edge of the picture is the usual
         * first sight of the hive as the robot turns toward it, so it must not drag a good spot.
         */
        private static final double ONE_TAG_ERROR_INCHES = 6.5;
        /** The camera's distance, as a fraction of itself. */
        private static final double DISTANCE_ERROR_FRACTION = 0.25;
        /** The guessed distance, used only while nothing better is known. */
        private static final double GUESS_ERROR_INCHES = 60;
        /** A picture counts a third as much once the robot has driven this far since it... */
        private static final double MEMORY_INCHES = 120;
        /** ...or this long has passed (the two add up). */
        private static final double MEMORY_SECONDS = 10.0;
        /** The distance shows as a guess on the Driver Station until it is surer than this. */
        private static final double SURE_INCHES = 20;
        private static final double MIN_RANGE_INCHES = 12;

        private static final int HISTORY = 64;
        /** Robot speed is worked out over about this long. */
        private static final long VELOCITY_NANOS = 100_000_000L;

        private final double cameraForward;
        private final double cameraLeft;
        private final double guessInches;

        // Recent robot poses, so we can look up where the camera was when a picture was taken.
        private final long[] poseNanos = new long[HISTORY];
        private final double[] poseX = new double[HISTORY];
        private final double[] poseY = new double[HISTORY];
        private final double[] poseHeading = new double[HISTORY];
        private int count;
        private int next;
        /** Total distance the robot has driven, inches, and what it was at the last picture. */
        private double odometer;
        private double odometerAtPicture;

        // The best fit, kept as running sums (the "normal equations" of a least-squares fit):
        // every line adds weight x (its direction)(its direction) and weight x (its direction)
        // x (where it says the hive is). The spot is then one 2 x 2 solve.
        private double sumXX, sumXY, sumYY, sumX, sumY;
        private long lastPictureNanos;

        private boolean known;
        private double x;
        private double y;
        private long seenNanos;
        private int cell = -1;

        HiveSpot(double cameraForward, double cameraLeft, double guessInches) {
            this.cameraForward = cameraForward;
            this.cameraLeft = cameraLeft;
            this.guessInches = guessInches;
        }

        /** Forget the spot and the remembered poses (the x/y map itself has changed). */
        void reset() {
            forgetSpot();
            count = 0;
            next = 0;
        }

        private void forgetSpot() {
            known = false;
            sumXX = sumXY = sumYY = sumX = sumY = 0;
        }

        void notePose(long nanos, double robotX, double robotY, double heading) {
            if (!Double.isFinite(robotX) || !Double.isFinite(robotY) || !Double.isFinite(heading)) return;
            if (count > 0) {
                int last = (next - 1 + HISTORY) % HISTORY;
                if (nanos <= poseNanos[last]) return;
                odometer += Math.hypot(robotX - poseX[last], robotY - poseY[last]);
            }
            poseNanos[next] = nanos;
            poseX[next] = robotX;
            poseY[next] = robotY;
            poseHeading[next] = heading;
            next = (next + 1) % HISTORY;
            if (count < HISTORY) count++;
        }

        /**
         * One picture of the hive: the gyro bearing it was seen at (radians), its distance in
         * inches (NaN if not measured), how many of its tags were in view, how much to believe
         * the picture (0.2 to 1, less in a fast spin), which cell it was, and whether that is
         * the down cell (the up cell was seen lately, just not in this picture).
         */
        void onPicture(long takenNanos, double bearing, double distance, int tags, double trust, int targetCell,
                       boolean downCell) {
            if (count == 0 || downCell || !Double.isFinite(bearing) || !(trust > 0)
                    || !Double.isFinite(trust) || (known && takenNanos <= lastPictureNanos)) return;
            if (targetCell != cell) {
                // The hive tipped, or this is the first sighting.
                forgetSpot();
                cell = targetCell;
            }
            double[] pose = poseAt(takenNanos);
            double cos = Math.cos(pose[2]);
            double sin = Math.sin(pose[2]);
            double cameraX = pose[0] + cameraForward * cos - cameraLeft * sin;
            double cameraY = pose[1] + cameraForward * sin + cameraLeft * cos;

            if (known) {
                double driven = odometer - odometerAtPicture;
                double seconds = Math.max(0, takenNanos - lastPictureNanos) / 1e9;
                double fade = Math.exp(-driven / MEMORY_INCHES - seconds / MEMORY_SECONDS);
                sumXX *= fade;
                sumXY *= fade;
                sumYY *= fade;
                sumX *= fade;
                sumY *= fade;
            }
            lastPictureNanos = takenNanos;
            odometerAtPicture = odometer;

            // Along the line of sight (u) and across it (n).
            double ux = Math.cos(bearing);
            double uy = Math.sin(bearing);
            double nx = -uy;
            double ny = ux;
            double alongCamera = ux * cameraX + uy * cameraY;
            // A picture taken in the middle of a fast spin is blurred and its timing less sure.
            double belief = Math.max(0, Math.min(1, trust));
            belief *= belief;

            // Roughly how far, to turn a bearing error in degrees into inches. Never under a
            // foot: right up against the hive this would go to 0 and one picture would weigh
            // more than everything else put together.
            double range = Double.isFinite(distance) && distance > 0 ? distance
                    : known ? Math.hypot(x - cameraX, y - cameraY) : guessInches;
            double across = Math.max(MIN_RANGE_INCHES, range) * Math.toRadians(BEARING_ERROR_DEGREES);
            if (tags < 2) across = Math.hypot(across, ONE_TAG_ERROR_INCHES);
            add(nx, ny, nx * cameraX + ny * cameraY, belief / (across * across));

            if (Double.isFinite(distance) && distance > 0) {
                double error = DISTANCE_ERROR_FRACTION * distance;
                add(ux, uy, alongCamera + distance, belief / (error * error));
            }

            // The guess: one weak pull toward "guessInches along this line of sight", added
            // only for the solve and never kept. Kept with the pictures it would add up as fast
            // as they do and pull a far hive in toward the guess for good (a hive 150 in away
            // settled at 130). Like this it only counts until real distances, or a little
            // driving, say otherwise.
            double guess = 1.0 / (GUESS_ERROR_INCHES * GUESS_ERROR_INCHES);
            double guessValue = alongCamera + guessInches;
            double xx = sumXX + guess * ux * ux;
            double xy = sumXY + guess * ux * uy;
            double yy = sumYY + guess * uy * uy;
            double bx = sumX + guess * ux * guessValue;
            double by = sumY + guess * uy * guessValue;

            double determinant = xx * yy - xy * xy;
            // Written this way round so a NaN fails it too.
            if (!(determinant > 1e-12)) return;
            double newX = (yy * bx - xy * by) / determinant;
            double newY = (xx * by - xy * bx) / determinant;
            if (!Double.isFinite(newX) || !Double.isFinite(newY)) return;
            x = newX;
            y = newY;
            known = true;
            seenNanos = takenNanos;
        }

        /** One line "direction . hive = value", with its weight. */
        private void add(double dx, double dy, double value, double weight) {
            sumXX += weight * dx * dx;
            sumXY += weight * dx * dy;
            sumYY += weight * dy * dy;
            sumX += weight * dx * value;
            sumY += weight * dy * value;
        }

        boolean isKnown() {
            return known;
        }

        /**
         * True when the distance to the spot, seen from (fromX, fromY), comes from the camera's
         * distance or from pictures taken from different places, not from the guess.
         */
        boolean distanceIsSure(double fromX, double fromY) {
            if (!known) return false;
            double range = Math.hypot(x - fromX, y - fromY);
            if (range < 1) return false;
            double determinant = sumXX * sumYY - sumXY * sumXY;
            if (determinant <= 1e-12) return false;
            double ux = (x - fromX) / range;
            double uy = (y - fromY) / range;
            // Project the inverse of the fit matrix onto the line of sight to get range variance.
            double variance = (sumYY * ux * ux - 2 * sumXY * ux * uy + sumXX * uy * uy) / determinant;
            return variance <= SURE_INCHES * SURE_INCHES;
        }

        double x() {
            return x;
        }

        double y() {
            return y;
        }

        double secondsSinceSeen(long now) {
            return (now - seenNanos) / 1e9;
        }

        /** Robot speed in inches per second along x and y, from the last tenth of a second of poses. */
        double[] velocity(long now) {
            if (count < 2) return new double[] {0, 0};
            int newest = (next - 1 + HISTORY) % HISTORY;
            int older = newest;
            for (int i = 1; i < count; i++) {
                older = (newest - i + HISTORY) % HISTORY;
                if (poseNanos[newest] - poseNanos[older] >= VELOCITY_NANOS) break;
            }
            double seconds = (poseNanos[newest] - poseNanos[older]) / 1e9;
            // A stale history (the robot was not read for a while) says nothing about now.
            if (seconds <= 0 || now - poseNanos[newest] > 2 * VELOCITY_NANOS) return new double[] {0, 0};
            return new double[] {(poseX[newest] - poseX[older]) / seconds, (poseY[newest] - poseY[older]) / seconds};
        }

        /** Where the robot was (x, y, heading) at that time, in between the two poses either side of it. */
        double[] poseAt(long nanos) {
            int newest = (next - 1 + HISTORY) % HISTORY;
            int older = newest;
            int newer = -1;
            for (int i = 0; i < count; i++) {
                older = (newest - i + HISTORY) % HISTORY;
                if (poseNanos[older] <= nanos) break;
                newer = older;
            }
            // Older than everything remembered, or newer than the newest: use the closest one.
            if (newer < 0 || poseNanos[older] > nanos) {
                return new double[] {poseX[older], poseY[older], poseHeading[older]};
            }
            long gap = poseNanos[newer] - poseNanos[older];
            double part = gap <= 0 ? 0 : (double) (nanos - poseNanos[older]) / gap;
            double turn = AngleUnit.normalizeRadians(poseHeading[newer] - poseHeading[older]);
            return new double[] {
                    poseX[older] + part * (poseX[newer] - poseX[older]),
                    poseY[older] + part * (poseY[newer] - poseY[older]),
                    AngleUnit.normalizeRadians(poseHeading[older] + part * turn)};
        }
    }
}
