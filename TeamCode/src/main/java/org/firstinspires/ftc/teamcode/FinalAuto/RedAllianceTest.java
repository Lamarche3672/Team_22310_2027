package org.firstinspires.ftc.teamcode.FinalAuto;

import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.FinalAuto.FinalMechanismsAuto.FlywheelAuto;
import org.firstinspires.ftc.teamcode.FinalTeleOp.RobotSensors.AprilTagLimelightTest;

@Autonomous(name = "Red Alliance Strong Test", group = "Autonomous", preselectTeleOp = "MAIN TELEOP")
public class RedAllianceTest extends AutoBase {

    private static final double FIRST_SHOT_VELOCITY = FlywheelAuto.HIGH_VELOCITY;
    private static final double TAG_WINDOW_MS = 20_000;
    private static final int[] SHOOTING_TAG_IDS = {30, 31, 32, 33};

    private final PoseFactory poseFactory = alliancePoseFactory();
    private final Pose start = poseFactory.of(61.6777, 133.2652, 90);
    private final Pose path1 = poseFactory.of(61.4226, 129.4677, 90);
    private final Pose parking = poseFactory.of(8.3738, 120.1693, 90);
    private final AprilTagLimelightTest tag = new AprilTagLimelightTest();
    private final ElapsedTime tagWindow = new ElapsedTime();
    private boolean matchingTagSeen;
    private boolean tagReady;

    @Override
    protected String autoName() {
        return (isBlueAlliance() ? "Blue" : "Red") + " Alliance Strong Test";
    }

    @Override
    protected Pose startPose() {
        return start;
    }

    @Override
    protected Pose parkPose() {
        return parking;
    }

    @Override
    protected Command scoringRoutine() {
        return sequential(
                step("1  Move forward", drive.follow(path1(), 2500)),
                step("2  Watch for AprilTag", waitForTagOrTimeout()),
                step("3  Shoot if tag seen", shootWhenTagWasSeen()),
                stopTagCamera());
    }

    private Command waitForTagOrTimeout() {
        return sequential(
                com.pedropathing.ivy.commands.Commands.instant(() -> {
                    if (tagReady) tag.start();
                    matchingTagSeen = false;
                    tagWindow.reset();
                }),
                waitUntil(() -> {
                    // No Limelight: no tag can ever show up, so don't sit out the whole window.
                    if (!tagReady) return true;
                    tag.update();
                    matchingTagSeen = hasShootingTag();
                    return matchingTagSeen || tagWindow.milliseconds() >= TAG_WINDOW_MS;
                }).raceWith(waitMs(TAG_WINDOW_MS)));
    }

    private boolean hasShootingTag() {
        for (int id : SHOOTING_TAG_IDS) {
            if (tag.getTagBySpecificId(id) != null) return true;
        }
        return false;
    }

    private Command shootWhenTagWasSeen() {
        return com.pedropathing.ivy.commands.Commands.conditional(
                () -> matchingTagSeen,
                volley(FIRST_SHOT_VELOCITY),
                com.pedropathing.ivy.commands.Commands.instant(() -> { }));
    }

    @Override
    public void runOpMode() {
        // AutoBase initializes the drive and other mechanisms in its own lifecycle. Initialize
        // this optional camera first so a missing Limelight does not stop the autonomous.
        try {
            tag.init(hardwareMap);
            tagReady = true;
        } catch (RuntimeException ignored) {
            tagReady = false;
        }
        super.runOpMode();
    }

    /*
     * The base class owns final mechanism cleanup, so stop the optional Limelight from the
     * scheduled routine after the tag decision has been made.
     */
    private Command stopTagCamera() {
        return com.pedropathing.ivy.commands.Commands.instant(tag::stop);
    }

    public Path path1() {
        return Paths.line(start, path1).constant(path1);
    }
}