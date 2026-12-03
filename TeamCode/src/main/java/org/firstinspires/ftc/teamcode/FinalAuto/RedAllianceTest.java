package org.firstinspires.ftc.teamcode.FinalAuto;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.FinalAuto.FinalMechanismsAuto.FlywheelAuto;
import org.firstinspires.ftc.teamcode.FinalAuto.pedro.PedroTuning.Constants;
import org.firstinspires.ftc.teamcode.FinalTeleOp.RobotSensors.AprilTagLimelightTest;


@Autonomous(name = "Red Alliance Strong Test", group = "Autonomous", preselectTeleOp = "MAIN TELEOP")
public class RedAllianceTest extends AutoBase {

    private Follower follower;
    private boolean checkUp = false;

    private final AprilTagLimelightTest tag = new AprilTagLimelightTest();
    
    private static final double FIRST_SHOT_VELOCITY = FlywheelAuto.HIGH_VELOCITY;
    
    private final PoseFactory poseFactory = alliancePoseFactory();
    private final Pose start = poseFactory.of(61.6777, 133.2652, 90);
    private final Pose path1 = poseFactory.of(61.4226, 129.4677, 90);
    private final Pose parking = poseFactory.of(8.3738, 120.1693, 90);

    @Override
    protected String autoName() {
        return (isBlueAlliance() ? "Blue" : "Red") + " Alliance Strong";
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
                step("1  Shoot preloads", sequential(
                        drive.holdCommand(),
                        volley(FIRST_SHOT_VELOCITY))));
    }
    public Command autoRoutine() {
        while(!checkUp) {
            if (tag.getTagBySpecificId(30) != null || tag.getTagBySpecificId(31) != null ||
                    tag.getTagBySpecificId(32) != null || tag.getTagBySpecificId(33) != null) {
                path1();
                checkUp = true;
            } else {
                ElapsedTime timer = new ElapsedTime();
                boolean isDoneTimer = false;
                while(timer.seconds() <= 20 && !isDoneTimer) {
                    isDoneTimer = true;
                    path2();
                    checkUp = true;
                }
            }
        }
        return sequential(
                follow(follower, path1()),
                follow(follower, path2())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }
    public Path path1() {
            return Paths.line(start, path1).constant(path1);
    }

    public Path path2() {
        return Paths.line(path1, parking).constant(parking);
    }
}