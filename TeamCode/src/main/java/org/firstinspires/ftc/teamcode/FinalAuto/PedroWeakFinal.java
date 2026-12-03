package org.firstinspires.ftc.teamcode.FinalAuto;//package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static com.sun.tools.doclint.Entity.or;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.FinalAuto.pedro.PedroTuning.Constants;
import org.firstinspires.ftc.teamcode.FinalTeleOp.RobotSensors.AprilTagLimelightTest;

@Autonomous(name = "PedroWeakFinal", group = "Autonomous")
public class PedroWeakFinal extends LinearOpMode {

    private Follower follower;

    private final AprilTagLimelightTest tag = new AprilTagLimelightTest();
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(61.6777, 133.2652, 90);
    private final Pose path1 = poseFactory.of(61.4226, 129.4677, 90);
    private final Pose point2 = poseFactory.of(8.3738, 120.1693, 90);

    // Autonomous routine
    public Command autoRoutine() {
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
        if (tag.getTagBySpecificId(30) != null || tag.getTagBySpecificId(31) != null ||
                tag.getTagBySpecificId(32) != null || tag.getTagBySpecificId(33) != null) {
            return Paths.line(start, path1).linear(start, path1);
        } else {
            return Paths.line(start, path1).constant(path1);
        }
    }

    public Path path2() {
        return Paths.line(path1, point2).constant(point2);
    }
}

