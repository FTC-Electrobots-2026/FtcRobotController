package org.firstinspires.ftc.teamcode.pedro;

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

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

@Autonomous(name = "PedroPathingPos2", group = "Autonomous")
public class PedroPathingPos2 extends LinearOpMode {

    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56, 8, 270);
    private final Pose point1 = poseFactory.of(56.474, 7.5578, 270);

    private final Pose point2Start = poseFactory.of(56.474, 7.5578, 270);
    private final Pose point2 = poseFactory.of(12.9528, 46.7818, 180);

    private final Pose point3Start = poseFactory.of(12.9528, 46.7818, 180);
    private final Pose point3 = poseFactory.of(57.9546, 130.4536, 90);

    private final Pose point4Start = poseFactory.of(57.9546, 130.4536, 90);
    private final Pose point4 = poseFactory.of(47.3751, 130.4402, 90);

    private final Pose point5Start = poseFactory.of(47.3751, 130.4402, 90);
    private final Pose point5 = poseFactory.of(57.6809, 130.5429, 90);

    private final Pose point6Start = poseFactory.of(57.6809, 130.5429, 90);
    private final Pose point6 = poseFactory.of(7.9222, 115.5587, 180);

    // Autonomous routine with 3-second stops (3000 ms) at each point
    public Command autoRoutine() {
        return sequential(
                follow(follower, path1()),
                waitMs(3000),
                follow(follower, path2()),
                waitMs(3000),
                follow(follower, path3()),
                waitMs(3000),
                follow(follower, path4()),
                waitMs(3000),
                follow(follower, path5()),
                waitMs(3000),
                follow(follower, path6()),
                waitMs(3000),
                instant(() -> follower.stop()
        ):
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
        return Paths.line(start, point1).linear(start, point1);
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.line(point3Start, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.line(point4Start, point4).linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.line(point5Start, point5).linear(point5Start, point5);
    }

    public Path path6() {
        return Paths.line(point6Start, point6).linear(point6Start, point6);
    }
}

