package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

@Autonomous(name = "Blue 4 - Preload and Park", group = "Blue")
public class BluePreloadPark extends OpMode {
    private enum AutoState { DRIVE_TO_NORTH, DRIVE_TO_SOUTH, DRIVE_TO_PARK, COMPLETE }

    private Follower follower;
    private PathChain toNorth, toSouth, toPark;
    private AutoState autoState = AutoState.COMPLETE;

    @Override
    public void init() {
        Pose start = new Pose(83.5, 133, Math.toRadians(270));
        Pose north = new Pose(112, 120, Math.toRadians(270));
        Pose south = new Pose(112, 31, Math.toRadians(90));
        Pose park = new Pose(130, 35, Math.toRadians(90));

        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(start);
        follower.setMaxPower(0.6);

        toNorth = follower.pathBuilder()
                .addPath(new BezierLine(start, north))
                .setConstantHeadingInterpolation(north.getHeading())
                .build();

        toSouth = follower.pathBuilder()
                .addPath(new BezierLine(north, south))
                .setLinearHeadingInterpolation(north.getHeading(), south.getHeading())
                .build();

        toPark = follower.pathBuilder()
                .addPath(new BezierLine(south, park))
                .setConstantHeadingInterpolation(park.getHeading())
                .build();

        telemetry.addLine("Auton Ready");
        telemetry.update();
    }

    @Override
    public void start() {
        follower.followPath(toNorth, true);
        autoState = AutoState.DRIVE_TO_NORTH;
    }

    @Override
    public void loop() {
        follower.update();
        if (!follower.isBusy()) {
            autonomousPathUpdate();
        }

        Pose current = follower.getPose();
        telemetry.addData("X", current.getX());
        telemetry.addData("Y", current.getY());
        telemetry.addData("Heading", Math.toDegrees(current.getHeading()));
        telemetry.addData("State", autoState);
        telemetry.update();
    }

    private void autonomousPathUpdate() {
        switch (autoState) {
            case DRIVE_TO_NORTH:
                follower.followPath(toSouth, true);
                autoState = AutoState.DRIVE_TO_SOUTH;
                break;
            case DRIVE_TO_SOUTH:
                follower.followPath(toPark, false);
                autoState = AutoState.DRIVE_TO_PARK;
                break;
            case DRIVE_TO_PARK:
                autoState = AutoState.COMPLETE;
                break;
            case COMPLETE:
                break;
        }
    }

    @Override
    public void stop() {
        if (follower != null) follower.breakFollowing();
    }
}
