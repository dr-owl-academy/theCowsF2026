package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

@Autonomous(name = "Blue 5 - Right Flower and Park (drive only)", group = "Blue")
public class BlueRightFlowerPark extends OpMode {
    private enum State { NORTH_SHOT, FLOWER, SOUTH_SHOT, PARK, DONE }

    private Follower follower;
    private PathChain toNorthShot, toFlower, toSouthShot, toPark;
    private State state = State.DONE;

    @Override
    public void init() {
        Pose start = new Pose(96, 133, Math.toRadians(270));
        Pose northShot = new Pose(83.5, 132.615, Math.toRadians(270));
        Pose beforeFlower = new Pose(110.91, 112.74, Math.toRadians(0));
        Pose approach = new Pose(111.28, 94.26, Math.toRadians(0));
        Pose flower = new Pose(125.51, 94.35, Math.toRadians(0));
        Pose transit = new Pose(112, 31, Math.toRadians(90));
        Pose southShot = new Pose(83.5, 31, Math.toRadians(90));
        Pose park = new Pose(130, 35, Math.toRadians(90));

        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(start);
        follower.setMaxPower(0.5);

        toNorthShot = follower.pathBuilder()
                .addPath(new BezierLine(start, northShot))
                .setConstantHeadingInterpolation(northShot.getHeading())
                .build();

        toFlower = follower.pathBuilder()
                .addPath(new BezierLine(northShot, beforeFlower))
                .setLinearHeadingInterpolation(northShot.getHeading(), beforeFlower.getHeading())
                .addPath(new BezierLine(beforeFlower, approach))
                .setConstantHeadingInterpolation(approach.getHeading())
                .addPath(new BezierLine(approach, flower))
                .setConstantHeadingInterpolation(flower.getHeading())
                .build();

        toSouthShot = follower.pathBuilder()
                .addPath(new BezierLine(flower, approach))
                .setConstantHeadingInterpolation(approach.getHeading())
                .addPath(new BezierLine(approach, transit))
                .setLinearHeadingInterpolation(approach.getHeading(), transit.getHeading())
                .addPath(new BezierLine(transit, southShot))
                .setConstantHeadingInterpolation(southShot.getHeading())
                .build();

        toPark = follower.pathBuilder()
                .addPath(new BezierLine(southShot, transit))
                .setConstantHeadingInterpolation(transit.getHeading())
                .addPath(new BezierLine(transit, park))
                .setConstantHeadingInterpolation(park.getHeading())
                .build();
    }

    @Override
    public void start() {
        follower.followPath(toNorthShot, true);
        state = State.NORTH_SHOT;
    }

    @Override
    public void loop() {
        follower.update();

        if (follower.isBusy()) return;

        switch (state) {
            case NORTH_SHOT:
                follower.followPath(toFlower, true);
                state = State.FLOWER;
                break;

            case FLOWER:
                follower.followPath(toSouthShot, true);
                state = State.SOUTH_SHOT;
                break;

            case SOUTH_SHOT:
                follower.followPath(toPark, false);
                state = State.PARK;
                break;

            case PARK:
                state = State.DONE;
                break;

            case DONE:
                break;
        }
    }

    @Override
    public void stop() {
        if (follower != null) follower.breakFollowing();
    }
}