package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Autonomous(name = "red auton")
public class rushedautonpath extends OpMode {

    private DcMotor testMotor;

    // Finite state machine states.
    private enum AutoState {
        DRIVETOFIRSTPOINT,
        WAIT_FOR_PATH,
        DRIVE_TO_FINAL,
        WAIT_FOR_PATH2,
        COMPLETE
    }

    private Follower follower;

    //use PathChain for each path segment
    private PathChain firstpatht;
    private PathChain secondpath;



    // Starting FSM state.
    private AutoState autoState = AutoState.DRIVETOFIRSTPOINT;




    @Override
    public void init() {



        follower = Constants.createFollower(hardwareMap);

        follower.setStartingPose(new Pose(48,9));

        // Reduced power for initial testing.
        follower.setMaxPower(0.5);

        buildPath();

        telemetry.addLine("Autonomous ready");
        telemetry.update();
    }

    @Override
    public void loop() {

        // Pedro must update every loop.
        follower.update();

        // Update the autonomous FSM.
        autonomousPathUpdate();

        Pose currentPose = follower.getPose();

        telemetry.addData("X", currentPose.getX());

        telemetry.addData("Y", currentPose.getY());

        telemetry.addData("Heading", Math.toDegrees(currentPose.getHeading()));

        telemetry.addData("State", autoState);

        if (autoState == AutoState.COMPLETE) {

            telemetry.addLine("Autonomous complete");
        }

        telemetry.update();
    }


    @Override
    public void stop() {
    }

    // Builds all PathChains used by this autonomous.
    private void buildPath() {

        firstpatht = follower.pathBuilder()
                .addPath(new BezierLine(new Pose(48,9), new Pose(16.55,55.32)))
                .setConstantHeadingInterpolation(Math.toRadians(90))
                .build();
        secondpath = follower.pathBuilder()
                .addPath(new BezierLine(new Pose(16.55,55.32),new Pose(10,96.93)))
                .setLinearHeadingInterpolation(Math.toRadians(90), Math.toRadians(180))
                .build();




    }

    // Updates the autonomous finite state machine.
    private void autonomousPathUpdate() {

        switch (autoState) {

            case DRIVETOFIRSTPOINT:
                // Turn in place from 90 degrees to 0 degrees.
                follower.followPath(firstpatht,true);

                break;

            case WAIT_FOR_PATH:
                // Wait for the turn to finish.
                if (!follower.isBusy()) {
                    autoState = AutoState.DRIVE_TO_FINAL;
                }
                break;

            case DRIVE_TO_FINAL:
                /* Start driving to the target.
                 * true tells Pedro to hold the final pose.
                 */
                follower.followPath(secondpath, true);
                testMotor.setPower(1);
                autoState = AutoState.WAIT_FOR_PATH2;
                break;

            case WAIT_FOR_PATH2:
                // Wait for the driving path to finish.
                if (!follower.isBusy()) {
                    autoState = AutoState.COMPLETE;

                }
                break;



            case COMPLETE:
                break;
        }
    }
}

