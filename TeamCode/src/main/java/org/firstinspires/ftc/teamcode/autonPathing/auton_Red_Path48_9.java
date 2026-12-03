
package org.firstinspires.ftc.teamcode.autonPathing;

import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;


import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;


import com.pedropathing.follower.Follower;


import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

import java.util.List;

@Autonomous(name = "RedPath48_9")
public class auton_Red_Path48_9 extends OpMode {


    private Limelight3A limelight;


    private static final int CLASSIFIER_PIPELINE = 0;

    private enum HiveDirection {
        TOWARD,
        AWAY,
        UNKNOWN
    }

    private enum AutoState {
        START,
        SHOOT1,
        WAIT_FOR_SHOOT1,
        DRIVE_TO_CORNER_INTAKE,
        WAIT_FOR_PATH,
        DETECT,
        DRIVE_TO_SHOT2,
        WAIT_FOR_PATH2,
        SHOOT2,
        WAIT_FOR_SHOOT2,
        DRIVE_TO_INTAKE2,
        WAIT_FOR_PATH3,
        INTAKE2,
        WAIT_FOR_INTAKE2,
        DETECT2,
        DRIVE_TO_SHOOT3,
        WAIT_FOR_SHOOT3,
        DRIVE_TO_FINAL,
        WAIT_FOR_PATH6,
        COMPLETE
    }
    private Follower follower;
    private PathChain driveToCornerIntake1;
    private PathChain driveToCornerIntake2;
    private PathChain driveToCornerIntake3;
    private PathChain driveToShotToward1;
    private PathChain driveToShotAway1;

    private AutoState state = AutoState.START;

    private String detectedClass = "NONE";
    private double confidence = 0;

    private int detectedTip = -1;

    @Override
    public void init() {

        follower = Constants.createFollower(hardwareMap);

        limelight = hardwareMap.get(Limelight3A.class, "limelight");

        limelight.pipelineSwitch(CLASSIFIER_PIPELINE);

        telemetry.addLine("RedPath48_9 Initialized");
        telemetry.update();
    }

    @Override
    public void start() {

        limelight.start();

        state = AutoState.START;
    }

    @Override
    public void loop() {

        follower.update();

        autonomousPathUpdate();

        telemetry.addData("State", state);
        telemetry.addData("Path", follower.getCurrentPath());
        telemetry.addData("Detected Class", detectedClass);
        telemetry.addData("Confidence", confidence);
        telemetry.addData("Detected Tip", detectedTip);

        telemetry.update();
    }
    private void buildPath() {
        driveToCornerIntake1 = follower.pathBuilder()
                .addPath(new BezierLine(new Pose(48, 9),new Pose(48,15)))
                .setLinearHeadingInterpolation(Math.toRadians(90),Math.toRadians(180))
                .build();
        driveToCornerIntake1 = follower.pathBuilder()
                .addPath(new BezierLine(new Pose(48, 15),new Pose(48,9)))
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .build();
        driveToCornerIntake1 = follower.pathBuilder()
                .addPath(new BezierLine(new Pose(48, 9),new Pose(10,10)))
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .build();
        driveToShotToward1 = follower.pathBuilder()
                .addPath(new BezierLine(new Pose(10, 10),new Pose(60,24)))
                .setLinearHeadingInterpolation(Math.toRadians(180),Math.toRadians(90))
                .build();
        driveToShotAway1 = follower.pathBuilder()
                .addPath(new BezierLine(new Pose(10, 10),new Pose(32,126)))
                .setLinearHeadingInterpolation(Math.toRadians(180),Math.toRadians(270))
                .build();




    }
    private void saveDetection() {

        HiveDirection direction = detectHive();

        if (direction == HiveDirection.TOWARD) {
            detectedTip = 0;
        }
        else if (direction == HiveDirection.AWAY) {
            detectedTip = 1;
        }
        else {
            detectedTip = -1;
        }
    }

    private void autonomousPathUpdate() {

        switch (state) {

            case START:
                state = AutoState.SHOOT1;
                break;

            case SHOOT1:
                state = AutoState.WAIT_FOR_SHOOT1;
                break;

            case WAIT_FOR_SHOOT1:
                if (!follower.isBusy()) {
                    state = AutoState.DRIVE_TO_CORNER_INTAKE;
                }
                break;

            case DRIVE_TO_CORNER_INTAKE:
                state = AutoState.WAIT_FOR_PATH;
                follower.followPath(driveToCornerIntake1,true);
                if (!follower.isBusy()) {
                    follower.followPath(driveToCornerIntake2,true);
                    if (!follower.isBusy()){
                        follower.setMaxPower(0.25);
                        follower.followPath(driveToCornerIntake3, true);
                    }
                }

                break;

            case WAIT_FOR_PATH:
                if (!follower.isBusy()) {
                    state = AutoState.DETECT;
                }
                break;

            case DETECT:
                saveDetection();
                state = AutoState.DRIVE_TO_SHOT2;
                break;

            case DRIVE_TO_SHOT2:
                if (detectedTip == 1){
                    follower.followPath(driveToShotToward1, true);

                } else if (detectedTip == 0) {
                    follower.followPath(driveToShotAway1, true);
                    
                }
                else {
                    follower.followPath(driveToShotToward1, true);
                }

                state = AutoState.WAIT_FOR_PATH2;
                break;

            case WAIT_FOR_PATH2:
                if (!follower.isBusy()) {
                    state = AutoState.SHOOT2;
                }
                break;

            case SHOOT2:
                state = AutoState.WAIT_FOR_SHOOT2;
                break;

            case WAIT_FOR_SHOOT2:
                if (!follower.isBusy()) {
                    state = AutoState.DRIVE_TO_INTAKE2;
                }
                break;

            case DRIVE_TO_INTAKE2:
                state = AutoState.WAIT_FOR_PATH3;
                break;

            case WAIT_FOR_PATH3:
                if (!follower.isBusy()) {
                    state = AutoState.INTAKE2;
                }
                break;

            case INTAKE2:
                state = AutoState.WAIT_FOR_INTAKE2;
                break;

            case WAIT_FOR_INTAKE2:
                state = AutoState.DETECT2;
                break;

            case DETECT2:
                saveDetection();
                state = AutoState.DRIVE_TO_SHOOT3;
                break;

            case DRIVE_TO_SHOOT3:
                state = AutoState.WAIT_FOR_SHOOT3;
                break;

            case WAIT_FOR_SHOOT3:
                if (!follower.isBusy()) {
                    state = AutoState.DRIVE_TO_FINAL;
                }
                break;

            case DRIVE_TO_FINAL:
                state = AutoState.WAIT_FOR_PATH6;
                break;

            case WAIT_FOR_PATH6:
                if (!follower.isBusy()) {
                    state = AutoState.COMPLETE;
                }
                break;

            case COMPLETE:
                break;
        }
    }

    // SAVE LIMELIGHT DETECTION



    // LIMELIGHT CLASSIFIER

    private HiveDirection detectHive() {

        LLResult result = limelight.getLatestResult();

        if (result == null || !result.isValid()) {
            detectedClass = "NO VALID RESULT";
            return HiveDirection.UNKNOWN;
        }

        List<LLResultTypes.ClassifierResult> results =
                result.getClassifierResults();

        if (results == null || results.isEmpty()) {
            detectedClass = "NO CLASSIFICATION";
            return HiveDirection.UNKNOWN;
        }

        LLResultTypes.ClassifierResult classification = results.get(0);

        detectedClass = classification.getClassName();
        confidence = classification.getConfidence();

        if (detectedClass.equalsIgnoreCase("TOWARD")) {
            return HiveDirection.TOWARD;
        }

        if (detectedClass.equalsIgnoreCase("AWAY")) {
            return HiveDirection.AWAY;
        }

        return HiveDirection.UNKNOWN;
    }

    @Override
    public void stop() {

        if (limelight != null) {
            limelight.stop();
        }
    }
}
