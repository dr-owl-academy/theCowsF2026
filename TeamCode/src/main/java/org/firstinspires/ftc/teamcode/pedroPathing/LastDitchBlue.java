package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@Autonomous(name = "Simple Park Auton", group = "Autonomous")
public class LastDitchBlue extends LinearOpMode {

    private DcMotor leftFront, rightFront, leftBack, rightBack;
    static final double TICKS_PER_INCH = 45.3;

    @Override
    public void runOpMode() {
        leftFront = hardwareMap.get(DcMotor.class, "leftFront");
        rightFront = hardwareMap.get(DcMotor.class, "rightFront");
        leftBack = hardwareMap.get(DcMotor.class, "leftBack");
        rightBack = hardwareMap.get(DcMotor.class, "rightBack");

        rightFront.setDirection(DcMotorSimple.Direction.REVERSE);
        rightBack.setDirection(DcMotorSimple.Direction.REVERSE);

        resetEncoders();

        telemetry.addData("Status", "Ready to Park");
        telemetry.update();

        waitForStart();

        if (opModeIsActive()) {
            // Calculate diagonal vector ticks (Delta X = 41.61, Delta Y = -89.09)
            double deltaX = 41.61;
            double deltaY = -89.09;

            int lfTicks = (int) ((deltaY + deltaX) * TICKS_PER_INCH);
            int rfTicks = (int) ((deltaY - deltaX) * TICKS_PER_INCH);
            int lbTicks = (int) ((deltaY - deltaX) * TICKS_PER_INCH);
            int rbTicks = (int) ((deltaY + deltaX) * TICKS_PER_INCH);

            // Set targets
            leftFront.setTargetPosition(leftFront.getCurrentPosition() + lfTicks);
            rightFront.setTargetPosition(rightFront.getCurrentPosition() + rfTicks);
            leftBack.setTargetPosition(leftBack.getCurrentPosition() + lbTicks);
            rightBack.setTargetPosition(rightBack.getCurrentPosition() + rbTicks);

            // Run to position
            setRunToPosition(0.5);

            // Wait until the robot finishes moving
            while (opModeIsActive() && leftFront.isBusy() && rightFront.isBusy()) {
                telemetry.addData("Status", "Driving to park...");
                telemetry.update();
            }

            // Stop motors
            stopMotors();
        }
    }

    private void setRunToPosition(double speed) {
        leftFront.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        rightFront.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        leftBack.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        rightBack.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        leftFront.setPower(speed);
        rightFront.setPower(speed);
        leftBack.setPower(speed);
        rightBack.setPower(speed);
    }

    private void stopMotors() {
        leftFront.setPower(0);
        rightFront.setPower(0);
        leftBack.setPower(0);
        rightBack.setPower(0);
    }

    private void resetEncoders() {
        leftFront.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightFront.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        leftBack.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightBack.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
    }
}