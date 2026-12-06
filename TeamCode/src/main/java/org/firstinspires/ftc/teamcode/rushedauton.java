package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@Autonomous(name = "red auton - encoders only")
public class rushedauton extends LinearOpMode {

    private DcMotor leftFront, rightFront, leftBack, rightBack;

    // --- ENCODER MATH CONSTANTS ---
    // 537.7 ticks/rev = goBILDA 312 RPM (19.2:1) motor
    // 3.78 inches = 96mm wheel diameter
    static final double TICKS_PER_REV = 537.7;
    static final double WHEEL_DIAMETER = 3.78;
    static final double TICKS_PER_INCH = TICKS_PER_REV / (WHEEL_DIAMETER * Math.PI);

    @Override
    public void runOpMode() {
        // 1. Initialize motors using your exact config names
        leftFront  = hardwareMap.get(DcMotor.class, "leftFront");
        rightFront = hardwareMap.get(DcMotor.class, "rightFront");
        leftBack   = hardwareMap.get(DcMotor.class, "leftBack");
        rightBack  = hardwareMap.get(DcMotor.class, "rightBack");

        // 2. Reverse left-side motors so positive power moves forward
        leftFront.setDirection(DcMotorSimple.Direction.REVERSE);
        leftBack.setDirection(DcMotorSimple.Direction.REVERSE);

        // 3. Brake when stopped so the robot holds its position
        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        telemetry.addLine("Ready - Press Play to drive 24 inches");
        telemetry.update();

        waitForStart();

        if (opModeIsActive()) {
            driveInches(24.0, 0.4);
        }
    }

    private void driveInches(double inches, double speed) {
        int targetTicks = (int) Math.round(inches * TICKS_PER_INCH);

        // Reset encoders to 0
        leftFront.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightFront.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        leftBack.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightBack.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        // Set target distance
        leftFront.setTargetPosition(targetTicks);
        rightFront.setTargetPosition(targetTicks);
        leftBack.setTargetPosition(targetTicks);
        rightBack.setTargetPosition(targetTicks);

        // Switch to RUN_TO_POSITION
        leftFront.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        rightFront.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        leftBack.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        rightBack.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        // Apply motor power
        leftFront.setPower(speed);
        rightFront.setPower(speed);
        leftBack.setPower(speed);
        rightBack.setPower(speed);

        // Wait until the motors reach the target
        while (opModeIsActive() && leftFront.isBusy() && rightFront.isBusy()) {
            telemetry.addData("Target Ticks", targetTicks);
            telemetry.addData("LF / RF", leftFront.getCurrentPosition() + " / " + rightFront.getCurrentPosition());
            telemetry.addData("LB / RB", leftBack.getCurrentPosition() + " / " + rightBack.getCurrentPosition());
            telemetry.update();
        }

        // Stop motors
        leftFront.setPower(0);
        rightFront.setPower(0);
        leftBack.setPower(0);
        rightBack.setPower(0);
    }
}