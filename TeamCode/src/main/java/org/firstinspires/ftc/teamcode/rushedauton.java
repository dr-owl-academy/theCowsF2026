package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@Autonomous(name = "red auton - encoders only")
public class rushedauton extends LinearOpMode {

    private DcMotor frontLeft, frontRight, backLeft, backRight;

    // --- ENCODER MATH CONSTANTS ---
    // Change TICKS_PER_REV if using different motors (e.g., 537.7 for 312 RPM goBILDA)
    // Change WHEEL_DIAMETER if using different wheel sizes (e.g., 3.78 inches for 96mm wheels)
    static final double TICKS_PER_REV = 537.7;
    static final double WHEEL_DIAMETER = 3.78;
    static final double TICKS_PER_INCH = TICKS_PER_REV / (WHEEL_DIAMETER * Math.PI);

    @Override
    public void runOpMode() {
        // 1. Initialize motors (update names in quotes if your config uses different names)
        frontLeft  = hardwareMap.get(DcMotor.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotor.class, "frontRight");
        backLeft   = hardwareMap.get(DcMotor.class, "backLeft");
        backRight  = hardwareMap.get(DcMotor.class, "backRight");

        // 2. Reverse left-side motors so positive power moves forward
        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);

        // 3. Brake when stopped so the robot holds its position
        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        telemetry.addLine("Ready - Encoders calibrated");
        telemetry.update();

        waitForStart();

        if (opModeIsActive()) {
            // Change the first number below to whatever exact distance in inches you want!
            driveInches(18.0, 0.4);
        }
    }

    private void driveInches(double inches, double speed) {
        // Automatically converts your desired inches into correct encoder ticks
        int targetTicks = (int) Math.round(inches * TICKS_PER_INCH);

        // Reset encoders to 0
        frontLeft.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        frontRight.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        backLeft.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        backRight.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        // Set target distance
        frontLeft.setTargetPosition(targetTicks);
        frontRight.setTargetPosition(targetTicks);
        backLeft.setTargetPosition(targetTicks);
        backRight.setTargetPosition(targetTicks);

        // Switch to RUN_TO_POSITION
        frontLeft.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        frontRight.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        backLeft.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        backRight.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        // Apply motor power (kept at 0.4 for controlled, safe movement)
        frontLeft.setPower(speed);
        frontRight.setPower(speed);
        backLeft.setPower(speed);
        backRight.setPower(speed);

        // Wait until all motors reach the target
        while (opModeIsActive() && frontLeft.isBusy() && frontRight.isBusy()) {
            telemetry.addData("Target Inches", inches);
            telemetry.addData("Target Ticks", targetTicks);
            telemetry.addData("Current Ticks", frontLeft.getCurrentPosition());
            telemetry.update();
        }

        // Stop motors
        frontLeft.setPower(0);
        frontRight.setPower(0);
        backLeft.setPower(0);
        backRight.setPower(0);
    }
}