package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous(name = "red auton - timed")
public class rushedauton extends LinearOpMode {

    private DcMotor leftFront, rightFront, leftBack, rightBack;
    private ElapsedTime runtime = new ElapsedTime();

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

        // 3. Set BRAKE mode so the robot stops immediately when power cuts
        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        telemetry.addLine("Ready - Timed Mode");
        telemetry.update();

        waitForStart();

        if (opModeIsActive()) {
            // Drive forward at 0.4 power for 0.25 seconds.
            // Change 0.25 to a higher number (e.g., 1.2) to reach 24 inches.
            driveTime(4.75, 0.15);
        }
    }

    private void driveTime(double seconds, double power) {
        runtime.reset();

        // Run motors while the timer is less than the requested seconds
        while (opModeIsActive() && runtime.seconds() < seconds) {
            leftFront.setPower(power);
            rightFront.setPower(power);
            leftBack.setPower(power);
            rightBack.setPower(power);

            telemetry.addData("Elapsed Time (s)", runtime.seconds());
            telemetry.update();
        }

        // Stop all motors
        leftFront.setPower(0);
        rightFront.setPower(0);
        leftBack.setPower(0);
        rightBack.setPower(0);
    }
}