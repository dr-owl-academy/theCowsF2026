package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@Autonomous(name = "LastDitchBlue", group = "Autonomous")
public class LastDitchBlue extends LinearOpMode {

    private DcMotor leftFront, rightFront, leftBack, rightBack;

    // TODO: Link these to your actual odometry encoder motors or tracking class
    // private DcMotor odoParallel, odoPerpendicular;

    // Conversion factor for your odometry pods (ticks per inch)
    static final double ODO_TICKS_PER_INCH = 2000.0; // Update to match your pods (e.g., GoBILDA or REV pods)

    @Override
    public void runOpMode() {
        leftFront = hardwareMap.get(DcMotor.class, "leftFront");
        rightFront = hardwareMap.get(DcMotor.class, "rightFront");
        leftBack = hardwareMap.get(DcMotor.class, "leftBack");
        rightBack = hardwareMap.get(DcMotor.class, "rightBack");

        rightFront.setDirection(DcMotorSimple.Direction.REVERSE);
        rightBack.setDirection(DcMotorSimple.Direction.REVERSE);

        leftFront.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightFront.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        leftBack.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightBack.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        telemetry.addData("Status", "Odometry Initialized. Ready.");
        telemetry.update();

        waitForStart();

        if (opModeIsActive()) {
            double targetX = 131.19;
            double targetY = 23.33;

            // Drive loop using live odometry feedback
            while (opModeIsActive()) {
                double currentX = getOdometryX();
                double currentY = getOdometryY();

                double errorX = targetX - currentX;
                double errorY = targetY - currentY;
                double distance = Math.hypot(errorX, errorY);

                // Stop when within 0.5 inches of the target
                if (distance < 0.5) {
                    break;
                }

                // Simple proportional power scaling based on remaining distance
                double power = Math.min(0.5, distance * 0.1);
                power = Math.max(power, 0.15); // Minimum power to overcome friction

                // Calculate direction angle to target
                double angle = Math.atan2(errorY, errorX);

                // Mecanum wheel power mixing
                double lfPower = power * (Math.sin(angle) + Math.cos(angle));
                double rfPower = power * (Math.sin(angle) - Math.cos(angle));
                double lbPower = power * (Math.sin(angle) - Math.cos(angle));
                double rbPower = power * (Math.sin(angle) + Math.cos(angle));

                leftFront.setPower(lfPower);
                rightFront.setPower(rfPower);
                leftBack.setPower(lbPower);
                rightBack.setPower(rbPower);

                telemetry.addData("Current X", currentX);
                telemetry.addData("Current Y", currentY);
                telemetry.addData("Distance to Target", distance);
                telemetry.update();
            }

            // Stop all motors upon arrival
            setMotorPowers(0, 0, 0, 0);
        }
    }

    // Replace these methods with how you currently read your odometry encoder ports/values
    private double getOdometryX() {
        // Example: return odoPerpendicular.getCurrentPosition() / ODO_TICKS_PER_INCH + 130.91;
        return 130.91; // Stub starting X
    }

    private double getOdometryY() {
        // Example: return odoParallel.getCurrentPosition() / ODO_TICKS_PER_INCH + 8.52;
        return 8.52; // Stub starting Y
    }

    private void setMotorPowers(double lf, double rf, double lb, double rb) {
        leftFront.setPower(lf);
        rightFront.setPower(rf);
        leftBack.setPower(lb);
        rightBack.setPower(rb);
    }
}