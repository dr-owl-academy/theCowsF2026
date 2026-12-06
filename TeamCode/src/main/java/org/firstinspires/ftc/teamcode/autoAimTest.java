
package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@TeleOp(name = "Auto Aim Test")
public class autoAimTest extends OpMode {

    // =====================================
    // PEDRO PATHING
    // =====================================

    private Follower follower;

    private final double START_X = 48.0;
    private final double START_Y = 9.0;
    private final double START_HEADING = 90.0;

    // =====================================
    // BLUE GOAL COORDINATES
    // =====================================

    private final double GOAL_X = 84.0;
    private final double GOAL_Y = 72.0;

    // =====================================
    // SHOOTER MOTORS
    // =====================================

    private DcMotor pollenShooter;
    private DcMotor nectarShooter;
    private DcMotor transfer;

    private double shooterPower = 0.0;

    private final double SHOOTER_INCREMENT = 0.05;

    private boolean previousDpadUp = false;
    private boolean previousDpadDown = false;

    // =====================================
    // TURRET
    // =====================================

    private Servo turretTurner;

    private final double TURRET_CENTER = 0.5;

    private final double TURRET_UNITS_PER_DEGREE = 0.0031;

    private final double MAX_TURRET_ANGLE = 45.0;

    private final double TURRET_INCREMENT = 0.0031;

    // Reverse if turret moves in the wrong direction.
    private final double TURRET_DIRECTION = 1.0;

    private double turretPosition = TURRET_CENTER;

    // =====================================
    // AUTO AIM
    // =====================================

    private boolean autoAimEnabled = false;
    private boolean previousA = false;

    // =====================================
    // ROBOT ROTATION
    // =====================================

    private final double AUTO_TURN_KP = 0.004;

    private final double AUTO_TURN_MAX_POWER = 0.12;

    private final double AUTO_TURN_MIN_POWER = 0.035;

    private final double AUTO_TURN_DEADBAND = 2.5;

    // Flip to -1 if robot turns away from the goal.
    private final double AUTO_TURN_DIRECTION = 1.0;

    // =====================================
    // INITIALIZATION
    // =====================================

    @Override
    public void init() {

        telemetry.setMsTransmissionInterval(50);

        // =====================================
        // PEDRO PATHING
        // =====================================

        follower = Constants.createFollower(hardwareMap);

        follower.setPose(new Pose(
                START_X,
                START_Y,
                Math.toRadians(START_HEADING)
        ));

        // =====================================
        // SHOOTERS
        // =====================================

        pollenShooter = hardwareMap.get(
                DcMotor.class, "pollenShooter"
        );

        nectarShooter = hardwareMap.get(
                DcMotor.class, "nectarShooter"
        );

        transfer = hardwareMap.get(
                DcMotor.class, "transfer"
        );

        // Reverse both flywheels and transfer.
        pollenShooter.setDirection(
                DcMotorSimple.Direction.REVERSE
        );

        nectarShooter.setDirection(
                DcMotorSimple.Direction.REVERSE
        );

        transfer.setDirection(
                DcMotorSimple.Direction.REVERSE
        );

        pollenShooter.setPower(0);
        nectarShooter.setPower(0);
        transfer.setPower(0);

        // =====================================
        // TURRET
        // =====================================

        turretTurner = hardwareMap.get(
                Servo.class, "turretTurner"
        );

        turretPosition = TURRET_CENTER;

        turretTurner.setPosition(TURRET_CENTER);

        // =====================================
        // TELEMETRY
        // =====================================

        telemetry.addLine("AUTO AIM TEST READY");

        telemetry.addLine("Gamepad 2 A: Toggle Auto Aim");
        telemetry.addLine("Gamepad 2 B: Robot Rotation");
        telemetry.addLine("Gamepad 2 D-pad: Shooter Speed");
        telemetry.addLine("Gamepad 2 Triggers: Transfer");
        telemetry.addLine("Gamepad 2 Bumpers: Manual Turret");

        telemetry.addLine("Gamepad 1: Drive");

        telemetry.update();
    }

    // =====================================
    // START
    // =====================================

    @Override
    public void start() {

        // FALSE = FLOAT / COAST MODE
        follower.startTeleopDrive(false);

        follower.update();
    }

    // =====================================
    // MAIN LOOP
    // =====================================

    @Override
    public void loop() {

        // =====================================
        // AUTO AIM TOGGLE
        // =====================================

        if (gamepad2.a && !previousA) {
            autoAimEnabled = !autoAimEnabled;
        }

        // =====================================
        // SHOOTER SPEED
        // =====================================

        if (gamepad2.dpad_up && !previousDpadUp) {

            shooterPower += SHOOTER_INCREMENT;
        }

        if (gamepad2.dpad_down && !previousDpadDown) {

            shooterPower -= SHOOTER_INCREMENT;
        }

        shooterPower = Math.max(
                0.0,
                Math.min(1.0, shooterPower)
        );

        // Both shooters run at the selected speed.
        pollenShooter.setPower(shooterPower);
        nectarShooter.setPower(shooterPower);

        // =====================================
        // TRANSFER
        // =====================================

        if (gamepad2.right_trigger > 0.1) {

            transfer.setPower(1.0);

        } else if (gamepad2.left_trigger > 0.1) {

            transfer.setPower(-1.0);

        } else {

            transfer.setPower(0);
        }

        // =====================================
        // GET PEDRO LOCATION
        // =====================================

        Pose robotPose = follower.getPose();

        double robotX = robotPose.getX();
        double robotY = robotPose.getY();

        double robotHeading = robotPose.getHeading();

        double headingDegrees =
                Math.toDegrees(robotHeading);

        // =====================================
        // GOAL CALCULATION
        // =====================================

        double dx = GOAL_X - robotX;
        double dy = GOAL_Y - robotY;

        double distance = Math.hypot(dx, dy);

        // Direction from robot to goal.
        double targetBearing = Math.atan2(dy, dx);

        double targetBearingDegrees =
                Math.toDegrees(targetBearing);

        // Relative angle between robot and goal.
        double angleError = targetBearing - robotHeading;

        // Normalize angle.
        angleError = Math.atan2(
                Math.sin(angleError),
                Math.cos(angleError)
        );

        double angleErrorDegrees =
                Math.toDegrees(angleError);

        // =====================================
        // TURRET CALCULATION
        // =====================================

        double requestedTurretAngle =
                angleErrorDegrees * TURRET_DIRECTION;

        // Limit turret to +/- 45 degrees.
        double limitedTurretAngle = Math.max(
                -MAX_TURRET_ANGLE,
                Math.min(MAX_TURRET_ANGLE, requestedTurretAngle)
        );

        double targetTurretPosition =
                TURRET_CENTER
                        + limitedTurretAngle * TURRET_UNITS_PER_DEGREE;

        double actualTurretAngle =
                limitedTurretAngle * TURRET_DIRECTION;

        // Servo limits.
        double minimumServo =
                TURRET_CENTER
                        - MAX_TURRET_ANGLE * TURRET_UNITS_PER_DEGREE;

        double maximumServo =
                TURRET_CENTER
                        + MAX_TURRET_ANGLE * TURRET_UNITS_PER_DEGREE;

        targetTurretPosition = Math.max(
                minimumServo,
                Math.min(maximumServo, targetTurretPosition)
        );

        // =====================================
        // REMAINING ROBOT ANGLE
        // =====================================

        double remainingAngle =
                angleErrorDegrees - actualTurretAngle;

        // =====================================
        // AUTOMATIC ROBOT ROTATION
        // =====================================

        double autoTurnPower = 0;

        if (autoAimEnabled &&
                gamepad2.b &&
                Math.abs(remainingAngle) > AUTO_TURN_DEADBAND) {

            autoTurnPower =
                    remainingAngle
                            * AUTO_TURN_KP
                            * AUTO_TURN_DIRECTION;

            autoTurnPower = Math.max(
                    -AUTO_TURN_MAX_POWER,
                    Math.min(AUTO_TURN_MAX_POWER, autoTurnPower)
            );

            if (Math.abs(autoTurnPower) < AUTO_TURN_MIN_POWER) {

                autoTurnPower =
                        Math.signum(autoTurnPower)
                                * AUTO_TURN_MIN_POWER;
            }
        }

        // =====================================
        // TURRET CONTROL
        // =====================================

        if (autoAimEnabled) {

            turretPosition = targetTurretPosition;

        } else {

            // Manual turret.
            if (gamepad2.right_bumper) {
                turretPosition -= TURRET_INCREMENT;
            }

            if (gamepad2.left_bumper) {
                turretPosition += TURRET_INCREMENT;
            }
        }

        turretPosition = Math.max(
                minimumServo,
                Math.min(maximumServo, turretPosition)
        );

        turretTurner.setPosition(turretPosition);

        // =====================================
        // PEDRO TELEOP DRIVE
        // =====================================

        double forward = -gamepad1.left_stick_y / 2.5;

        double strafe = -gamepad1.left_stick_x / 2.5;

        double manualRotate =
                -gamepad1.right_stick_x / 2.5;

        double turn = manualRotate;

        // Auto rotation overrides manual rotation
        // only when the driver releases the right stick.

        if (autoAimEnabled &&
                gamepad2.b &&
                Math.abs(gamepad1.right_stick_x) < 0.1) {

            turn = autoTurnPower;
        }

        // Pedro controls the four drive motors.
        // TRUE = ROBOT-CENTRIC DRIVE.
        follower.setTeleOpDrive(
                forward,
                strafe,
                turn,
                true
        );

        // Update drivetrain and Pinpoint localization.
        follower.update();

        // Get the newest location after updating.
        robotPose = follower.getPose();

        robotX = robotPose.getX();
        robotY = robotPose.getY();

        headingDegrees =
                Math.toDegrees(robotPose.getHeading());

        // =====================================
        // TELEMETRY: LOCALIZATION
        // =====================================

        telemetry.addLine("========== LOCALIZATION ==========");

        telemetry.addData("Robot X", "%.2f", robotX);
        telemetry.addData("Robot Y", "%.2f", robotY);

        telemetry.addData(
                "Heading",
                "%.2f degrees",
                headingDegrees
        );

        // =====================================
        // TELEMETRY: GOAL
        // =====================================

        telemetry.addLine("========== GOAL ==========");

        telemetry.addData("Goal X", "%.2f", GOAL_X);
        telemetry.addData("Goal Y", "%.2f", GOAL_Y);

        telemetry.addData("Distance", "%.2f", distance);

        telemetry.addData(
                "Target Bearing",
                "%.2f degrees",
                targetBearingDegrees
        );

        // =====================================
        // TELEMETRY: AUTO AIM
        // =====================================

        telemetry.addLine("========== AUTO AIM ==========");

        telemetry.addData(
                "Auto Aim",
                autoAimEnabled ? "ENABLED" : "DISABLED"
        );

        telemetry.addData(
                "Angle Error",
                "%.2f degrees",
                angleErrorDegrees
        );

        telemetry.addData(
                "Requested Turret Angle",
                "%.2f",
                requestedTurretAngle
        );

        telemetry.addData(
                "Actual Turret Angle",
                "%.2f",
                actualTurretAngle
        );

        telemetry.addData(
                "Remaining Angle",
                "%.2f",
                remainingAngle
        );

        telemetry.addData(
                "Turret Position",
                "%.4f",
                turretPosition
        );

        // =====================================
        // TELEMETRY: ROBOT ROTATION
        // =====================================

        telemetry.addLine("========== ROBOT ROTATION ==========");

        telemetry.addData(
                "Auto Rotation",
                autoAimEnabled && gamepad2.b
                        ? "ENABLED" : "DISABLED"
        );

        telemetry.addData(
                "Auto Turn Power",
                "%.3f",
                autoTurnPower
        );

        telemetry.addData(
                "Manual Turn",
                "%.3f",
                manualRotate
        );

        // =====================================
        // TELEMETRY: SHOOTERS
        // =====================================

        telemetry.addLine("========== SHOOTERS ==========");

        telemetry.addData(
                "Shooter Speed",
                "%.2f",
                shooterPower
        );

        telemetry.addData(
                "Pollen Shooter",
                "%.2f",
                pollenShooter.getPower()
        );

        telemetry.addData(
                "Nectar Shooter",
                "%.2f",
                nectarShooter.getPower()
        );

        // =====================================
        // TELEMETRY: TRANSFER
        // =====================================

        telemetry.addLine("========== TRANSFER ==========");

        telemetry.addData(
                "Transfer Power",
                "%.2f",
                transfer.getPower()
        );

        // =====================================
        // SAVE BUTTON STATES
        // =====================================

        previousA = gamepad2.a;

        previousDpadUp = gamepad2.dpad_up;
        previousDpadDown = gamepad2.dpad_down;

        telemetry.update();
    }

    // =====================================
    // STOP
    // =====================================

    @Override
    public void stop() {

        follower.setTeleOpDrive(0, 0, 0, true);
        follower.update();

        if (pollenShooter != null) {
            pollenShooter.setPower(0);
        }

        if (nectarShooter != null) {
            nectarShooter.setPower(0);
        }

        if (transfer != null) {
            transfer.setPower(0);
        }
    }
}
