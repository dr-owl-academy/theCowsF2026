
package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@TeleOp(name = "felix teleop")
public class teleopTesting extends OpMode {

    // =====================================
    // PEDRO PATHING
    // =====================================

    private Follower follower;

    // MUST match the robot's actual starting position.
    private final double START_X = 48.0;
    private final double START_Y = 9.0;
    private final double START_HEADING = 90.0;

    private long lastLoopTime = 0;

    // =====================================
    // BLUE GOAL COORDINATES
    // =====================================

    // These are your ORIGINAL coordinates.
    // They have NOT been verified against the field.
    // Replace with the actual center of the Blue Goal.

    private final double BLUE_GOAL_X = 84.0;
    private final double BLUE_GOAL_Y = 72.0;

    // =====================================
    // DRIVE MOTORS
    // =====================================

    private DcMotor leftFront;
    private DcMotor rightFront;
    private DcMotor leftBack;
    private DcMotor rightBack;

    // =====================================
    // MECHANISM MOTORS
    // =====================================

    private DcMotor pollenShooter;
    private DcMotor nectarShooter;

    private DcMotor intake;
    private DcMotor transfer;

    // =====================================
    // SERVOS
    // =====================================

    private Servo leftIntakeS;
    private Servo rightIntakeS;

    private Servo turretTurner;
    private Servo pollenHood;
    private Servo nectarHood;

    // =====================================
    // BUTTON TRACKING
    // =====================================

    private final Gamepad previousGamepad1 = new Gamepad();
    private final Gamepad previousGamepad2 = new Gamepad();

    // =====================================
    // SLAPDOWN
    // =====================================

    private final double SLAPDOWN_UP = 1.7;
    private final double SLAPDOWN_DOWN = 0.67;

    private double slapdownPosition = SLAPDOWN_UP;

    // =====================================
    // HOODS
    // =====================================

    private double pollenHoodPosition = 0.5;
    private double nectarHoodPosition = 0.5;

    private final double HOOD_INCREMENT = 0.005;

    // =====================================
    // TURRET CONFIGURATION
    // =====================================

    private double turretPosition = 0.5;

    private final double TURRET_CENTER = 0.5;

    private final double TURRET_INCREMENT = 0.0031;

    private final double TURRET_UNITS_PER_DEGREE = 0.0031;

    // Maximum physical turret rotation.
    private final double MAX_TURRET_ANGLE = 45.0;

    // Reverse this if the turret moves in the wrong direction.
    private final double TURRET_SERVO_DIRECTION = 1.0;

    // Angle between the robot's forward direction and
    // the turret's center direction.
    private final double TURRET_ANGLE_OFFSET_DEGREES = 0.0;

    // Servo soft limits.
    private final double MIN_TURRET_SERVO =
            TURRET_CENTER - MAX_TURRET_ANGLE * TURRET_UNITS_PER_DEGREE;

    private final double MAX_TURRET_SERVO =
            TURRET_CENTER + MAX_TURRET_ANGLE * TURRET_UNITS_PER_DEGREE;

    // =====================================
    // AUTOMATIC ROBOT ROTATION
    // =====================================

    // The mecanum rotation equation used below makes
    // positive rotation counterclockwise.
    private final double AUTO_DRIVE_TURN_DIRECTION = 1.0;

    private final double AUTO_TURN_KP = 0.006;

    private final double AUTO_TURN_MAX_POWER = 0.20;

    private final double AUTO_TURN_MIN_POWER = 0.04;

    private final double AUTO_TURN_DEADBAND = 2.5;

    // =====================================
    // SHOOTERS
    // =====================================

    private double pollenShooterPower = 0;
    private double nectarShooterPower = 0;

    private final double SHOOTER_INCREMENT = 0.05;

    private final double POLLEN_TARGET = 0.8;
    private final double NECTAR_TARGET = 0.8;

    // =====================================
    // JIGGLE
    // =====================================

    private boolean jiggleUp = true;

    private long lastJiggleTime = 0;

    private final long JIGGLE_INTERVAL = 150;

    // =====================================
    // INITIALIZATION
    // =====================================

    @Override
    public void init() {

        // Increase Driver Station telemetry refresh rate.
        telemetry.setMsTransmissionInterval(50);

        // =====================================
        // PEDRO LOCALIZATION
        // =====================================

        follower = Constants.createFollower(hardwareMap);

        follower.setPose(new Pose(
                START_X,
                START_Y,
                Math.toRadians(START_HEADING)
        ));

        // =====================================
        // DRIVE MOTORS
        // =====================================

        leftFront = hardwareMap.get(DcMotor.class, "leftFront");
        rightFront = hardwareMap.get(DcMotor.class, "rightFront");

        leftBack = hardwareMap.get(DcMotor.class, "leftBack");
        rightBack = hardwareMap.get(DcMotor.class, "rightBack");

        leftFront.setDirection(DcMotorSimple.Direction.REVERSE);
        leftBack.setDirection(DcMotorSimple.Direction.REVERSE);

        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        leftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // =====================================
        // MECHANISM MOTORS
        // =====================================

        pollenShooter = hardwareMap.get(DcMotor.class, "pollenShooter");
        nectarShooter = hardwareMap.get(DcMotor.class, "nectarShooter");

        intake = hardwareMap.get(DcMotor.class, "intake");
        transfer = hardwareMap.get(DcMotor.class, "transfer");

        // REVERSE BOTH FLYWHEELS, INTAKE, AND TRANSFER.

        pollenShooter.setDirection(DcMotorSimple.Direction.REVERSE);
        nectarShooter.setDirection(DcMotorSimple.Direction.REVERSE);

        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        transfer.setDirection(DcMotorSimple.Direction.REVERSE);

        // =====================================
        // SERVOS
        // =====================================

        leftIntakeS = hardwareMap.get(Servo.class, "leftIntakeS");
        rightIntakeS = hardwareMap.get(Servo.class, "rightIntakeS");

        turretTurner = hardwareMap.get(Servo.class, "turretTurner");

        pollenHood = hardwareMap.get(Servo.class, "pollenHood");
        nectarHood = hardwareMap.get(Servo.class, "nectarHood");

        // LEFT INTAKE SERVO REVERSED.

        leftIntakeS.setDirection(Servo.Direction.REVERSE);

        // =====================================
        // SLAPDOWN STARTS UP
        // =====================================

        slapdownPosition = SLAPDOWN_UP;

        leftIntakeS.setPosition(SLAPDOWN_UP);
        rightIntakeS.setPosition(SLAPDOWN_UP);

        // =====================================
        // OTHER STARTING SERVO POSITIONS
        // =====================================

        turretTurner.setPosition(TURRET_CENTER);

        pollenHood.setPosition(pollenHoodPosition);
        nectarHood.setPosition(nectarHoodPosition);

        // =====================================
        // INITIAL TELEMETRY
        // =====================================

        telemetry.addLine("TELEOP INITIALIZED");

        telemetry.addData("Starting X", START_X);
        telemetry.addData("Starting Y", START_Y);
        telemetry.addData("Starting Heading", START_HEADING);

        telemetry.addData("Blue Goal X", BLUE_GOAL_X);
        telemetry.addData("Blue Goal Y", BLUE_GOAL_Y);

        telemetry.addLine("Slapdown: UP");

        telemetry.update();
    }

    // =====================================
    // MAIN LOOP
    // =====================================

    @Override
    public void loop() {

        // =====================================
        // UPDATE PEDRO LOCALIZATION
        // =====================================

        follower.update();

        Pose robotPose = follower.getPose();

        double robotX = robotPose.getX();
        double robotY = robotPose.getY();

        double robotHeading = robotPose.getHeading();

        double robotHeadingDegrees = Math.toDegrees(robotHeading);

        // =====================================
        // AUTO AIM CALCULATION
        // =====================================

        double dx = BLUE_GOAL_X - robotX;
        double dy = BLUE_GOAL_Y - robotY;

        // Direction from robot to goal.
        double targetBearing = Math.atan2(dy, dx);

        double targetBearingDegrees = Math.toDegrees(targetBearing);

        // Calculate relative angle from robot to goal.
        double angleError = targetBearing
                - robotHeading
                - Math.toRadians(TURRET_ANGLE_OFFSET_DEGREES);

        // Normalize to -180 to +180 degrees.
        angleError = Math.atan2(
                Math.sin(angleError),
                Math.cos(angleError)
        );

        double angleErrorDegrees = Math.toDegrees(angleError);

        // =====================================
        // LIMIT TURRET ROTATION
        // =====================================

        double requestedServoAngle =
                angleErrorDegrees * TURRET_SERVO_DIRECTION;

        double limitedServoAngle = Math.max(
                -MAX_TURRET_ANGLE,
                Math.min(MAX_TURRET_ANGLE, requestedServoAngle)
        );

        double autoAimPosition = TURRET_CENTER
                + limitedServoAngle * TURRET_UNITS_PER_DEGREE;

        autoAimPosition = Math.max(
                MIN_TURRET_SERVO,
                Math.min(MAX_TURRET_SERVO, autoAimPosition)
        );

        // Convert the commanded turret angle back into
        // its physical angle for the remaining-angle calculation.
        double actualTurretAngle =
                limitedServoAngle * TURRET_SERVO_DIRECTION;

        // Remaining angle must be handled by the drivetrain.
        double remainingAngle =
                angleErrorDegrees - actualTurretAngle;

        // =====================================
        // AUTOMATIC ROBOT ROTATION
        // =====================================

        double autoTurnPower = 0;

        if (gamepad2.a &&
                Math.abs(remainingAngle) > AUTO_TURN_DEADBAND) {

            double powerMagnitude =
                    Math.abs(remainingAngle) * AUTO_TURN_KP;

            powerMagnitude = Math.max(
                    AUTO_TURN_MIN_POWER,
                    Math.min(AUTO_TURN_MAX_POWER, powerMagnitude)
            );

            autoTurnPower = Math.signum(remainingAngle)
                    * powerMagnitude
                    * AUTO_DRIVE_TURN_DIRECTION;
        }

        // =====================================
        // GAMEPAD 1: MECANUM DRIVE
        // =====================================

        double forward = -gamepad1.left_stick_y / 2.5;

        double strafe = gamepad1.left_stick_x / 2.5;

        double manualRotate = gamepad1.right_stick_x / 2.5;

        double rotate = manualRotate;

        // Driver can override automatic rotation.
        // Otherwise, robot automatically turns toward goal.

        if (gamepad2.a &&
                Math.abs(gamepad1.right_stick_x) < 0.1) {

            rotate = autoTurnPower;
        }

        double denominator = Math.max(
                Math.abs(forward)
                        + Math.abs(strafe)
                        + Math.abs(rotate),
                1.0
        );

        double flPower =
                (forward + strafe + rotate) / denominator;

        double blPower =
                (forward - strafe + rotate) / denominator;

        double frPower =
                (forward - strafe - rotate) / denominator;

        double brPower =
                (forward + strafe - rotate) / denominator;

        leftFront.setPower(flPower);
        leftBack.setPower(blPower);

        rightFront.setPower(frPower);
        rightBack.setPower(brPower);

        // =====================================
        // GAMEPAD 1: INTAKE
        // =====================================

        if (gamepad1.right_trigger > 0.1) {

            intake.setPower(1.0);

        } else if (gamepad1.left_trigger > 0.1) {

            intake.setPower(-1.0);

        } else {

            intake.setPower(0);
        }

        // =====================================
        // GAMEPAD 1: SLAPDOWN
        // =====================================

        // RIGHT BUMPER: UP

        if (gamepad1.right_bumper &&
                !previousGamepad1.right_bumper) {

            slapdownPosition = SLAPDOWN_UP;
        }

        // LEFT BUMPER: DOWN

        if (gamepad1.left_bumper &&
                !previousGamepad1.left_bumper) {

            slapdownPosition = SLAPDOWN_DOWN;
        }

        // A: JIGGLE

        if (gamepad1.a && !gamepad1.b) {

            long now = System.currentTimeMillis();

            if (now - lastJiggleTime >= JIGGLE_INTERVAL) {

                jiggleUp = !jiggleUp;

                lastJiggleTime = now;
            }

            double position = jiggleUp
                    ? SLAPDOWN_UP
                    : SLAPDOWN_DOWN;

            leftIntakeS.setPosition(position);
            rightIntakeS.setPosition(position);

        } else {

            leftIntakeS.setPosition(slapdownPosition);
            rightIntakeS.setPosition(slapdownPosition);
        }

        // =====================================
        // GAMEPAD 1: HOODS
        // =====================================

        if (gamepad1.dpad_up &&
                !previousGamepad1.dpad_up) {

            pollenHoodPosition += HOOD_INCREMENT;
        }

        if (gamepad1.dpad_down &&
                !previousGamepad1.dpad_down) {

            pollenHoodPosition -= HOOD_INCREMENT;
        }

        if (gamepad1.dpad_right &&
                !previousGamepad1.dpad_right) {

            nectarHoodPosition += HOOD_INCREMENT;
        }

        if (gamepad1.dpad_left &&
                !previousGamepad1.dpad_left) {

            nectarHoodPosition -= HOOD_INCREMENT;
        }

        pollenHoodPosition = Math.max(
                0,
                Math.min(1, pollenHoodPosition)
        );

        nectarHoodPosition = Math.max(
                0,
                Math.min(1, nectarHoodPosition)
        );

        pollenHood.setPosition(pollenHoodPosition);
        nectarHood.setPosition(nectarHoodPosition);

        // =====================================
        // GAMEPAD 2: SHOOTER POWER
        // =====================================

        if (gamepad2.dpad_up &&
                !previousGamepad2.dpad_up) {

            pollenShooterPower += SHOOTER_INCREMENT;
        }

        if (gamepad2.dpad_down &&
                !previousGamepad2.dpad_down) {

            pollenShooterPower -= SHOOTER_INCREMENT;
        }

        if (gamepad2.dpad_right &&
                !previousGamepad2.dpad_right) {

            nectarShooterPower += SHOOTER_INCREMENT;
        }

        if (gamepad2.dpad_left &&
                !previousGamepad2.dpad_left) {

            nectarShooterPower -= SHOOTER_INCREMENT;
        }

        pollenShooterPower = Math.max(
                0,
                Math.min(1, pollenShooterPower)
        );

        nectarShooterPower = Math.max(
                0,
                Math.min(1, nectarShooterPower)
        );

        // =====================================
        // GAMEPAD 2: MANUAL TURRET
        // =====================================

        if (gamepad2.a) {

            turretPosition = autoAimPosition;

        } else {

            if (gamepad2.right_bumper) {
                turretPosition -= TURRET_INCREMENT;
            }

            if (gamepad2.left_bumper) {
                turretPosition += TURRET_INCREMENT;
            }
        }

        // Never allow the turret outside its soft limits.

        turretPosition = Math.max(
                MIN_TURRET_SERVO,
                Math.min(MAX_TURRET_SERVO, turretPosition)
        );

        turretTurner.setPosition(turretPosition);

        // =====================================
        // GAMEPAD 2: SHOOTER PRESET
        // =====================================

        if (gamepad2.x &&
                !previousGamepad2.x) {

            pollenShooterPower = POLLEN_TARGET;
            nectarShooterPower = NECTAR_TARGET;
        }

        if (gamepad2.b &&
                !previousGamepad2.b) {

            pollenShooterPower = 0;
            nectarShooterPower = 0;
        }

        pollenShooter.setPower(pollenShooterPower);
        nectarShooter.setPower(nectarShooterPower);

        // =====================================
        // GAMEPAD 2: HOOD PRESET
        // =====================================

        if (gamepad2.y &&
                !previousGamepad2.y) {

            pollenHoodPosition = 0.5;
            nectarHoodPosition = 0.5;

            pollenHood.setPosition(pollenHoodPosition);
            nectarHood.setPosition(nectarHoodPosition);
        }

        // =====================================
        // GAMEPAD 2: TRANSFER
        // =====================================

        if (gamepad2.right_trigger > 0.1) {

            transfer.setPower(1.0);

        } else if (gamepad2.left_trigger > 0.1) {

            transfer.setPower(-1.0);

        } else {

            transfer.setPower(0);
        }

        // =====================================
        // TELEMETRY: ROBOT LOCATION
        // =====================================

        telemetry.addLine("========== ROBOT LOCATION ==========");

        telemetry.addData("Robot X", "%.2f", robotX);
        telemetry.addData("Robot Y", "%.2f", robotY);

        telemetry.addData(
                "Robot Heading",
                "%.2f degrees",
                robotHeadingDegrees
        );

        // =====================================
        // TELEMETRY: AUTO AIM
        // =====================================

        telemetry.addLine("========== AUTO AIM ==========");

        telemetry.addData(
                "Auto Aim",
                gamepad2.a ? "ACTIVE" : "OFF"
        );

        telemetry.addData("Goal X", BLUE_GOAL_X);
        telemetry.addData("Goal Y", BLUE_GOAL_Y);

        telemetry.addData(
                "Distance to Goal",
                "%.2f inches",
                Math.hypot(dx, dy)
        );

        telemetry.addData(
                "Target Bearing",
                "%.2f degrees",
                targetBearingDegrees
        );

        telemetry.addData(
                "Angle Error",
                "%.2f degrees",
                angleErrorDegrees
        );

        telemetry.addData(
                "Limited Turret Angle",
                "%.2f degrees",
                actualTurretAngle
        );

        telemetry.addData(
                "Remaining Robot Angle",
                "%.2f degrees",
                remainingAngle
        );

        telemetry.addData(
                "Auto Turn Power",
                "%.3f",
                autoTurnPower
        );

        telemetry.addData(
                "Turret Position",
                "%.4f",
                turretPosition
        );

        // =====================================
        // TELEMETRY: SLAPDOWN
        // =====================================

        telemetry.addLine("========== SLAPDOWN ==========");

        telemetry.addData("Position", slapdownPosition);

        telemetry.addData(
                "Status",
                slapdownPosition == SLAPDOWN_UP ? "UP" : "DOWN"
        );

        // =====================================
        // TELEMETRY: HOODS
        // =====================================

        telemetry.addLine("========== HOODS ==========");

        telemetry.addData("Pollen Hood", pollenHoodPosition);
        telemetry.addData("Nectar Hood", nectarHoodPosition);

        // =====================================
        // TELEMETRY: SHOOTERS
        // =====================================

        telemetry.addLine("========== SHOOTERS ==========");

        telemetry.addData("Pollen Power", pollenShooterPower);
        telemetry.addData("Nectar Power", nectarShooterPower);

        // =====================================
        // TELEMETRY: LOOP FREQUENCY
        // =====================================

        long currentTime = System.nanoTime();

        if (lastLoopTime != 0) {

            double loopHz =
                    1e9 / (currentTime - lastLoopTime);

            telemetry.addData("Loop Frequency", "%.1f Hz", loopHz);
        }

        lastLoopTime = currentTime;

        telemetry.update();

        // =====================================
        // SAVE BUTTON STATES
        // =====================================

        previousGamepad1.copy(gamepad1);
        previousGamepad2.copy(gamepad2);
    }
}
