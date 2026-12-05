
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp(name = "felix teleop")
public class teleopTesting extends OpMode {

    // DRIVE
    private DcMotor leftFront, rightFront, leftBack, rightBack;

    // SERVOS
    private Servo leftIntakeS, rightIntakeS;
    private Servo turretTurner, pollenHood, nectarHood;

    // MOTORS
    private DcMotor pollenShooter, nectarShooter;
    private DcMotor intake, transfer;

    // SERVO POSITIONS
    private double slapdownPosition = 0.5;
    private double turretPosition = 0.5;
    private double pollenHoodPosition = 0.5;
    private double nectarHoodPosition = 0.5;

    // SHOOTER SPEEDS
    private double pollenSpeed = 0;
    private double nectarSpeed = 0;

    // CALIBRATION VALUES
    private static final double SLAPDOWN_UP = 0.7;
    private static final double SLAPDOWN_DOWN = 0.3;

    private static final double AUTO_TURRET = 0.5;
    private static final double AUTO_POLLEN_HOOD = 0.5;
    private static final double AUTO_NECTAR_HOOD = 0.5;

    private static final double POLLEN_TARGET = 1000;
    private static final double NECTAR_TARGET = 1000;

    private static final double HOOD_INCREMENT = 0.0185;
    private static final double TURRET_INCREMENT = 0.0031;
    private static final double SPEED_INCREMENT = 100;

    private boolean jiggleUp = true;
    private double lastJiggleTime = 0;

    @Override
    public void init() {

        // DRIVE
        leftFront = hardwareMap.get(DcMotor.class, "leftFront");
        rightFront = hardwareMap.get(DcMotor.class, "rightFront");
        leftBack = hardwareMap.get(DcMotor.class, "leftBack");
        rightBack = hardwareMap.get(DcMotor.class, "rightBack");

        leftFront.setDirection(DcMotor.Direction.REVERSE);

        // INTAKE SERVOS
        leftIntakeS = hardwareMap.get(Servo.class, "leftIntakeS");
        rightIntakeS = hardwareMap.get(Servo.class, "RightIntakeS");

        // OTHER SERVOS
        turretTurner = hardwareMap.get(Servo.class, "turretTurner");
        pollenHood = hardwareMap.get(Servo.class, "pollenHood");
        nectarHood = hardwareMap.get(Servo.class, "nectarHood");

        // SHOOTERS
        pollenShooter = hardwareMap.get(DcMotorEx.class, "pollenShooter");
        nectarShooter = hardwareMap.get(DcMotorEx.class, "nectarShooter");


        // OTHER MOTORS
        intake = hardwareMap.get(DcMotor.class, "intake");
        transfer = hardwareMap.get(DcMotor.class, "transfer");

        // INITIAL POSITIONS
        slapdownPosition = leftIntakeS.getPosition();
        turretPosition = turretTurner.getPosition();
        pollenHoodPosition = pollenHood.getPosition();
        nectarHoodPosition = nectarHood.getPosition();

        telemetry.addLine("Robot Initialized");
        telemetry.update();
    }

    @Override
    public void loop() {

        // ==================================
        // GAMEPAD 1: DRIVING
        // ==================================

        double forward = -gamepad1.left_stick_y;
        double strafe = gamepad1.left_stick_x;
        double rotate = gamepad1.right_stick_x;

        double leftFrontPower = (forward + strafe + rotate) / 2.25;
        double rightFrontPower = (forward - strafe - rotate) / 2.25;
        double leftBackPower = (forward - strafe + rotate) / 2.25;
        double rightBackPower = (forward + strafe - rotate) / 2.25;

        leftFront.setPower(leftFrontPower);
        rightFront.setPower(rightFrontPower);
        leftBack.setPower(leftBackPower);
        rightBack.setPower(rightBackPower);

        // ==================================
        // GAMEPAD 1: INTAKE
        // ==================================

        if (gamepad1.right_trigger > 0.1) {
            intake.setPower(1);
        }
        else if (gamepad1.left_trigger > 0.1) {
            intake.setPower(-1);
        }
        else {
            intake.setPower(0);
        }

        // ==================================
        // GAMEPAD 1: SLAPDOWN
        // ==================================

        if (gamepad1.rightBumperWasPressed()) {
            slapdownPosition = SLAPDOWN_UP;
        }

        if (gamepad1.leftBumperWasPressed()) {
            slapdownPosition = SLAPDOWN_DOWN;
        }

        // A = Jiggle while held
        if (gamepad1.a && !gamepad1.b) {

            if (getRuntime() - lastJiggleTime >= 0.15) {

                jiggleUp = !jiggleUp;

                slapdownPosition = jiggleUp ?
                        SLAPDOWN_UP : SLAPDOWN_DOWN;

                lastJiggleTime = getRuntime();
            }
        }

        // B = Hold current position
        // Servos automatically hold their last commanded position.

        leftIntakeS.setPosition(slapdownPosition);
        rightIntakeS.setPosition(slapdownPosition);

        // ==================================
        // GAMEPAD 1: POLLEN HOOD
        // ==================================

        if (gamepad1.dpadUpWasPressed()) {
            pollenHoodPosition += HOOD_INCREMENT;
        }

        if (gamepad1.dpadDownWasPressed()) {
            pollenHoodPosition -= HOOD_INCREMENT;
        }

        pollenHoodPosition = Math.max(0, Math.min(1, pollenHoodPosition));
        pollenHood.setPosition(pollenHoodPosition);

        // ==================================
        // GAMEPAD 1: NECTAR HOOD
        // ==================================

        if (gamepad1.dpadRightWasPressed()) {
            nectarHoodPosition += HOOD_INCREMENT;
        }

        if (gamepad1.dpadLeftWasPressed()) {
            nectarHoodPosition -= HOOD_INCREMENT;
        }

        nectarHoodPosition = Math.max(0, Math.min(1, nectarHoodPosition));
        nectarHood.setPosition(nectarHoodPosition);

        // ==================================
        // GAMEPAD 2: SHOOTER SPEED
        // ==================================

        if (gamepad2.dpadUpWasPressed()) {
            pollenSpeed += SPEED_INCREMENT;
        }

        if (gamepad2.dpadDownWasPressed()) {
            pollenSpeed -= SPEED_INCREMENT;
        }

        if (gamepad2.dpadRightWasPressed()) {
            nectarSpeed += SPEED_INCREMENT;
        }

        if (gamepad2.dpadLeftWasPressed()) {
            nectarSpeed -= SPEED_INCREMENT;
        }

        pollenSpeed = Math.max(0, pollenSpeed);
        nectarSpeed = Math.max(0, nectarSpeed);

        // ==================================
        // GAMEPAD 2: TURRET
        // ==================================

        // Right bumper = clockwise
        if (gamepad2.rightBumperWasPressed()) {
            turretPosition -= TURRET_INCREMENT;
        }

        // Left bumper = counterclockwise
        if (gamepad2.leftBumperWasPressed()) {
            turretPosition += TURRET_INCREMENT;
        }

        turretPosition = Math.max(0, Math.min(1, turretPosition));
        turretTurner.setPosition(turretPosition);

        // ==================================
        // GAMEPAD 2: AUTOAIM
        // ==================================

        if (gamepad2.aWasPressed()) {

            turretPosition = AUTO_TURRET;
            pollenHoodPosition = AUTO_POLLEN_HOOD;
            nectarHoodPosition = AUTO_NECTAR_HOOD;

            turretTurner.setPosition(turretPosition);
            pollenHood.setPosition(pollenHoodPosition);
            nectarHood.setPosition(nectarHoodPosition);
        }

        // ==================================
        // GAMEPAD 2: FLYWHEELS
        // ==================================

        // X = Rev to target velocity
        if (gamepad2.xWasPressed()) {
            pollenSpeed = POLLEN_TARGET;
            nectarSpeed = NECTAR_TARGET;
        }

        // B = Stop both
        if (gamepad2.bWasPressed()) {
            pollenSpeed = 0;
            nectarSpeed = 0;
        }

        pollenShooter.setPower(pollenSpeed);
        nectarShooter.setPower(nectarSpeed);

        // ==================================
        // GAMEPAD 2: TRANSFER
        // ==================================

        if (gamepad2.right_trigger > 0.1) {
            transfer.setPower(1);
        }
        else if (gamepad2.left_trigger > 0.1) {
            transfer.setPower(-1);
        }
        else {
            transfer.setPower(0);
        }

        // ==================================
        // TELEMETRY
        // ==================================

        telemetry.addLine("===== DRIVE =====");
        telemetry.addData("Forward", forward);
        telemetry.addData("Strafe", strafe);
        telemetry.addData("Rotate", rotate);

        telemetry.addLine("===== SERVOS =====");
        telemetry.addData("Slapdown", slapdownPosition);
        telemetry.addData("Turret", turretPosition);
        telemetry.addData("Pollen Hood", pollenHoodPosition);
        telemetry.addData("Nectar Hood", nectarHoodPosition);

        telemetry.addLine("===== SHOOTERS =====");
        telemetry.addData("Pollen Target", pollenSpeed);
        telemetry.addData("Pollen Actual", pollenShooter.getPower());
        telemetry.addData("Nectar Target", nectarSpeed);
        telemetry.addData("Nectar Actual", nectarShooter.getPower());

        telemetry.addLine("===== MOTORS =====");
        telemetry.addData("Intake", intake.getPower());
        telemetry.addData("Transfer", transfer.getPower());

        telemetry.update();
    }
}
