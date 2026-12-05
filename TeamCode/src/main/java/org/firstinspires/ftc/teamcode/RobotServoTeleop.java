
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "RobotServoTeleOp")
public class RobotServoTeleop extends OpMode {

    // Servos
    private Servo leftIntakeS;
    private Servo rightIntakeS;
    private Servo turretTurner;
    private Servo pollenHood;
    private Servo nectarHood;

    // Servo positions
    private double slapdownPosition = 0.0;
    private double pollenPosition = 0.0;
    private double nectarPosition = 0.0;
    private double turretPosition = 0.0;

    // Increments
    private final double HOOD_INCREMENT = 0.0185;
    private final double TURRET_INCREMENT = 0.0031;

    // Slapdown positions (standard 180-degree servo assumption)
    private final double SLAPDOWN_UP = 0.0;
    private final double SLAPDOWN_DOWN = 0.5;

    // Slapdown jiggle
    private boolean jiggleActive = false;
    private boolean jiggleDown = false;
    private boolean lastA = false;

    private boolean lastDpadUp = false;
    private boolean lastDpadDown = false;
    private boolean lastDpadLeft = false;
    private boolean lastDpadRight = false;

    @Override
    public void init() {

        leftIntakeS = hardwareMap.get(Servo.class, "leftIntakeS");
        rightIntakeS = hardwareMap.get(Servo.class, "rightIntakeS");
        turretTurner = hardwareMap.get(Servo.class, "turretTurner");
        pollenHood = hardwareMap.get(Servo.class, "pollenHood");
        nectarHood = hardwareMap.get(Servo.class, "nectarHood");

        // Initialize all servos
        slapdownPosition = SLAPDOWN_UP;
        pollenPosition = 0.0;
        nectarPosition = 0.0;
        turretPosition = 0.0;

        leftIntakeS.setPosition(slapdownPosition);
        rightIntakeS.setPosition(slapdownPosition);

        pollenHood.setPosition(pollenPosition);
        nectarHood.setPosition(nectarPosition);
        turretTurner.setPosition(turretPosition);
    }

    @Override
    public void loop() {

        // =====================================
        // GAMEPAD 1 - SLAPDOWN
        // =====================================

        if (gamepad1.right_bumper) {
            slapdownPosition = SLAPDOWN_UP;
            jiggleActive = false;
        }

        if (gamepad1.left_bumper) {
            slapdownPosition = SLAPDOWN_DOWN;
            jiggleActive = false;
        }

        // Jiggle slapdown with A
        if (gamepad1.a && !lastA) {
            jiggleActive = true;
            jiggleDown = false;
        }

        lastA = gamepad1.a;

        if (jiggleActive) {
            if (jiggleDown) {
                slapdownPosition = SLAPDOWN_UP;
                jiggleDown = false;
            } else {
                slapdownPosition = SLAPDOWN_DOWN;
                jiggleDown = true;
            }

            jiggleActive = false;
        }

        // Apply slapdown position to both servos
        leftIntakeS.setPosition(slapdownPosition);
        rightIntakeS.setPosition(slapdownPosition);

        // =====================================
        // GAMEPAD 1 - POLLEN HOOD
        // =====================================

        if (gamepad1.dpad_up && !lastDpadUp) {
            pollenPosition += HOOD_INCREMENT;
        }

        if (gamepad1.dpad_down && !lastDpadDown) {
            pollenPosition -= HOOD_INCREMENT;
        }

        // =====================================
        // GAMEPAD 1 - NECTAR HOOD
        // =====================================

        if (gamepad1.dpad_right && !lastDpadRight) {
            nectarPosition += HOOD_INCREMENT;
        }

        if (gamepad1.dpad_left && !lastDpadLeft) {
            nectarPosition -= HOOD_INCREMENT;
        }

        lastDpadUp = gamepad1.dpad_up;
        lastDpadDown = gamepad1.dpad_down;
        lastDpadLeft = gamepad1.dpad_left;
        lastDpadRight = gamepad1.dpad_right;

        // Keep hood positions valid
        pollenPosition = Math.max(0.0, Math.min(1.0, pollenPosition));
        nectarPosition = Math.max(0.0, Math.min(1.0, nectarPosition));

        pollenHood.setPosition(pollenPosition);
        nectarHood.setPosition(nectarPosition);

        // =====================================
        // GAMEPAD 2 - TURRET
        // =====================================

        double rightTrigger = gamepad2.right_trigger;
        double leftTrigger = gamepad2.left_trigger;

        turretPosition += (rightTrigger - leftTrigger)
                * TURRET_INCREMENT;

        turretPosition = Math.max(0.0, Math.min(1.0, turretPosition));

        turretTurner.setPosition(turretPosition);

        // =====================================
        // TELEMETRY
        // =====================================

        telemetry.addLine("===== ROBOT SERVO TELEOP =====");

        telemetry.addData("Slapdown Position", slapdownPosition);
        telemetry.addData("Pollen Hood", pollenPosition);
        telemetry.addData("Nectar Hood", nectarPosition);
        telemetry.addData("Turret Position", turretPosition);

        telemetry.addLine("");
        telemetry.addData("Jiggle Active", jiggleActive);

        telemetry.update();
    }
}
