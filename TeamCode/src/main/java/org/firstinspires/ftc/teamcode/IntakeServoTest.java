package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "Cows Intake Servo Test", group = "Test")
public class IntakeServoTest extends OpMode {
    private static final double HORIZONTAL = 0.500;
    private static final double STEP = 0.005;

    private Servo leftIntakeS;
    private Servo rightIntakeS;
    private double target;

    @Override
    public void init() {
        leftIntakeS = hardwareMap.get(Servo.class, "leftIntakeS");
        rightIntakeS = hardwareMap.get(Servo.class, "rightIntakeS");

        leftIntakeS.setDirection(Servo.Direction.REVERSE);
        rightIntakeS.setDirection(Servo.Direction.FORWARD);
        target = HORIZONTAL;  // First tap steps from this reference.
    }

    @Override
    public void start() {
        gamepad1.resetEdgeDetection();
    }

    @Override
    public void loop() {
        boolean upPressed = gamepad1.dpadUpWasPressed();
        boolean downPressed = gamepad1.dpadDownWasPressed();

        if (upPressed && !gamepad1.dpad_down) {
            moveBoth(STEP);
        } else if (downPressed && !gamepad1.dpad_up) {
            moveBoth(-STEP);
        }

        telemetry.addData("D-pad target", "%.3f", target);
        telemetry.addData("Left intake position", "%.3f", leftIntakeS.getPosition());
        telemetry.addData("Right intake position", "%.3f", rightIntakeS.getPosition());
        telemetry.update();
    }

    private void moveBoth(double step) {
        target = Range.clip(target + step, 0.0, 1.0);
        leftIntakeS.setPosition(target);
        rightIntakeS.setPosition(target);
    }
}