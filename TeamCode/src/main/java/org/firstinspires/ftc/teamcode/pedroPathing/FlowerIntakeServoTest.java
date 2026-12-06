package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "Intake Servo TeleOp")
public class FlowerIntakeServoTest extends OpMode {
    // goBILDA 25-2 Torque in its factory positional mode.
    private static final int TRAVEL_DEGREES = 300;
    private static final int STEP_DEGREES = 2;

    private ServoImplEx leftIntake;
    private ServoImplEx rightIntake;
    private int leftDegrees;
    private int rightDegrees;

    @Override
    public void init() {
        leftIntake = configureServo("leftintake");
        rightIntake = configureServo("rightintake");
        leftDegrees = TRAVEL_DEGREES / 2;
        rightDegrees = TRAVEL_DEGREES / 2;
        applyPositions();
    }

    private ServoImplEx configureServo(String name) {
        ServoImplEx servo = hardwareMap.get(ServoImplEx.class, name);
        servo.setDirection(Servo.Direction.FORWARD);
        servo.setPwmRange(new PwmControl.PwmRange(500, 2500));
        return servo;
    }

    @Override
    public void loop() {
        if (gamepad1.dpadUpWasPressed()) {
            leftDegrees += STEP_DEGREES;
        }
        if (gamepad1.dpadDownWasPressed()) {
            leftDegrees -= STEP_DEGREES;
        }
        if (gamepad1.dpadRightWasPressed()) {
            rightDegrees += STEP_DEGREES;
        }
        if (gamepad1.dpadLeftWasPressed()) {
            rightDegrees -= STEP_DEGREES;
        }

        leftDegrees = Range.clip(leftDegrees, 0, TRAVEL_DEGREES);
        rightDegrees = Range.clip(rightDegrees, 0, TRAVEL_DEGREES);
        applyPositions();
    }

    private void applyPositions() {
        double leftPosition = (double) leftDegrees / TRAVEL_DEGREES;
        double rightPosition = (double) rightDegrees / TRAVEL_DEGREES;

        leftIntake.setPosition(leftPosition);
        rightIntake.setPosition(rightPosition);

        telemetry.addData("leftintake target", "%d° (%.3f)", leftDegrees, leftPosition);
        telemetry.addData("rightintake target", "%d° (%.3f)", rightDegrees, rightPosition);
        telemetry.update();
    }
}