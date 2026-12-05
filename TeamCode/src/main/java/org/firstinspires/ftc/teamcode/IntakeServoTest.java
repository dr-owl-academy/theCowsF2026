
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "IntakeServoTest")
public class IntakeServoTest extends OpMode {

    private Servo leftIntakeS;
    private Servo rightIntakeS;

    private double leftPosition = 0.0;
    private double rightPosition = 0.0;

    private final double INCREMENT = 0.1;

    private boolean lastUp = false;
    private boolean lastDown = false;
    private boolean lastRight = false;
    private boolean lastLeft = false;

    @Override
    public void init() {

        leftIntakeS = hardwareMap.get(Servo.class, "leftIntakeS");
        rightIntakeS = hardwareMap.get(Servo.class, "rightIntakeS");

        leftIntakeS.setPosition(leftPosition);
        rightIntakeS.setPosition(rightPosition);
    }

    @Override
    public void loop() {

        if (gamepad1.dpad_up && !lastUp) {
            leftPosition += INCREMENT;
        }

        if (gamepad1.dpad_down && !lastDown) {
            leftPosition -= INCREMENT;
        }

        if (gamepad1.dpad_right && !lastRight) {
            rightPosition += INCREMENT;
        }

        if (gamepad1.dpad_left && !lastLeft) {
            rightPosition -= INCREMENT;
        }

        leftIntakeS.setPosition(leftPosition);
        rightIntakeS.setPosition(rightPosition);

        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;
        lastRight = gamepad1.dpad_right;
        lastLeft = gamepad1.dpad_left;

        telemetry.addLine("===== INTAKE SERVO TEST =====");
        telemetry.addData("Left Servo Position", leftPosition);
        telemetry.addData("Right Servo Position", rightPosition);

        telemetry.update();
    }
}
