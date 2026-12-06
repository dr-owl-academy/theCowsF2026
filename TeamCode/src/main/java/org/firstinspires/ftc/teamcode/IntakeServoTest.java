
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "IntakeServoTest")
public class IntakeServoTest extends OpMode {

    private Servo leftIntakeS;
    private Servo rightIntakeS;

    private double leftPosition = 0.5;
    private double rightPosition = 0.5;




    @Override
    public void init() {

        leftIntakeS = hardwareMap.get(Servo.class, "leftIntakeS");
        rightIntakeS = hardwareMap.get(Servo.class, "rightIntakeS");

        leftIntakeS.setPosition(leftPosition);
        rightIntakeS.setPosition(rightPosition);
    }

    @Override
    public void loop() {



        telemetry.addLine("===== INTAKE SERVO TEST =====");
        telemetry.addData("Left Servo Position", leftPosition);
        telemetry.addData("Right Servo Position", rightPosition);

        telemetry.update();
    }
}
