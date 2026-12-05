
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "IntakeServoTest")
public class IntakeServoTest extends OpMode {

    private Servo leftIntakeS;
    private Servo rightIntakeS;

    private final double UP = 0.0;
    private final double DOWN = 0.5;

    // Jiggle settings
    private final double JIGGLE_DISTANCE = 0.015;
    private final long JIGGLE_INTERVAL = 100;

    private double normalPosition = UP;
    private long lastJiggleTime = 0;
    private boolean jiggleDirection = false;

    @Override
    public void init() {

        leftIntakeS = hardwareMap.get(Servo.class, "leftIntakeS");
        rightIntakeS = hardwareMap.get(Servo.class, "rightIntakeS");

        leftIntakeS.setPosition(UP);
        rightIntakeS.setPosition(UP);
    }

    @Override
    public void loop() {

        // Normal movement
        if (gamepad1.right_bumper) {
            normalPosition = UP;
        }

        if (gamepad1.left_bumper) {
            normalPosition = DOWN;
        }

        // Rapid small-range jiggle
        if (gamepad1.a) {

            if (System.currentTimeMillis() - lastJiggleTime
                    >= JIGGLE_INTERVAL) {

                jiggleDirection = !jiggleDirection;
                lastJiggleTime = System.currentTimeMillis();
            }

            double jigglePosition = normalPosition +
                    (jiggleDirection ? JIGGLE_DISTANCE : 0);

            jigglePosition = Math.max(0.0,
                    Math.min(1.0, jigglePosition));

            leftIntakeS.setPosition(jigglePosition);
            rightIntakeS.setPosition(jigglePosition);

        } else {

            leftIntakeS.setPosition(normalPosition);
            rightIntakeS.setPosition(normalPosition);
        }

        telemetry.addData("Normal Position", normalPosition);
        telemetry.addData("Jiggle Active", gamepad1.a);
        telemetry.addData("Jiggle Distance", JIGGLE_DISTANCE);

        telemetry.update();
    }
}
