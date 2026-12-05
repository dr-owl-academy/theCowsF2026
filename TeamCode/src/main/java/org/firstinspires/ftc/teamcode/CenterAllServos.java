package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Servo;

@Autonomous(name = "Cows - Center All Servos", group = "Test")
public class CenterAllServos extends OpMode {
    private static final double CENTER = 0.5;

    private Servo leftIntakeS;
    private Servo rightIntakeS;
    private Servo turret;
    private Servo pollenHood;
    private Servo nectarHood;

    @Override
    public void init() {
        leftIntakeS = hardwareMap.get(Servo.class, "leftIntakeS");
        rightIntakeS = hardwareMap.get(Servo.class, "rightIntakeS");
        turret = hardwareMap.get(Servo.class, "turretTurner");
        pollenHood = hardwareMap.get(Servo.class, "pollenHood");
        nectarHood = hardwareMap.get(Servo.class, "nectarHood");

        leftIntakeS.setDirection(Servo.Direction.REVERSE);
        rightIntakeS.setDirection(Servo.Direction.FORWARD);

        telemetry.addLine("Press START to move all five servos to 0.500.");
    }

    @Override
    public void start() {
        leftIntakeS.setPosition(CENTER);
        rightIntakeS.setPosition(CENTER);
        turret.setPosition(CENTER);
        pollenHood.setPosition(CENTER);
        nectarHood.setPosition(CENTER);
    }

    @Override
    public void loop() {
        telemetry.addData("All five servo targets", "%.3f", CENTER);
    }
}