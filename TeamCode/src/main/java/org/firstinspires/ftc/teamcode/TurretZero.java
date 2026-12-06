package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Servo;

@Autonomous(name = "Turret Zero", group = "Tests")
public class TurretZero extends LinearOpMode {
    @Override
    public void runOpMode() {
        Servo turret = hardwareMap.get(Servo.class, "turret");

        telemetry.addLine("Press START to move the turret to position 0.");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) {
            return;
        }

        turret.setPosition(0.5);

        telemetry.addLine("Turret commanded to position 0.5");
        telemetry.update();

        while (opModeIsActive()) {
            idle();
        }
    }
}