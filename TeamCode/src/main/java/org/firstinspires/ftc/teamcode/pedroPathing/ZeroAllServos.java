package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Servo;

import java.util.List;

@TeleOp(name = "Zero All Servos", group = "Test")
public class ZeroAllServos extends LinearOpMode {

    @Override
    public void runOpMode() {
        List<Servo> positionalServos = hardwareMap.getAll(Servo.class);
        List<CRServo> continuousServos = hardwareMap.getAll(CRServo.class);

        telemetry.addData("Positional servos", positionalServos.size());
        telemetry.addData("Continuous rotation servos", continuousServos.size());
        telemetry.addLine("Press START to zero all servos.");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        for (CRServo servo : continuousServos) {
            servo.setPower(0.0);
        }

        for (Servo servo : positionalServos) {
            servo.setPosition(0.0);
        }

        telemetry.addLine("Positional target = 0.0 | Continuous power = 0.0");
        telemetry.update();

        while (opModeIsActive()) {
            sleep(50);
        }
    }
}