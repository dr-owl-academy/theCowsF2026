package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp
public class sorterIntakeTest extends LinearOpMode {

    private DcMotor intake;
    private DcMotor transfer;

    @Override
    public void runOpMode() {

        intake = hardwareMap.get(DcMotor.class, "intake");
        transfer = hardwareMap.get(DcMotor.class, "transfer");

        waitForStart();

        while (opModeIsActive()) {

            // INTAKE MOTOR
            if (gamepad1.a) {
                intake.setPower(0.85);  // Forward
            }

            if (gamepad1.x) {
                intake.setPower(-0.85); // Reverse
            }

            // TRANSFER MOTOR
            if (gamepad1.dpad_up) {
                transfer.setPower(0.75);  // Forward
            }

            if (gamepad1.dpad_down) {
                transfer.setPower(-0.75); // Reverse
            }

            // STOP BOTH MOTORS
            if (gamepad1.b) {
                intake.setPower(0.0);
                transfer.setPower(0.0);
            }
        }
    }
}