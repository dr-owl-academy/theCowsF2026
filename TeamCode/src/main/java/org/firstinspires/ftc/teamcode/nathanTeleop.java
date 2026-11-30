package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "nathanTeleop")
public class nathanTeleop extends LinearOpMode {

    // Motors

    private DcMotor leftFront;
    private DcMotor rightFront;
    private DcMotor rightBack;
    private DcMotor leftBack;
    private DcMotor intake;
    private DcMotor transfer;
    private DcMotor pollen_shooter;
    private DcMotor nectar_shooter;



    // Servos
    @Override
    public void runOpMode() {

        leftFront = hardwareMap.get(DcMotor.class, "leftFront");
        rightFront = hardwareMap.get(DcMotor.class, "rightFront");
        rightBack = hardwareMap.get(DcMotor.class, "rightBack");
        leftBack = hardwareMap.get(DcMotor.class, "leftBack");

        intake = hardwareMap.get(DcMotor.class, "intake");
        transfer = hardwareMap.get(DcMotor.class, "transfer");
        pollen_shooter = hardwareMap.get(DcMotor.class, "pollenShooter");
        nectar_shooter = hardwareMap.get(DcMotor.class, "nectarShooter");

        pollen_shooter.setDirection(DcMotor.Direction.REVERSE);
        pollen_shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        pollen_shooter.setPower(0);

        nectar_shooter.setDirection(DcMotor.Direction.REVERSE);
        nectar_shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        nectar_shooter.setPower(0);





        // Motor directions (adjust if necessary)
        leftFront.setDirection(DcMotor.Direction.REVERSE);
        leftBack.setDirection(DcMotor.Direction.REVERSE);

        waitForStart();

        while (opModeIsActive()) {

            // DRIVE
            double drive = gamepad1.left_stick_y;
            double strafe = gamepad1.left_stick_x;
            double turn = gamepad1.right_stick_x;

            leftFront.setPower(drive + strafe + turn);
            rightFront.setPower(drive - strafe - turn);
            leftBack.setPower(drive - strafe + turn);
            rightBack.setPower(drive + strafe - turn);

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