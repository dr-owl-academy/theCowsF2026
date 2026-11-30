package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@TeleOp
public class coach_flywheel_tuning extends OpMode {

    // goBILDA 5000-0002-4008: 28 ticks per motor revolution.
    // Assumes each flywheel is driven directly at a 1:1 ratio.
    private static final double TICKS_PER_REV = 28.0;
    private static final int RPM_STEP = 100;
    private static final int MAX_RPM = 6000;

    private DcMotorEx pollenShooter;
    private DcMotorEx nectarShooter;
    private DcMotor transfer;

    private int pollenTargetRpm = 0;
    private int nectarTargetRpm = 0;
    private boolean transferRunning = false;

    private boolean previousUp = false;
    private boolean previousDown = false;
    private boolean previousRight = false;
    private boolean previousLeft = false;
    private boolean previousX = false;

    @Override
    public void init() {
        pollenShooter = hardwareMap.get(DcMotorEx.class, "pollenShooter");
        nectarShooter = hardwareMap.get(DcMotorEx.class, "nectarShooter");
        transfer = hardwareMap.get(DcMotor.class, "transfer");

        initializeFlywheel(pollenShooter);
        initializeFlywheel(nectarShooter);

        transfer.setDirection(DcMotorSimple.Direction.REVERSE);
        transfer.setPower(0);
        transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        telemetry.setMsTransmissionInterval(100);
        telemetry.addLine("Ready. Both flywheel targets start at 0 RPM.");
        telemetry.addLine("D-pad up/down: pollen +/-100 RPM");
        telemetry.addLine("D-pad right/left: nectar +/-100 RPM");
        telemetry.addLine("X: start transfer | B: stop everything");
        telemetry.update();
    }

    private void initializeFlywheel(DcMotorEx motor) {
        motor.setDirection(DcMotorSimple.Direction.REVERSE);
        motor.setPower(0);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    @Override
    public void loop() {
        // Read buttons once so each press changes the target only once.
        boolean up = gamepad1.dpad_up;
        boolean down = gamepad1.dpad_down;
        boolean right = gamepad1.dpad_right;
        boolean left = gamepad1.dpad_left;
        boolean x = gamepad1.x;
        boolean b = gamepad1.b;

        // B takes priority over every other control.
        if (b) {
            pollenTargetRpm = 0;
            nectarTargetRpm = 0;
            transferRunning = false;
        } else {
            if (up && !previousUp) pollenTargetRpm += RPM_STEP;
            if (down && !previousDown) pollenTargetRpm -= RPM_STEP;
            if (right && !previousRight) nectarTargetRpm += RPM_STEP;
            if (left && !previousLeft) nectarTargetRpm -= RPM_STEP;

            pollenTargetRpm = Math.max(0, Math.min(MAX_RPM, pollenTargetRpm));
            nectarTargetRpm = Math.max(0, Math.min(MAX_RPM, nectarTargetRpm));

            // Press X once to keep transfer running until B is pressed.
            if (x && !previousX) transferRunning = true;
        }

        applyFlywheelRpm(pollenShooter, pollenTargetRpm);
        applyFlywheelRpm(nectarShooter, nectarTargetRpm);
        transfer.setPower(transferRunning ? 1.0 : 0.0);

        telemetry.addData("Pollen target RPM", pollenTargetRpm);
        telemetry.addData(
                "Pollen actual RPM", ticksPerSecondToRpm(pollenShooter.getVelocity())
        );

        telemetry.addData("Nectar target RPM", nectarTargetRpm);
        telemetry.addData(
                "Nectar actual RPM",
                ticksPerSecondToRpm(nectarShooter.getVelocity())
        );

        // getPower() reports the applied power setting, not measured shaft power.
        telemetry.addData(
                "Transfer power setting",
                transfer.getPower() * 100.0
        );

        telemetry.addLine("X: start transfer | B: stop everything");
        telemetry.update();

        previousUp = up;
        previousDown = down;
        previousRight = right;
        previousLeft = left;
        previousX = x;
    }

    private void applyFlywheelRpm(DcMotorEx motor, int targetRpm) {
        if (targetRpm == 0) {
            motor.setPower(0);
        } else {
            // FTC setVelocity() takes encoder ticks per second.
            motor.setVelocity(targetRpm * TICKS_PER_REV / 60.0);
        }
    }

    private double ticksPerSecondToRpm(double ticksPerSecond) {
        return ticksPerSecond * 60.0 / TICKS_PER_REV;
    }

    @Override
    public void stop() {
        pollenTargetRpm = 0;
        nectarTargetRpm = 0;
        transferRunning = false;
        pollenShooter.setPower(0);
        nectarShooter.setPower(0);
        transfer.setPower(0);
    }
}