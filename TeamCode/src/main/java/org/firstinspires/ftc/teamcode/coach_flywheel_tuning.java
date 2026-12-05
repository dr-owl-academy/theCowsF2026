package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;

@TeleOp
public class coach_flywheel_tuning extends OpMode {
    // Direct-drive goBILDA 5000-0002-4008: 28 ticks per flywheel revolution.
    private static final double TICKS_PER_REV = 28.0;
    private static final int STEP_TPS = 100;
    private static final int MAX_TPS = 2800; // 6000 RPM at 28 ticks/rev.
    private static final String CONTROLS =
            "B: stop flywheels | X: start transfer | Y: stop transfer";

    private DcMotorEx pollenShooter;
    private DcMotorEx nectarShooter;
    private DcMotor transfer;

    private int pollenTargetTps = 0;
    private int nectarTargetTps = 0;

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
        telemetry.addLine("Ready. Both flywheel targets start at 0 ticks/s.");
        telemetry.addData("D-pad up/down", "Pollen +/- %d ticks/s", STEP_TPS);
        telemetry.addData("D-pad right/left", "Nectar +/- %d ticks/s", STEP_TPS);
        telemetry.addLine(CONTROLS);
        telemetry.update();
    }

    private void initializeFlywheel(DcMotorEx motor) {
        motor.setDirection(DcMotorSimple.Direction.REVERSE);
        motor.setPower(0);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    @Override
    public void start() {
        gamepad1.resetEdgeDetection();
    }

    @Override
    public void loop() {
        if (gamepad1.dpadUpWasPressed()) pollenTargetTps += STEP_TPS;
        if (gamepad1.dpadDownWasPressed()) pollenTargetTps -= STEP_TPS;
        if (gamepad1.dpadRightWasPressed()) nectarTargetTps += STEP_TPS;
        if (gamepad1.dpadLeftWasPressed()) nectarTargetTps -= STEP_TPS;

        if (gamepad1.b) {
            pollenTargetTps = 0;
            nectarTargetTps = 0;
        }

        pollenTargetTps = Range.clip(pollenTargetTps, 0, MAX_TPS);
        nectarTargetTps = Range.clip(nectarTargetTps, 0, MAX_TPS);
        applyFlywheelVelocity(pollenShooter, pollenTargetTps);
        applyFlywheelVelocity(nectarShooter, nectarTargetTps);

        if (gamepad1.xWasPressed() && !gamepad1.y) {
            transfer.setPower(1.0);
        } else if (gamepad1.y) {
            transfer.setPower(0);
        }

        reportFlywheel("Pollen", pollenTargetTps, pollenShooter.getVelocity());
        reportFlywheel("Nectar", nectarTargetTps, nectarShooter.getVelocity());
        telemetry.addData("Transfer power setting", "%.0f%%", transfer.getPower() * 100.0);
        telemetry.addLine(CONTROLS);
        telemetry.update();
    }

    private void applyFlywheelVelocity(DcMotorEx motor, int targetTps) {
        if (targetTps == 0) {
            motor.setPower(0);
        } else {
            motor.setVelocity(targetTps);
        }
    }

    private void reportFlywheel(String name, int targetTps, double actualTps) {
        telemetry.addData(name + " target", "%d ticks/s | %.0f RPM", targetTps, ticksPerSecondToRpm(targetTps));
        telemetry.addData(name + " actual", "%.1f ticks/s | %.0f RPM", actualTps, ticksPerSecondToRpm(actualTps));
    }

    private double ticksPerSecondToRpm(double ticksPerSecond) {
        return ticksPerSecond * 60.0 / TICKS_PER_REV;
    }

    @Override
    public void stop() {
        pollenShooter.setPower(0);
        nectarShooter.setPower(0);
        transfer.setPower(0);
    }
}