package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "Shooter")
public class FlywheelHoodTeleOp extends OpMode {
    private static final int SPEED_STEP = 100; // encoder ticks per second
    private static final int HOOD_STEP = 5;    // degrees
    private static final int MIDDLE_STEP_PERCENT = 1;
    private static final double HOOD_CENTER = 0.50;

    // Calibrate for your linkage. Assumes a direct-drive, 270-degree servo range.
    private static final double HOOD_DEGREES_PER_UNIT = 270.0;

    private DcMotorEx flywheel;
    private Servo hood;
    private Servo middle;

    private int middlePercent;
    private int targetSpeed;
    private int maxSpeed;
    private int hoodOffsetDegrees;
    private int maxHoodOffset;

    @Override
    public void init() {
        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        hood = hardwareMap.get(Servo.class, "hood");
        middle = hardwareMap.get(Servo.class, "middle");

        flywheel.setDirection(DcMotor.Direction.REVERSE);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setVelocity(0);

        // Keep speed targets on whole 100-tick/s steps.
        int ratedSpeed = (int) flywheel.getMotorType().getAchieveableMaxTicksPerSecond();
        maxSpeed = (ratedSpeed / SPEED_STEP) * SPEED_STEP;

        // Stay within the existing hood limits of 0.40 to 0.60.
        maxHoodOffset = (int) (0.10 * HOOD_DEGREES_PER_UNIT / HOOD_STEP) * HOOD_STEP;
        hood.setPosition(HOOD_CENTER);

        middlePercent = 50;
        middle.setPosition(middlePercent / 100.0);
    }

    @Override
    public void loop() {
        if (gamepad1.dpadUpWasPressed()) targetSpeed += SPEED_STEP;
        if (gamepad1.dpadDownWasPressed()) targetSpeed -= SPEED_STEP;
        targetSpeed = Range.clip(targetSpeed, 0, maxSpeed);
        flywheel.setVelocity(targetSpeed);

        if (gamepad1.rightBumperWasPressed()) hoodOffsetDegrees += HOOD_STEP;
        if (gamepad1.leftBumperWasPressed()) hoodOffsetDegrees -= HOOD_STEP;
        hoodOffsetDegrees = Range.clip(hoodOffsetDegrees, -maxHoodOffset, maxHoodOffset);
        double hoodPosition = HOOD_CENTER + hoodOffsetDegrees / HOOD_DEGREES_PER_UNIT;
        hood.setPosition(hoodPosition);

        if (gamepad1.dpadRightWasPressed()) middlePercent += MIDDLE_STEP_PERCENT;
        if (gamepad1.dpadLeftWasPressed()) middlePercent -= MIDDLE_STEP_PERCENT;
        middlePercent = Range.clip(middlePercent, 0, 100);
        middle.setPosition(middlePercent / 100.0);

        telemetry.addData("Flywheel target", "%d ticks/s", targetSpeed);
        telemetry.addData("Flywheel measured", "%.0f ticks/s", flywheel.getVelocity());
        telemetry.addData("Hood target", "%+d° from center (%.3f)", hoodOffsetDegrees, hoodPosition);
        telemetry.addData("Middle servo target", "%d%%", middlePercent);
        telemetry.update();
    }

    @Override
    public void stop() {
        if (flywheel != null) flywheel.setPower(0);
    }
}