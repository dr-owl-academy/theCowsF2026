package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple.Direction;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@TeleOp(name = "Cows BioBuzz TeleOp", group = "Cows")
public class CowsTeleop extends OpMode {
    private static final double SLAP_DOWN = 0.67;
    private static final double SLAP_UP = 1.00;
    private static final double JIGGLE_STEP = 0.005;
    private static final double JIGGLE_SECONDS = 0.20;
    private static final double HOOD_STEP = 0.0185;
    private static final double TURRET_STEP = 0.0062;
    private static final int SPEED_STEP = 200; // ticks/s

    private Follower follower;
    private DcMotor intake, transfer;
    private DcMotorEx pollenShooter, nectarShooter;
    private Servo leftIntakeS, rightIntakeS, pollenHood, nectarHood, turretTurner;

    private boolean holding, flywheelsOn, flywheelReversed, jiggling, autoAimRequested;
    private final ElapsedTime jiggleTimer = new ElapsedTime();
    private double slapTarget = SLAP_UP;
    private double pollenPos = 0.5, nectarPos = 0.5, turretPos = 0.5;
    private int pollenTps = 2400; // About 5000 RPM
    private int nectarTps = 1733; // About 3714 RPM

    @Override
    public void init() {
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(new Pose(0, 0, 0));

        intake = hardwareMap.get(DcMotor.class, "intake");
        transfer = hardwareMap.get(DcMotor.class, "transfer");
        intake.setDirection(Direction.FORWARD);
        transfer.setDirection(Direction.REVERSE);
        for (DcMotor motor : new DcMotor[]{intake, transfer}) {
            motor.setPower(0);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        pollenShooter = hardwareMap.get(DcMotorEx.class, "pollenShooter");
        nectarShooter = hardwareMap.get(DcMotorEx.class, "nectarShooter");
        for (DcMotorEx motor : new DcMotorEx[]{pollenShooter, nectarShooter}) {
            motor.setDirection(Direction.REVERSE);
            motor.setPower(0);
            motor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        leftIntakeS = hardwareMap.get(Servo.class, "leftIntakeS");
        rightIntakeS = hardwareMap.get(Servo.class, "rightIntakeS");
        leftIntakeS.setDirection(Servo.Direction.REVERSE);
        rightIntakeS.setDirection(Servo.Direction.FORWARD);
        pollenHood = hardwareMap.get(Servo.class, "pollenHood");
        nectarHood = hardwareMap.get(Servo.class, "nectarHood");
        turretTurner = hardwareMap.get(Servo.class, "turretTurner");

        // Set initial servo positions during init
        setSlapdown(slapTarget);
        pollenHood.setPosition(pollenPos);
        nectarHood.setPosition(nectarPos);
        turretTurner.setPosition(turretPos);

        telemetry.addLine("Ready. Auto-aim is a placeholder.");
    }

    @Override
    public void start() {
        gamepad1.resetEdgeDetection();
        gamepad2.resetEdgeDetection();
        follower.startTeleopDrive();
    }

    @Override
    public void loop() {
        drive();

        intake.setPower(gamepad1.right_trigger - gamepad1.left_trigger);
        transfer.setPower(triggerPower(gamepad2.right_trigger, gamepad2.left_trigger));

        updateSlapdown();
        updateAimControls();
        updateFlywheels();

        telemetry.addData("Drive", holding ? "Holding field pose" : "Robot-centric");
        telemetry.addData("Slapdown", jiggling ? "Jiggling" : "Manual");
        telemetry.addData("Hood targets", "Pollen %.4f | Nectar %.4f", pollenPos, nectarPos);
        telemetry.addData("Turret target", "%.4f", turretPos);
        telemetry.addData("Flywheels", flywheelsOn ? (flywheelReversed ? "Enabled (Reversed)" : "Enabled (Forward)") : "Off");
        reportSpeed("Pollen", pollenTps, pollenShooter.getVelocity());
        reportSpeed("Nectar", nectarTps, nectarShooter.getVelocity());
        if (autoAimRequested) telemetry.addLine("Auto-aim pending. Use manual aim.");
        telemetry.update();
    }

    private void drive() {
        if (gamepad1.bWasPressed()) {
            holding = !holding;
            if (holding) follower.holdPoint(follower.getPose());
            else follower.startTeleopDrive();
        }
        if (!holding) {
            follower.setTeleOpDrive(-gamepad1.left_stick_y, -gamepad1.left_stick_x,
                    -gamepad1.right_stick_x, true);
        }
        follower.update();
    }

    private double triggerPower(float forward, float reverse) {
        return Range.clip(forward - reverse, -1.0, 1.0);
    }

    private void updateSlapdown() {
        if (gamepad1.aWasPressed()) {
            setSlapdown(slapTarget == SLAP_UP ? SLAP_UP - JIGGLE_STEP : SLAP_DOWN + JIGGLE_STEP);
            jiggleTimer.reset();
            jiggling = true;
        }
        if (gamepad1.rightBumperWasPressed()) {
            slapTarget = SLAP_UP;
            setSlapdown(slapTarget);
            jiggling = false;
        }
        if (gamepad1.leftBumperWasPressed()) {
            slapTarget = SLAP_DOWN;
            setSlapdown(slapTarget);
            jiggling = false;
        }
        if (jiggling && jiggleTimer.seconds() >= JIGGLE_SECONDS) {
            setSlapdown(slapTarget);
            jiggling = false;
        }
    }

    private void setSlapdown(double position) {
        leftIntakeS.setPosition(position);
        rightIntakeS.setPosition(position);
    }

    private void updateAimControls() {
        if (gamepad2.aWasPressed()) autoAimRequested = true; // Future auto-aim.

        if (gamepad1.dpadUpWasPressed()) pollenPos = stepServo(pollenHood, pollenPos, HOOD_STEP);
        if (gamepad1.dpadDownWasPressed()) pollenPos = stepServo(pollenHood, pollenPos, -HOOD_STEP);
        if (gamepad1.dpadRightWasPressed()) nectarPos = stepServo(nectarHood, nectarPos, HOOD_STEP);
        if (gamepad1.dpadLeftWasPressed()) nectarPos = stepServo(nectarHood, nectarPos, -HOOD_STEP);

        if (gamepad2.rightBumperWasPressed()) turretPos = stepServo(turretTurner, turretPos, -TURRET_STEP);
        if (gamepad2.leftBumperWasPressed()) turretPos = stepServo(turretTurner, turretPos, TURRET_STEP);
    }

    private double stepServo(Servo servo, double position, double step) {
        position = Range.clip(position + step, 0, 1);
        servo.setPosition(position);
        return position;
    }

    private void updateFlywheels() {
        if (gamepad2.dpadUpWasPressed()) pollenTps += SPEED_STEP;
        if (gamepad2.dpadDownWasPressed()) pollenTps = Math.max(0, pollenTps - SPEED_STEP);
        if (gamepad2.dpadRightWasPressed()) nectarTps += SPEED_STEP;
        if (gamepad2.dpadLeftWasPressed()) nectarTps = Math.max(0, nectarTps - SPEED_STEP);

        // Toggle flywheels On/Off with X
        if (gamepad2.xWasPressed()) {
            flywheelsOn = !flywheelsOn;
        }

        // Toggle flywheel direction (Forward/Reverse) with Y
        if (gamepad2.yWasPressed()) {
            flywheelReversed = !flywheelReversed;
        }

        setFlywheel(pollenShooter, pollenTps);
        setFlywheel(nectarShooter, nectarTps);
    }

    private void setFlywheel(DcMotorEx motor, int targetTps) {
        if (flywheelsOn && targetTps > 0) {
            // Apply negative velocity if reversed
            motor.setVelocity(flywheelReversed ? -targetTps : targetTps);
        } else {
            motor.setPower(0);
        }
    }

    private void reportSpeed(String name, int target, double actual) {
        telemetry.addData(name + " preset / actual", "%d / %.0f ticks/s | %.0f / %.0f RPM",
                target, actual, target * 60.0 / 28.0, actual * 60.0 / 28.0);
    }

    @Override
    public void stop() {
        follower.breakFollowing();
        intake.setPower(0);
        transfer.setPower(0);
        pollenShooter.setPower(0);
        nectarShooter.setPower(0);
    }
}