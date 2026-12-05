package org.firstinspires.ftc.teamcode;

import android.content.Context;
import android.content.SharedPreferences;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import java.util.List;

@TeleOp(name = "Turret, Shooters and Hoods")
public class TurretShooterTeleOp extends OpMode {
    private static final double TURRET_MIN = 0.47, TURRET_MAX = 0.53;
    private static final double HOOD_MIN = 0.45, HOOD_MAX = 0.55;
    private static final double TURN_STEP = 0.0031, HOOD_STEP = 0.0185;
    private static final int SPEED_STEP = 100; // Encoder ticks per second.
    private static final double[] TAG_OFFSETS = {-6.5, -2.75, 2.75, 6.5}; // Inches.

    private Servo turret, pollenHood, nectarHood;
    private DcMotorEx pollen, nectar;
    private DcMotor transfer;
    private Limelight3A camera;
    private SharedPreferences shots;
    private final ElapsedTime turnTimer = new ElapsedTime(), jogTimer = new ElapsedTime();
    private final ElapsedTime frameAge = new ElapsedTime();
    private double frameStamp = Double.NaN, aimedStamp = Double.NaN;
    private double turretPos = 0.5, pollenPos = 0.5, nectarPos = 0.5;
    private int pollenSpeed, nectarSpeed, pollenMax, nectarMax, lastJog;
    private boolean autoSpeed, blue = true;
    private String status = "Manual";

    @Override
    public void init() {
        turret = hardwareMap.get(Servo.class, "turretTurner");
        pollenHood = hardwareMap.get(Servo.class, "pollenHood");
        nectarHood = hardwareMap.get(Servo.class, "nectarHood");
        turret.setDirection(Servo.Direction.REVERSE);
        pollenHood.setDirection(Servo.Direction.REVERSE);
        nectarHood.setDirection(Servo.Direction.REVERSE);

        pollen = hardwareMap.get(DcMotorEx.class, "pollenShooter");
        nectar = hardwareMap.get(DcMotorEx.class, "nectarShooter");
        pollenMax = setupWheel(pollen);
        nectarMax = setupWheel(nectar);

        transfer = hardwareMap.get(DcMotor.class, "transfer");
        transfer.setPower(0);
        transfer.setDirection(DcMotor.Direction.REVERSE);
        transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        shots = hardwareMap.appContext.getSharedPreferences(
                "thecows.biobuzz.shots.v1", Context.MODE_PRIVATE);
        camera = hardwareMap.tryGet(Limelight3A.class, "limelight");
        if (camera != null) {
            camera.pipelineSwitch(0);
            camera.start();
        }
    }

    @Override
    public void init_loop() {
        if (gamepad2.dpad_left) blue = true;
        if (gamepad2.dpad_right) blue = false;
        telemetry.addData("Alliance (G2 left/right)", blue ? "Blue" : "Red");
        telemetry.addData("Limelight", camera == null ? "Manual controls available" : "Configured");
        telemetry.update();
    }

    @Override
    public void start() {
        turret.setPosition(turretPos);
        pollenHood.setPosition(pollenPos);
        nectarHood.setPosition(nectarPos);
        // Consume buttons held during alliance selection.
        gamepad2.dpadLeftWasPressed();
        gamepad2.dpadRightWasPressed();
        gamepad2.xWasPressed();
    }

    @Override
    public void loop() {
        Target target = readTarget();
        double blend = shotFraction(target);
        updateServos(target, blend);
        updateWheels(blend);
        teachShot(target);

        int jog = direction(gamepad2.right_bumper, gamepad2.left_bumper);
        if (jog != lastJog) jogTimer.reset();
        lastJog = jog;
        transfer.setPower(jogTimer.seconds() < 0.5 ? jog * 0.30 : 0);

        telemetry.addData("Shooter control", status);
        telemetry.addData("Pollen command / measured", "%d / %.0f ticks/s", pollenSpeed, pollen.getVelocity());
        telemetry.addData("Nectar command / measured", "%d / %.0f ticks/s", nectarSpeed, nectar.getVelocity());
        telemetry.addData("Turret / pollen hood / nectar hood", "%.4f / %.4f / %.4f",
                turretPos, pollenPos, nectarPos);
        if (target != null) telemetry.addData("Hive range", "%.2f m", target.range);
        telemetry.update();
    }

    private void updateWheels(double blend) {
        int p = direction(gamepad2.dpadUpWasPressed(), gamepad2.dpadDownWasPressed());
        int n = direction(gamepad2.dpadRightWasPressed(), gamepad2.dpadLeftWasPressed());
        boolean x = gamepad2.xWasPressed();

        if (gamepad2.b) {
            stopWheels("Stopped");
        } else if (p != 0 || n != 0) {
            autoSpeed = false;
            pollenSpeed = Math.max(0, Math.min(pollenMax, pollenSpeed + p * SPEED_STEP));
            nectarSpeed = Math.max(0, Math.min(nectarMax, nectarSpeed + n * SPEED_STEP));
            status = "Manual";
        } else if (x || autoSpeed) {
            double pRpm = interpolate(".pRpm", blend);
            double nRpm = interpolate(".nRpm", blend);
            int pTicks = rpmToTicks(pollen, pRpm);
            int nTicks = rpmToTicks(nectar, nRpm);
            if (pTicks <= 0 || nTicks <= 0 || pTicks > pollenMax || nTicks > nectarMax) {
                stopWheels("Auto unavailable: check tag view, near/far shots and motor models");
            } else {
                autoSpeed = true;
                pollenSpeed = pTicks;
                nectarSpeed = nTicks;
                status = "Auto speed";
            }
        }
        if (pollenSpeed == 0) pollen.setPower(0); else pollen.setVelocity(pollenSpeed);
        if (nectarSpeed == 0) nectar.setPower(0); else nectar.setVelocity(nectarSpeed);
    }

    private void updateServos(Target target, double blend) {
        int turn = direction(gamepad2.right_trigger > 0.15, gamepad2.left_trigger > 0.15);
        int p = direction(gamepad1.dpadUpWasPressed(), gamepad1.dpadDownWasPressed());
        int n = direction(gamepad1.dpadRightWasPressed(), gamepad1.dpadLeftWasPressed());
        if (turn != 0 && turnTimer.milliseconds() >= 20) {
            turretPos += turn * TURN_STEP;
            turnTimer.reset();
        }
        pollenPos += p * HOOD_STEP;
        nectarPos += n * HOOD_STEP;

        if (gamepad2.a && target != null && turn == 0 && p == 0 && n == 0) {
            if (frameStamp != aimedStamp && Math.abs(target.yaw) > 1.0) {
                turretPos += limit(target.yaw * 0.00065, -TURN_STEP, TURN_STEP);
                aimedStamp = frameStamp;
            }
            // The team's v1 shot profile stores hood positions in FORWARD coordinates.
            double pSaved = interpolate(".pollen", blend);
            double nSaved = interpolate(".nectar", blend);
            if (Double.isFinite(pSaved) && Double.isFinite(nSaved)) {
                pollenPos = 1 - pSaved;
                nectarPos = 1 - nSaved;
            }
        }
        turretPos = limit(turretPos, TURRET_MIN, TURRET_MAX);
        pollenPos = limit(pollenPos, HOOD_MIN, HOOD_MAX);
        nectarPos = limit(nectarPos, HOOD_MIN, HOOD_MAX);
        turret.setPosition(turretPos);
        pollenHood.setPosition(pollenPos);
        nectarHood.setPosition(nectarPos);
    }

    private void teachShot(Target target) {
        boolean near = gamepad2.leftStickButtonWasPressed();
        boolean far = gamepad2.rightStickButtonWasPressed();
        if (!gamepad2.y || near == far) return;
        if (gamepad2.a || autoSpeed || target == null || pollenSpeed <= 0 || nectarSpeed <= 0) {
            status = "Teach with both manual wheels running and a visible hive";
            return;
        }
        double pTicks = pollen.getMotorType().getTicksPerRev();
        double nTicks = nectar.getMotorType().getTicksPerRev();
        if (!(pTicks > 0 && nTicks > 0)) return;
        String key = near ? "near" : "far";
        float other = shots.getFloat(near ? "far.range" : "near.range", Float.NaN);
        if (Float.isFinite(other) && (near ? other - target.range : target.range - other) < 0.10) {
            status = "Far shot must be at least 10 cm beyond near";
            return;
        }
        shots.edit().putFloat(key + ".range", (float) target.range)
                .putFloat(key + ".pRpm", (float) (pollenSpeed * 60.0 / pTicks))
                .putFloat(key + ".nRpm", (float) (nectarSpeed * 60.0 / nTicks))
                .putFloat(key + ".pollen", (float) (1 - pollenPos))
                .putFloat(key + ".nectar", (float) (1 - nectarPos)).apply();
        status = "Saved " + key + " shot";
    }

    private double shotFraction(Target target) {
        if (target == null) return Double.NaN;
        double near = shots.getFloat("near.range", Float.NaN);
        double far = shots.getFloat("far.range", Float.NaN);
        if (!(far >= near + 0.10) || target.range < near - 0.01 || target.range > far + 0.01)
            return Double.NaN;
        return limit((target.range - near) / (far - near), 0, 1);
    }

    private double interpolate(String key, double fraction) {
        if (!Double.isFinite(fraction)) return Double.NaN;
        double near = shots.getFloat("near" + key, Float.NaN);
        double far = shots.getFloat("far" + key, Float.NaN);
        return near + fraction * (far - near);
    }

    private static class Target {
        final double range, yaw;
        Target(double x, double z) {
            range = Math.hypot(x, z);
            yaw = Math.toDegrees(Math.atan2(x, z));
        }
    }

    private Target readTarget() {
        if (camera == null) return null;
        LLResult frame = camera.getLatestResult();
        if (frame == null || !frame.isValid() || frame.getPipelineIndex() != 0
                || frame.getStaleness() < 0 || frame.getStaleness() > 180) return null;
        double stamp = frame.getTimestamp();
        if (!Double.isFinite(stamp) || stamp <= 0) return null;
        if (stamp != frameStamp) {
            frameStamp = stamp;
            frameAge.reset();
        }
        if (frameAge.milliseconds() > 180) return null;
        List<FiducialResult> tags = frame.getFiducialResults();
        if (tags == null) return null;
        int firstId = blue ? 38 : 30;
        Target a = hive(tags, firstId), b = hive(tags, firstId + 4);
        if (a == null) return b;
        return b != null && b.range < a.range ? b : a;
    }

    private static Target hive(List<FiducialResult> tags, int firstId) {
        Position left = null, right = null;
        int l = 2, r = 1;
        for (FiducialResult tag : tags) {
            int i = tag.getFiducialId() - firstId;
            if (i < 0 || i > 3 || tag.getTargetPoseCameraSpace() == null) continue;
            Position p = tag.getTargetPoseCameraSpace().getPosition();
            if (p == null || !Double.isFinite(p.x) || !Double.isFinite(p.y)
                    || !(p.z >= 0.10 && p.z <= 5.3)) continue;
            if (i < l) { l = i; left = p; }
            if (i > r) { r = i; right = p; }
        }
        if (left == null || right == null) return null;
        double spread = Math.atan2(right.x, right.z) - Math.atan2(left.x, left.z);
        if (spread < Math.toRadians(0.6)) return null;
        double dx = right.x - left.x, dy = right.y - left.y, dz = right.z - left.z;
        double span = TAG_OFFSETS[r] - TAG_OFFSETS[l];
        double expected = span * 0.0254;
        if (Math.abs(Math.sqrt(dx * dx + dy * dy + dz * dz) - expected) > expected * 0.35)
            return null;
        double f = -TAG_OFFSETS[l] / span;
        Target target = new Target(left.x + f * dx, left.z + f * dz);
        return target.range >= 0.15 && target.range <= 5.3 ? target : null;
    }

    private static int setupWheel(DcMotorEx motor) {
        motor.setPower(0);
        motor.setDirection(DcMotor.Direction.REVERSE);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        return Math.max(0, (int) motor.getMotorType().getAchieveableMaxTicksPerSecond());
    }

    private static int rpmToTicks(DcMotorEx motor, double rpm) {
        double rate = rpm * motor.getMotorType().getTicksPerRev() / 60.0;
        return Double.isFinite(rate) && rate > 0 ? (int) Math.round(rate) : 0;
    }

    private static int direction(boolean positive, boolean negative) {
        return (positive ? 1 : 0) - (negative ? 1 : 0);
    }

    private static double limit(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    private void stopWheels(String reason) {
        pollenSpeed = nectarSpeed = 0;
        autoSpeed = false;
        status = reason;
    }

    @Override
    public void stop() {
        if (pollen != null) pollen.setPower(0);
        if (nectar != null) nectar.setPower(0);
        if (transfer != null) transfer.setPower(0);
        if (camera != null) camera.stop();
    }
}