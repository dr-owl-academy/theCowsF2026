package org.firstinspires.ftc.teamcode.pedroPathing;

import android.content.Context;
import android.content.SharedPreferences;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import java.util.List;

/**
 * The Cows | BIOBUZZ. Uses the team's Pedro Constants and Pinpoint localizer.
 *
 * Before START: G2 D-pad left = blue (default), right = red.
 * G1: left stick drives, right X turns, B holds the chassis pose while held.
 *     RT/LT intake/eject; RB/LB stow/deploy slapdown; A jiggles once and returns.
 *     D-pad up/down trims pollen hood, right/left trims nectar hood.
 * G2: RB/LB run transfer up/down; RT/LT rotate turret clockwise/counterclockwise.
 *     D-pad up/down trims pollen RPM, right/left trims nectar RPM. Tap for one step.
 *     Hold A to track an upright alliance CELL with the turret and both hoods.
 *     Tap X to spin both flywheels at their calibrated speeds for the current range.
 *     X works with A pressed or released. B stops both wheels and takes priority.
 *     If the target is lost or leaves the taught range, tap X again after reacquiring.
 *
 * Practice setup: check servo limits, mounting directions, and both shooter encoders.
 * Aim assumes an upright, level, turret-mounted Limelight aligned with the launchers.
 * Set pipeline 0 to 3D AprilTags, family 36h11, tag edge 3.25 in (82.55 mm).
 * At a near practice shot, click G2 left stick to run the D-pad-selected RPMs.
 * Adjust turret, hoods and RPMs to score both pieces. Hold G2 Y and click left stick
 * to save. Repeat farther away, using Y + right stick. Measurements survive STOP.
 * Distances are camera-to-cluster, so teach them with the match camera mount.
 */
@TeleOp(name = "The Cows | BioBuzz FSM", group = "The Cows")
public class BioBuzzTeleOp extends OpMode {
    private final Gamepad g1 = new Gamepad(), g2 = new Gamepad();
    private final Gamepad p1 = new Gamepad(), p2 = new Gamepad();
    private boolean blueAlliance = true;

    @Override public void init() {
        initDriveAndCollection();
        initFlywheels();
        initAim();
        initVision();
        showSetup();
    }

    @Override public void init_loop() {
        if (gamepad2.dpad_left != gamepad2.dpad_right) blueAlliance = gamepad2.dpad_left;
        showSetup();
    }

    private void showSetup() {
        telemetry.addData("Alliance", "%s | G2 D-pad left BLUE, right RED", blueAlliance ? "BLUE" : "RED");
        telemetry.addData("Vision", visionStatus);
        telemetry.addData("Shot calibration", hasProfile() ? "Near and far saved" : "Teach near and far with G2 Y + L3/R3");
        telemetry.addLine("Check servo travel and shooter directions before field use.");
    }

    @Override public void start() {
        g1.copy(gamepad1);
        g2.copy(gamepad2);
        startDriveAndCollection();
        turret.setPosition(turretPos);
        pollenHood.setPosition(pollenPos);
        nectarHood.setPosition(nectarPos);
        lastTurretTime = getRuntime();
    }

    @Override public void loop() {
        p1.copy(g1);
        p2.copy(g2);
        g1.copy(gamepad1);
        g2.copy(gamepad2);
        double now = getRuntime();
        updateDriveAndCollection(now);
        Target target = readTarget(blueAlliance);
        Shot rangeShot = target == null ? null : shotAt(target.distanceM);
        updateAim(target, rangeShot, now);
        updateFlywheels(rangeShot, now);
        teachShot(target);
        addDriveTelemetry();
        addAimTelemetry(target);
        addFlywheelTelemetry();
    }

    @Override public void stop() {
        stopFlywheels();
        stopDriveAndCollection();
        stopVision();
    }

    // Starting limits only. Set each servo's direction and usable travel on the robot.
    // FORWARD means increasing position raises that hood or turns the turret clockwise.
    private static final Servo.Direction TURRET_DIRECTION = Servo.Direction.FORWARD;
    private static final Servo.Direction POLLEN_HOOD_DIRECTION = Servo.Direction.FORWARD;
    private static final Servo.Direction NECTAR_HOOD_DIRECTION = Servo.Direction.FORWARD;
    private static final double TURRET_MIN = 0.30, TURRET_MAX = 0.70, TURRET_HOME = 0.50;
    private static final double POLLEN_MIN = 0.40, POLLEN_MAX = 0.60, POLLEN_HOME = 0.50;
    private static final double NECTAR_MIN = 0.40, NECTAR_MAX = 0.60, NECTAR_HOME = 0.50;
    private static final double HOOD_STEP = 0.0185, TURRET_STEP = 0.0031;
    private static final double TRIGGER_THRESHOLD = 0.10, TURRET_STEP_INTERVAL = 0.02;
    private static final double YAW_TOLERANCE_DEG = 1.0, AIM_GAIN_PER_DEG = 0.00065;
    private static final double AIM_YAW_OFFSET_DEG = 0.0; // Tune crosshair-to-shot offset.

    private enum AimState { IDLE, turretClockwise, turretCounterclockwise, autoaim }
    private enum HoodState { IDLE, pollen_hood_up, pollen_hood_down, nectar_hood_up, nectar_hood_down }
    private AimState aimState = AimState.IDLE;
    private HoodState pollenTrim = HoodState.IDLE, nectarTrim = HoodState.IDLE;
    private Servo turret, pollenHood, nectarHood;
    private double turretPos = TURRET_HOME, pollenPos = POLLEN_HOME, nectarPos = NECTAR_HOME;
    private double lastTurretTime, lastAimFrame = Double.NaN;
    private String aimMessage = "Manual";
    private String teachMessage = "";
    private SharedPreferences settings;
    private Shot nearShot, farShot;

    private void initAim() {
        turret = hardwareMap.get(Servo.class, "turret");
        pollenHood = hardwareMap.get(Servo.class, "pollenHood");
        nectarHood = hardwareMap.get(Servo.class, "nectarHood");
        turret.setDirection(TURRET_DIRECTION);
        pollenHood.setDirection(POLLEN_HOOD_DIRECTION);
        nectarHood.setDirection(NECTAR_HOOD_DIRECTION);
        settings = hardwareMap.appContext.getSharedPreferences("thecows.biobuzz.shots.v1", Context.MODE_PRIVATE);
        nearShot = Shot.load(settings, "near");
        farShot = Shot.load(settings, "far");
    }

    private void updateAim(Target target, Shot rangeShot, double now) {
        boolean clockwise = g2.right_trigger > TRIGGER_THRESHOLD;
        boolean counter = g2.left_trigger > TRIGGER_THRESHOLD;
        boolean hoodInput = g1.dpad_up || g1.dpad_down || g1.dpad_right || g1.dpad_left;
        double dt = Range.clip(now - lastTurretTime, 0, 0.04);
        lastTurretTime = now;

        // Any manual aim input owns the servos for this iteration.
        if (g2.a && !clockwise && !counter && !hoodInput) {
            aimState = AimState.autoaim;
            pollenTrim = nectarTrim = HoodState.IDLE;
            if (target == null) {
                aimMessage = visionStatus;
                return;
            }
            double error = target.yawRightDegrees - AIM_YAW_OFFSET_DEG;
            if (target.frameTimestamp != lastAimFrame) {
                lastAimFrame = target.frameTimestamp;
                if (Math.abs(error) > YAW_TOLERANCE_DEG) {
                    moveTurret(Range.clip(error * AIM_GAIN_PER_DEG, -TURRET_STEP, TURRET_STEP));
                }
            }
            if (rangeShot != null) {
                setHoods(rangeShot.pollen, rangeShot.nectar);
                aimMessage = Math.abs(error) <= YAW_TOLERANCE_DEG ? "Yaw aligned, hoods set" : "Tracking";
            } else {
                aimMessage = hasProfile() ? "Turret tracking; outside taught hood range" : "Turret tracking; teach hood points";
            }
            return;
        }

        aimState = AimState.IDLE;
        aimMessage = "Manual";
        if (clockwise != counter) {
            aimState = clockwise ? AimState.turretClockwise : AimState.turretCounterclockwise;
            double step = TURRET_STEP * dt / TURRET_STEP_INTERVAL;
            moveTurret(clockwise ? step : -step);
        }

        pollenTrim = HoodState.IDLE;
        nectarTrim = HoodState.IDLE;
        if (g1.dpad_up != g1.dpad_down) {
            if (g1.dpad_up && !p1.dpad_up) pollenTrim = HoodState.pollen_hood_up;
            if (g1.dpad_down && !p1.dpad_down) pollenTrim = HoodState.pollen_hood_down;
        }
        if (g1.dpad_right != g1.dpad_left) {
            if (g1.dpad_right && !p1.dpad_right) nectarTrim = HoodState.nectar_hood_up;
            if (g1.dpad_left && !p1.dpad_left) nectarTrim = HoodState.nectar_hood_down;
        }
        double p = pollenPos, n = nectarPos;
        switch (pollenTrim) {
            case pollen_hood_up: p += HOOD_STEP; break;
            case pollen_hood_down: p -= HOOD_STEP; break;
            default: break;
        }
        switch (nectarTrim) {
            case nectar_hood_up: n += HOOD_STEP; break;
            case nectar_hood_down: n -= HOOD_STEP; break;
            default: break;
        }
        if (p != pollenPos || n != nectarPos) setHoods(p, n);
    }

    private void moveTurret(double delta) {
        turretPos = Range.clip(turretPos + delta, TURRET_MIN, TURRET_MAX);
        turret.setPosition(turretPos);
    }

    private void setHoods(double pollen, double nectar) {
        pollenPos = Range.clip(pollen, POLLEN_MIN, POLLEN_MAX);
        nectarPos = Range.clip(nectar, NECTAR_MIN, NECTAR_MAX);
        pollenHood.setPosition(pollenPos);
        nectarHood.setPosition(nectarPos);
    }

    private static class Shot {
        final double range, pollen, nectar, pollenRpm, nectarRpm;

        Shot(double range, double pollen, double nectar, double pollenRpm, double nectarRpm) {
            this.range = range;
            this.pollen = pollen;
            this.nectar = nectar;
            this.pollenRpm = pollenRpm;
            this.nectarRpm = nectarRpm;
        }

        static Shot load(SharedPreferences prefs, String key) {
            if (!prefs.contains(key + ".range")) return null;
            return new Shot(prefs.getFloat(key + ".range", 0), prefs.getFloat(key + ".pollen", 0),
                    prefs.getFloat(key + ".nectar", 0), prefs.getFloat(key + ".pRpm", 0),
                    prefs.getFloat(key + ".nRpm", 0));
        }

        void save(SharedPreferences prefs, String key) {
            prefs.edit().putFloat(key + ".range", (float) range).putFloat(key + ".pollen", (float) pollen)
                    .putFloat(key + ".nectar", (float) nectar).putFloat(key + ".pRpm", (float) pollenRpm)
                    .putFloat(key + ".nRpm", (float) nectarRpm).apply();
        }
    }

    private boolean hasProfile() {
        return nearShot != null && farShot != null && farShot.range >= nearShot.range + 0.10;
    }

    private Shot shotAt(double meters) {
        if (!hasProfile() || meters < nearShot.range - 0.01 || meters > farShot.range + 0.01) return null;
        // Allow 1 cm of endpoint noise; never extrapolate servo positions or RPM.
        double f = Range.clip((meters - nearShot.range) / (farShot.range - nearShot.range), 0, 1);
        return new Shot(meters, lerp(nearShot.pollen, farShot.pollen, f),
                lerp(nearShot.nectar, farShot.nectar, f),
                lerp(nearShot.pollenRpm, farShot.pollenRpm, f),
                lerp(nearShot.nectarRpm, farShot.nectarRpm, f));
    }

    private static double lerp(double low, double high, double f) {
        return low + (high - low) * f;
    }

    private void teachShot(Target target) {
        boolean near = g2.left_stick_button && !p2.left_stick_button;
        boolean far = g2.right_stick_button && !p2.right_stick_button;
        if (!g2.y || near == far) return;
        if (g2.a || revState == SpeedState.autovelocity || target == null
                || pollenWheel.manualRpm <= 0 || nectarWheel.manualRpm <= 0) {
            teachMessage = "Use manual aiming and RPMs, then center a visible upright tag pair";
            return;
        }
        Shot other = near ? farShot : nearShot;
        if (other != null && (near ? other.range - target.distanceM : target.distanceM - other.range) < 0.10) {
            teachMessage = "Far sample must be at least 10 cm beyond near";
            return;
        }
        Shot shot = new Shot(target.distanceM, pollenPos, nectarPos, pollenWheel.manualRpm, nectarWheel.manualRpm);
        if (near) nearShot = shot;
        else farShot = shot;
        shot.save(settings, near ? "near" : "far");
        teachMessage = near ? "Saved near shot" : "Saved far shot";
    }

    private void addAimTelemetry(Target target) {
        telemetry.addData("Aim", "%s | %s", aimState, aimMessage);
        if (target == null) telemetry.addData("CELL", visionStatus);
        else telemetry.addData("CELL", "%d-%d | %.2f m | yaw %+.1f deg",
                target.firstId, target.firstId + 3, target.distanceM, target.yawRightDegrees);
        telemetry.addData("Servo positions", "turret %.4f | pollen %.4f | nectar %.4f", turretPos, pollenPos, nectarPos);
        if (!teachMessage.isEmpty()) telemetry.addData("Calibration", teachMessage);
    }

    // Bench settings. Measure all four positions on the assembled, mirrored slapdown.
    private static final double SLAP_LEFT_UP = 0.55;
    private static final double SLAP_RIGHT_UP = 0.45;
    private static final double SLAP_LEFT_DOWN = 0.45;
    private static final double SLAP_RIGHT_DOWN = 0.55;
    private static final double JIGGLE_TRAVEL_FRACTION = 0.30;
    private static final double JIGGLE_OUT_SECONDS = 0.15;
    private static final double SLAP_SETTLE_SECONDS = 0.25;
    private static final double INTAKE_POWER = 0.70;
    private static final double TRANSFER_POWER = 0.65;
    private static final double INTAKE_TRIGGER_DEADBAND = 0.08;

    private enum IntakeState { IDLE, intake, outtake }
    private enum TransferState { IDLE, transferUp, transferDown }
    private enum SlapState { IDLE, slapdownUp, slapdownDown, slapdownJiggle, done }

    private Follower follower;
    private DcMotor intakeMotor, transferMotor;
    private Servo leftIntakeServo, rightIntakeServo;
    private IntakeState intakeState = IntakeState.IDLE;
    private TransferState transferState = TransferState.IDLE;
    private SlapState slapState = SlapState.IDLE;
    private boolean holdingDrivePose, slapPresetUp = true;
    private double slapStartedAt;

    private void initDriveAndCollection() {
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(new Pose());
        intakeMotor = hardwareMap.get(DcMotor.class, "intake");
        transferMotor = hardwareMap.get(DcMotor.class, "transfer");
        leftIntakeServo = hardwareMap.get(Servo.class, "leftIntakeS");
        rightIntakeServo = hardwareMap.get(Servo.class, "rightIntakeS");
        for (DcMotor motor : new DcMotor[]{intakeMotor, transferMotor}) {
            motor.setPower(0);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        // Positive motor power should collect / lift. Check both on the robot.
        intakeMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        transferMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        leftIntakeServo.setDirection(Servo.Direction.FORWARD);
        rightIntakeServo.setDirection(Servo.Direction.FORWARD);
    }

    private void startDriveAndCollection() {
        follower.startTeleopDrive(true);
        holdingDrivePose = false;
        slapPresetUp = true;
        setSlapPosition(1.0);
        slapState = SlapState.IDLE;
    }

    private void updateDriveAndCollection(double nowSec) {
        if (g1.b && !holdingDrivePose) {
            follower.updatePose();
            Pose pose = follower.getPose();
            follower.holdPoint(new Pose(pose.getX(), pose.getY(), pose.getHeading()));
            holdingDrivePose = true;
        } else if (!g1.b && holdingDrivePose) {
            follower.startTeleopDrive(true);
            holdingDrivePose = false;
        }
        if (!holdingDrivePose) {
            follower.setTeleOpDrive(-g1.left_stick_y, -g1.left_stick_x, -g1.right_stick_x, true);
        }
        follower.update();

        boolean collect = g1.right_trigger > INTAKE_TRIGGER_DEADBAND;
        boolean eject = g1.left_trigger > INTAKE_TRIGGER_DEADBAND;
        if (collect == eject) intakeState = IntakeState.IDLE;
        else intakeState = collect ? IntakeState.intake : IntakeState.outtake;
        switch (intakeState) {
            case intake: intakeMotor.setPower(INTAKE_POWER * g1.right_trigger); break;
            case outtake: intakeMotor.setPower(-INTAKE_POWER * g1.left_trigger); break;
            default: intakeMotor.setPower(0);
        }

        if (g2.right_bumper == g2.left_bumper) transferState = TransferState.IDLE;
        else transferState = g2.right_bumper ? TransferState.transferUp : TransferState.transferDown;
        switch (transferState) {
            case transferUp: transferMotor.setPower(TRANSFER_POWER); break;
            case transferDown: transferMotor.setPower(-TRANSFER_POWER); break;
            default: transferMotor.setPower(0);
        }
        updateSlapdown(nowSec);
    }

    private void updateSlapdown(double nowSec) {
        // A new preset interrupts a jiggle. Opposing bumpers request no new action.
        if (g1.right_bumper && !g1.left_bumper && !p1.right_bumper) {
            slapPresetUp = true;
            slapState = SlapState.slapdownUp;
            slapStartedAt = nowSec;
        } else if (g1.left_bumper && !g1.right_bumper && !p1.left_bumper) {
            slapPresetUp = false;
            slapState = SlapState.slapdownDown;
            slapStartedAt = nowSec;
        } else if (g1.a && !p1.a && !g1.right_bumper && !g1.left_bumper) {
            slapState = SlapState.slapdownJiggle;
            slapStartedAt = nowSec;
        }

        double elapsed = nowSec - slapStartedAt;
        double home = slapPresetUp ? 1.0 : 0.0;
        switch (slapState) {
            case slapdownJiggle:
                double fraction = elapsed < JIGGLE_OUT_SECONDS ? JIGGLE_TRAVEL_FRACTION : 0.0;
                setSlapPosition(slapPresetUp ? 1.0 - fraction : fraction);
                if (elapsed >= JIGGLE_OUT_SECONDS + SLAP_SETTLE_SECONDS) slapState = SlapState.done;
                break;
            case slapdownUp:
            case slapdownDown:
                setSlapPosition(home);
                if (elapsed >= SLAP_SETTLE_SECONDS) slapState = SlapState.done;
                break;
            case done:
                slapState = SlapState.IDLE;
                break;
            case IDLE:
                break;
        }
    }

    // 0 is deployed, 1 is stowed. Interpolate within each servo's own measured endpoints.
    private void setSlapPosition(double fractionUp) {
        leftIntakeServo.setPosition(SLAP_LEFT_DOWN + fractionUp * (SLAP_LEFT_UP - SLAP_LEFT_DOWN));
        rightIntakeServo.setPosition(SLAP_RIGHT_DOWN + fractionUp * (SLAP_RIGHT_UP - SLAP_RIGHT_DOWN));
    }

    private void stopDriveAndCollection() {
        if (intakeMotor != null) intakeMotor.setPower(0);
        if (transferMotor != null) transferMotor.setPower(0);
        if (follower != null) follower.breakFollowing();
    }

    private void addDriveTelemetry() {
        telemetry.addData("Drive", holdingDrivePose ? "Holding pose (release B to drive)" : "Robot-centric");
        telemetry.addData("Intake / transfer", "%s / %s", intakeState, transferState);
        telemetry.addData("Slapdown", "%s (preset %s)", slapState, slapPresetUp ? "up" : "down");
    }

    // The controls sheet specifies steps of 100. Here one step is 100 motor-output RPM.
    // Confirm each direction and the motor model in Configure Robot before running.
    private static final DcMotorSimple.Direction POLLEN_DIRECTION = DcMotorSimple.Direction.FORWARD;
    private static final DcMotorSimple.Direction NECTAR_DIRECTION = DcMotorSimple.Direction.FORWARD;
    private static final double RPM_STEP = 100.0;
    private static final double ENCODER_GRACE_SEC = 1.0;

    private enum SpeedState {
        IDLE, pollen_speed_up, pollen_speed_down, nectar_speed_up, nectar_speed_down,
        autovelocity, manualVelocity, stop
    }

    private Flywheel pollenWheel, nectarWheel;
    private SpeedState revState = SpeedState.IDLE;
    private String revMessage = "X: distance-based RPM | left stick click: manual RPM";

    private static class Flywheel {
        final String name;
        final DcMotorEx motor;
        final double ticksPerRev, maxRpm;
        final boolean modelValid;
        double manualRpm, commandedRpm, measuredRpm;
        double stalledSince = Double.NaN;
        SpeedState trimState = SpeedState.IDLE;

        Flywheel(String name, DcMotorEx motor, DcMotorSimple.Direction direction) {
            this.name = name;
            this.motor = motor;
            motor.setPower(0);
            motor.setDirection(direction);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            MotorConfigurationType type = motor.getMotorType();
            modelValid = type != null
                    && !MotorConfigurationType.getUnspecifiedMotorType().getXmlTag().equals(type.getXmlTag())
                    && Double.isFinite(type.getTicksPerRev()) && type.getTicksPerRev() > 0
                    && Double.isFinite(type.getMaxRPM()) && type.getMaxRPM() > 0;
            ticksPerRev = modelValid ? type.getTicksPerRev() : 0;
            maxRpm = modelValid ? type.getMaxRPM() : 0;
        }

        void adjust(SpeedState state) {
            trimState = state;
            switch (state) {
                case pollen_speed_up:
                case nectar_speed_up:
                    manualRpm = Math.min(maxRpm, manualRpm + RPM_STEP);
                    break;
                case pollen_speed_down:
                case nectar_speed_down:
                    manualRpm = Math.max(0, manualRpm - RPM_STEP);
                    break;
                default:
                    break;
            }
        }

        void coast() {
            commandedRpm = 0;
            motor.setPower(0);
            stalledSince = Double.NaN;
        }

        boolean runAtTarget(double rpm, double nowSec) {
            commandedRpm = Range.clip(rpm, 0, maxRpm);
            if (commandedRpm == 0) {
                coast();
                return true;
            }

            motor.setVelocity(commandedRpm * ticksPerRev / 60.0);
            // Signed velocity follows the configured motor direction. Zero, NaN and
            // backwards readings cannot confirm forward rotation.
            if (Double.isFinite(measuredRpm) && measuredRpm >= Math.min(1, commandedRpm * 0.1)) {
                stalledSince = Double.NaN;
            } else if (Double.isNaN(stalledSince)) {
                stalledSince = nowSec;
            }
            return Double.isNaN(stalledSince) || nowSec - stalledSince < ENCODER_GRACE_SEC;
        }

        void sample() {
            measuredRpm = modelValid ? motor.getVelocity() * 60.0 / ticksPerRev : Double.NaN;
        }
    }

    private void initFlywheels() {
        pollenWheel = new Flywheel("pollenShooter", hardwareMap.get(DcMotorEx.class, "pollenShooter"),
                POLLEN_DIRECTION);
        nectarWheel = new Flywheel("nectarShooter", hardwareMap.get(DcMotorEx.class, "nectarShooter"),
                NECTAR_DIRECTION);
    }

    private void updateFlywheels(Shot rangeShot, double nowSec) {
        if (g2.b) {
            stopFlywheels();
            revMessage = "Operator stop";
            pollenWheel.trimState = SpeedState.IDLE;
            nectarWheel.trimState = SpeedState.IDLE;
            pollenWheel.sample();
            nectarWheel.sample();
            return;
        }

        boolean pollenUp = g2.dpad_up && !g2.dpad_down && !p2.dpad_up;
        boolean pollenDown = g2.dpad_down && !g2.dpad_up && !p2.dpad_down;
        boolean nectarUp = g2.dpad_right && !g2.dpad_left && !p2.dpad_right;
        boolean nectarDown = g2.dpad_left && !g2.dpad_right && !p2.dpad_left;
        pollenWheel.adjust(pollenUp == pollenDown ? SpeedState.IDLE
                : pollenUp ? SpeedState.pollen_speed_up : SpeedState.pollen_speed_down);
        nectarWheel.adjust(nectarUp == nectarDown ? SpeedState.IDLE
                : nectarUp ? SpeedState.nectar_speed_up : SpeedState.nectar_speed_down);

        pollenWheel.sample();
        nectarWheel.sample();
        if (!pollenWheel.modelValid || !nectarWheel.modelValid) {
            stopFlywheels();
            revMessage = "Select exact motor models for both shooters in Configure Robot";
            return;
        }
        if (g2.x && !p2.x) {
            revState = SpeedState.autovelocity;
            revMessage = "Tracking RPM by distance";
        } else if (!g2.y && g2.left_stick_button && !p2.left_stick_button) {
            if (pollenWheel.manualRpm == 0 && nectarWheel.manualRpm == 0) {
                stopFlywheels();
                revMessage = "Set manual RPM with the D-pad, then click left stick";
                return;
            }
            revState = SpeedState.manualVelocity;
            revMessage = "Running D-pad-selected RPM";
        }
        double pollenRpm = pollenWheel.manualRpm;
        double nectarRpm = nectarWheel.manualRpm;
        if (revState == SpeedState.autovelocity) {
            if (rangeShot == null) {
                stopFlywheels();
                revMessage = hasProfile() ? "Need a fresh in-range CELL, then tap X" : "Teach near and far RPMs first";
                return;
            }
            pollenRpm = rangeShot.pollenRpm;
            nectarRpm = rangeShot.nectarRpm;
        } else if (revState != SpeedState.manualVelocity) {
            return;
        }
        boolean pollenResponding = pollenWheel.runAtTarget(pollenRpm, nowSec);
        boolean nectarResponding = nectarWheel.runAtTarget(nectarRpm, nowSec);
        if (!pollenResponding || !nectarResponding) {
            stopFlywheels();
            revMessage = (!pollenResponding ? pollenWheel.name : nectarWheel.name)
                    + " missing forward encoder feedback. Check encoder and retry";
        }
    }

    private void stopFlywheels() {
        revState = SpeedState.stop;
        if (pollenWheel != null) pollenWheel.coast();
        if (nectarWheel != null) nectarWheel.coast();
    }

    private void addFlywheelTelemetry() {
        telemetry.addData("Flywheels", "%s | %s", revState, revMessage);
        reportWheel(pollenWheel);
        reportWheel(nectarWheel);
    }

    private void reportWheel(Flywheel wheel) {
        if (wheel.modelValid) {
            telemetry.addData(wheel.name, "command %.0f | actual %.0f | manual %.0f RPM | %s",
                    wheel.commandedRpm, wheel.measuredRpm, wheel.manualRpm, wheel.trimState);
        } else {
            telemetry.addData(wheel.name, "Configure exact motor model for RPM");
        }
    }

    // Pipeline 0: 36h11 AprilTags, 3D pose enabled, tag width 82.55 mm.
    // Mount the camera upright on the rotating turret, centered on its forward axis.
    private static final int TAG_PIPELINE = 0;
    private static final long MAX_FRAME_AGE_MS = 180;
    private static final double CAMERA_PITCH_UP_DEG = 0.0;  // Measure if tilted up.
    private static final double[] TAG_OFFSET_IN = {-6.5, -2.75, 2.75, 6.5};
    private Limelight3A limelight;
    private String visionStatus = "Camera off";
    private double lastVisionTimestamp = Double.NaN;
    private long frameFirstSeenNs;
    private boolean lastBlueAlliance;
    private Target cachedTarget;

    private static final class Target {
        final int firstId;
        final double distanceM, yawRightDegrees, frameTimestamp;

        Target(int firstId, double distanceM, double yawRightDegrees, double frameTimestamp) {
            this.firstId = firstId;
            this.distanceM = distanceM;
            this.yawRightDegrees = yawRightDegrees;
            this.frameTimestamp = frameTimestamp;
        }
    }

    private void initVision() {
        limelight = hardwareMap.tryGet(Limelight3A.class, "limelight");
        if (limelight == null) {
            visionStatus = "No Limelight configured";
            return;
        }
        limelight.pipelineSwitch(TAG_PIPELINE);
        limelight.start();
        visionStatus = "Waiting for AprilTags";
    }

    private void stopVision() {
        if (limelight != null) limelight.stop();
        cachedTarget = null;
    }

    private Target readTarget(boolean blueAlliance) {
        if (limelight == null) return null;
        LLResult frame = limelight.getLatestResult();
        if (frame == null || !frame.isValid() || frame.getPipelineIndex() != TAG_PIPELINE) {
            cachedTarget = null;
            visionStatus = "No valid AprilTag frame";
            return null;
        }
        double stamp = frame.getTimestamp();
        long now = System.nanoTime();
        long receiptAge = frame.getStaleness();
        boolean sameFrame = stamp == lastVisionTimestamp;
        if (!Double.isFinite(stamp) || stamp <= 0 || receiptAge < 0 || receiptAge > MAX_FRAME_AGE_MS
                || (sameFrame && now - frameFirstSeenNs > MAX_FRAME_AGE_MS * 1_000_000L)) {
            cachedTarget = null;
            visionStatus = "Stale camera frame";
            return null;
        }
        if (sameFrame && lastBlueAlliance == blueAlliance) return cachedTarget;
        if (!sameFrame) frameFirstSeenNs = now;
        lastVisionTimestamp = stamp;
        lastBlueAlliance = blueAlliance;

        int base = blueAlliance ? 38 : 30;
        List<FiducialResult> tags = frame.getFiducialResults();
        Target first = cellTarget(tags, base, stamp);
        Target second = cellTarget(tags, base + 4, stamp);
        cachedTarget = first;
        if (second != null && (first == null || second.distanceM < first.distanceM)) {
            cachedTarget = second;
        }
        visionStatus = cachedTarget == null ? "Need upright alliance CELL and tags on both sides"
                : "Tracking alliance CELL";
        return cachedTarget;
    }

    // Fig. 9-15: the four tag centers sit at known lateral offsets on a straight strip.
    // Use the widest visible pair that brackets the midpoint; asymmetric pairs work too.
    private Target cellTarget(List<FiducialResult> tags, int firstId, double stamp) {
        Position left = null, right = null;
        int leftIndex = 2, rightIndex = 1;
        for (FiducialResult tag : tags) {
            int index = tag.getFiducialId() - firstId;
            if (index < 0 || index > 3) continue;
            Position p = tag.getTargetPoseCameraSpace().getPosition(); // meters, X right/Y down/Z forward
            if (!Double.isFinite(p.x) || !Double.isFinite(p.y) || !Double.isFinite(p.z)
                    || p.z < 0.1 || p.z > 5.3) continue;
            if (index < leftIndex) {
                leftIndex = index;
                left = p;
            }
            if (index > rightIndex) {
                rightIndex = index;
                right = p;
            }
        }
        if (left == null || right == null) return null;
        // FIRST's scorable-cell check looks for an upright cluster. Increasing IDs go
        // left to right on an upright strip. Require clearance from an edge-on view.
        double spread = Math.atan2(right.x, right.z) - Math.atan2(left.x, left.z);
        if (spread < Math.toRadians(0.6)) return null;

        double dx = right.x - left.x, dy = right.y - left.y, dz = right.z - left.z;
        double spanIn = TAG_OFFSET_IN[rightIndex] - TAG_OFFSET_IN[leftIndex];
        double expectedM = spanIn * 0.0254;
        double measuredM = Math.sqrt(dx * dx + dy * dy + dz * dz);
        if (Math.abs(measuredM - expectedM) > 0.35 * expectedM) return null;

        double fraction = -TAG_OFFSET_IN[leftIndex] / spanIn;
        double x = left.x + fraction * dx;
        double y = left.y + fraction * dy;
        double z = left.z + fraction * dz;
        double pitch = Math.toRadians(CAMERA_PITCH_UP_DEG);
        double forward = z * Math.cos(pitch) + y * Math.sin(pitch);
        double range = Math.hypot(x, forward);
        if (forward <= 0 || range < 0.15 || range > 5.3) return null;
        // Use camera-to-strip horizontal range consistently for teaching and replay.
        return new Target(firstId, range, Math.toDegrees(Math.atan2(x, forward)), stamp);
    }
}