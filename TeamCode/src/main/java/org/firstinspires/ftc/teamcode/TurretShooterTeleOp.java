package org.firstinspires.ftc.teamcode;

import android.content.Context;
import android.content.SharedPreferences;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoControllerEx;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@TeleOp(name = "Pinpoint Hive Aim", group = "The Cows")
public class TurretShooterTeleOp extends OpMode {

    // Pedro field coordinates in inches. Audience is at y=0, blue is at x=144.
    static final double MID = 72, SIDE_X = 12.75, END_Y = 15.77, MOUTH_Z = 59.55;

    // Floor-to-ball-center release heights in inches, when measured.
    static final double POLLEN_RELEASE_HEIGHT = Double.NaN;
    static final double NECTAR_RELEASE_HEIGHT = Double.NaN;


    // CAD millimeters, +forward/+left. Robot center to pivot, then pivot to exit.
    private final Launcher pollenLayout =
            new Launcher("pollen", -135.31, -92, 16.22237, -91.37108);
    private final Launcher nectarLayout =
            new Launcher("nectar", -145.9, 92, 5.63237, 92.6);
    private Launcher selected = pollenLayout;

    static final double T_MIN = .47, T_MAX = .53;
    static final double H_MIN = .45, H_MAX = .55;

    private static final double TURN_STEP = .0062;
    private static final double DRIVER_MAX_POWER = 1.0;
    private static final double SLAP_UP = 1.00, SLAP_DOWN_DEFAULT = .60;
    private static final double JIGGLE_FRACTION = .30;
    private static final double JIGGLE_OUT_SEC = .15, SLAP_SETTLE_SEC = .25;
    private static final double INTAKE_POWER = .70, INTAKE_DEADBAND = .08;

    private enum SlapPhase { PRESET, JIGGLE_OUT, SETTLING }

    private SlapPhase slapPhase = SlapPhase.PRESET;
    private boolean slapUp = true, holdingPose;
    private double slapDown = SLAP_DOWN_DEFAULT;
    private double slapStarted, slapCommand;

    private GoBildaPinpointDriver odo;
    private Follower drive;
    private Pose pendingPose;
    private double holdMaxPower;

    private Servo turret, pollenHood, nectarHood, leftSlap, rightSlap;
    private DcMotorEx pollen, nectar;
    private DcMotor transfer, intake;
    private SharedPreferences cal;

    private boolean blue = true, poseConfirmed, autoSpeed;
    private final MatchPress trimUpButton = new MatchPress(), trimDownButton = new MatchPress();
    private final MatchPress jiggleButton = new MatchPress(), confirmButton = new MatchPress();
    private final MatchPress nectarDownButton = new MatchPress(), nectarUpButton = new MatchPress();
    private final MatchPress pollenDownButton = new MatchPress(), pollenUpButton = new MatchPress();
    private final MatchPress yawFirstButton = new MatchPress(), yawSecondButton = new MatchPress();
    private final MatchPress nearButton = new MatchPress(), farButton = new MatchPress();
    private final MatchPress revButton = new MatchPress();

    // Upright end: -1 audience, +1 scoring, 0 unknown.
    private int up, pSpeed, nSpeed, pMax, nMax;
    private double t = .5, ph = .5, nh = .5;
    private String message = "";

    @Override
    public void init() {
        odo = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        prepareDrive(false);

        turret = hardwareMap.get(Servo.class, "turretTurner");
        pollenHood = hardwareMap.get(Servo.class, "pollenHood");
        nectarHood = hardwareMap.get(Servo.class, "nectarHood");

        for (Servo servo : new Servo[]{turret, pollenHood, nectarHood}) {
            servo.setDirection(Servo.Direction.FORWARD);
        }

        leftSlap = hardwareMap.get(Servo.class, "leftIntakeS");
        rightSlap = hardwareMap.get(Servo.class, "rightIntakeS");
        leftSlap.setDirection(Servo.Direction.REVERSE);
        rightSlap.setDirection(Servo.Direction.FORWARD);

        pollen = hardwareMap.get(DcMotorEx.class, "pollenShooter");
        nectar = hardwareMap.get(DcMotorEx.class, "nectarShooter");
        pMax = setupWheel(pollen);
        nMax = setupWheel(nectar);

        transfer = hardwareMap.get(DcMotor.class, "transfer");
        intake = hardwareMap.get(DcMotor.class, "intake");

        for (DcMotor motor : new DcMotor[]{intake, transfer}) {
            motor.setPower(0);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        transfer.setDirection(DcMotor.Direction.REVERSE);
        intake.setDirection(DcMotor.Direction.REVERSE);

        cal = hardwareMap.appContext.getSharedPreferences(
                "cows.pinpoint.hive.twoPivots.v2", Context.MODE_PRIVATE);

        float savedDown = cal.getFloat("slap.down", (float) SLAP_DOWN_DEFAULT);
        if (savedDown >= 0 && savedDown <= SLAP_UP) {
            slapDown = savedDown;
        }
    }

    private boolean pinpointReady() {
        return odo.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
    }

    private void prepareDrive(boolean starting) {
        if (drive == null) {
            odo.update();
            if (!starting && !pinpointReady()) return;

            if (pinpointReady()) {
                Pose2D old = odo.getPosition();
                double x = old.getX(DistanceUnit.INCH);
                double y = old.getY(DistanceUnit.INCH);
                double h = old.getHeading(AngleUnit.RADIANS);
                if (validPose(x, y, h)) pendingPose = new Pose(x, y, h);
            }

            // Pedro resets Pinpoint while constructing the follower.
            drive = Constants.createFollower(hardwareMap);
            holdMaxPower = drive.getMaxPowerScaling();
        }

        if (pendingPose != null) {
            odo.update();
            if (!pinpointReady()) return;

            drive.setPose(pendingPose);
            drive.updatePose();
            Pose read = drive.getPose();

            double distanceError = Math.hypot(
                    read.getX() - pendingPose.getX(),
                    read.getY() - pendingPose.getY());
            double headingError = Math.abs(wrap(Math.toDegrees(
                    read.getHeading() - pendingPose.getHeading())));

            if (pinpointReady() && distanceError < 1 && headingError < 3) {
                pendingPose = null;
            }
        }
    }

    @Override
    public void init_loop() {
        if (gamepad2.dpad_left) blue = true;
        if (gamepad2.dpad_right) blue = false;

        selectEnd(gamepad2.leftStickButtonWasPressed(), gamepad2.rightStickButtonWasPressed());

        telemetry.addData("Alliance: G2 left blue / right red", blue ? "Blue" : "Red");
        telemetry.addData("Upright hive end", endStatus());

        prepareDrive(false);
        if (drive == null) {
            telemetry.addData("Pinpoint", odo.getDeviceStatus());
            telemetry.addLine("Keep the robot still while Pinpoint starts.");
            telemetry.update();
            return;
        }

        drive.updatePose();
        Pose p = drive.getPose();
        boolean ready = pinpointReady();
        boolean restored = pendingPose == null;

        if (!ready || !restored || !validPose(p.getX(), p.getY(), p.getHeading())) {
            poseConfirmed = false;
        }

        if (gamepad1.xWasPressed() && ready) {
            // Practice seed only: tracking center at (120,120), nose toward +X.
            pendingPose = null;
            drive.setPose(new Pose(120, 120, 0));
            drive.updatePose();
            p = drive.getPose();
            poseConfirmed = pinpointReady()
                    && Math.hypot(p.getX() - 120, p.getY() - 120) < 1
                    && Math.abs(wrap(Math.toDegrees(p.getHeading()))) < 3;
        } else if (gamepad1.aWasPressed() && ready && restored
                && validPose(p.getX(), p.getY(), p.getHeading())) {
            poseConfirmed = true;
        }

        telemetry.addData("X, Y, heading", "%.1f, %.1f, %.1f deg",
                p.getX(), p.getY(), Math.toDegrees(p.getHeading()));
        telemetry.addData("Pinpoint / pose confirmed", "%s / %s",
                odo.getDeviceStatus(), poseConfirmed);
        if (pendingPose != null) telemetry.addLine("Waiting to verify restored field pose.");
        telemetry.addData("Slapdown connections L / R", "%s / %s",
                leftSlap.getConnectionInfo(), rightSlap.getConnectionInfo());
        telemetry.addLine("G1 A confirms displayed field pose. G1 X seeds ONLY at (120,120,0).");
        telemetry.update();
    }

    @Override
    public void start() {
        prepareDrive(true);
        pendingPose = null;
        drive.setMaxPower(DRIVER_MAX_POWER);
        drive.startTeleopDrive(true);

        nectarDownButton.waitForRelease = gamepad2.dpad_left;
        nectarUpButton.waitForRelease = gamepad2.dpad_right;
        pollenDownButton.waitForRelease = gamepad2.dpad_down;
        pollenUpButton.waitForRelease = gamepad2.dpad_up;
        yawFirstButton.waitForRelease = gamepad1.left_stick_button;
        yawSecondButton.waitForRelease = gamepad1.right_stick_button;
        nearButton.waitForRelease = gamepad2.left_stick_button;
        farButton.waitForRelease = gamepad2.right_stick_button;
        revButton.waitForRelease = gamepad2.x;
        trimUpButton.waitForRelease = gamepad1.dpad_up;
        trimDownButton.waitForRelease = gamepad1.dpad_down;
        jiggleButton.waitForRelease = gamepad1.a;
        confirmButton.waitForRelease = gamepad1.x;

        gamepad1.yWasPressed();
        gamepad1.leftBumperWasPressed();
        gamepad1.rightBumperWasPressed();

        setSlapPosition(SLAP_UP);
        turret.setPosition(t);
        pollenHood.setPosition(ph);
        nectarHood.setPosition(nh);
    }

    @Override
    public void loop() {
        updateDrive();

        int verticalPad = delta(
                trimUpButton.pressed(gamepad1.dpadUpWasPressed(), gamepad1.dpad_up),
                trimDownButton.pressed(gamepad1.dpadDownWasPressed(), gamepad1.dpad_down));
        boolean trimming = gamepad1.left_bumper && !gamepad1.right_bumper;
        updateIntakeAndSlapdown(getRuntime(), trimming ? verticalPad : 0);

        Pose p = drive.getPose();
        double x = p.getX(), y = p.getY(), h = p.getHeading();
        boolean poseReady = pinpointReady() && validPose(x, y, h);
        boolean confirm = confirmButton.pressed(gamepad1.xWasPressed(), gamepad1.x);

        if (!poseReady) poseConfirmed = false;
        else if (confirm) poseConfirmed = true;

        boolean l3 = nearButton.pressed(
                gamepad2.leftStickButtonWasPressed(), gamepad2.left_stick_button);
        boolean r3 = farButton.pressed(
                gamepad2.rightStickButtonWasPressed(), gamepad2.right_stick_button);
        selectEnd(l3, r3);

        if (gamepad1.yWasPressed()) {
            selected = selected == pollenLayout ? nectarLayout : pollenLayout;
        }

        pollenLayout.update(x, y, h, blue, up, poseConfirmed);
        nectarLayout.update(x, y, h, blue, up, poseConfirmed);
        double pf = rangeFraction(pollenLayout), nf = rangeFraction(nectarLayout);

        int turn = delta(gamepad2.leftBumperWasPressed(), gamepad2.rightBumperWasPressed());
        int pH = trimming ? 0 : verticalPad;
        int nH = delta(gamepad1.dpadRightWasPressed(), gamepad1.dpadLeftWasPressed());

        t = limit(t + turn * TURN_STEP, T_MIN, T_MAX);
        ph = limit(ph + pH * .0185, H_MIN, H_MAX);
        nh = limit(nh + nH * .0185, H_MIN, H_MAX);

        boolean yaw1 = yawFirstButton.pressed(
                gamepad1.leftStickButtonWasPressed(), gamepad1.left_stick_button);
        boolean yaw2 = yawSecondButton.pressed(
                gamepad1.rightStickButtonWasPressed(), gamepad1.right_stick_button);

        if (yaw1 != yaw2) {
            if (gamepad2.a) message = "Release G2 A while teaching a turret point";
            else if (selected.usable) saveYaw(yaw1);
            else message = "Turret point unsaved. See G2 A status.";
        }

        double a1 = get(selected, "yaw1.deg"), a2 = get(selected, "yaw2.deg");
        double pos1 = get(selected, "yaw1.pos"), pos2 = get(selected, "yaw2.pos");
        double aim = turretTarget(selected.yaw, a1, pos1, a2, pos2);

        if (gamepad2.a) {
            if (selected.usable && turn == 0 && Double.isFinite(aim)) t = aim;

            double pHood = mix(pollenLayout, "hood", pf);
            double nHood = mix(nectarLayout, "hood", nf);
            if (pH == 0 && Double.isFinite(pHood)) ph = limit(pHood, H_MIN, H_MAX);
            if (nH == 0 && Double.isFinite(nHood)) nh = limit(nHood, H_MIN, H_MAX);
        }

        turret.setPosition(t);
        pollenHood.setPosition(ph);
        nectarHood.setPosition(nh);

        int dp = delta(
                pollenUpButton.pressed(gamepad2.dpadUpWasPressed(), gamepad2.dpad_up),
                pollenDownButton.pressed(gamepad2.dpadDownWasPressed(), gamepad2.dpad_down));
        int dn = delta(
                nectarUpButton.pressed(gamepad2.dpadRightWasPressed(), gamepad2.dpad_right),
                nectarDownButton.pressed(gamepad2.dpadLeftWasPressed(), gamepad2.dpad_left));
        boolean rev = revButton.pressed(gamepad2.xWasPressed(), gamepad2.x);

        if (gamepad2.b) {
            autoSpeed = false;
            pSpeed = nSpeed = 0;
        } else if (dp != 0 || dn != 0) {
            autoSpeed = false;
            pSpeed = Math.max(0, Math.min(pMax, pSpeed + 100 * dp));
            nSpeed = Math.max(0, Math.min(nMax, nSpeed + 100 * dn));
        } else if (rev || autoSpeed) {
            double ps = mix(pollenLayout, "speed", pf);
            double ns = mix(nectarLayout, "speed", nf);

            pSpeed = ps > 0 && ps <= pMax ? (int) Math.round(ps) : 0;
            nSpeed = ns > 0 && ns <= nMax ? (int) Math.round(ns) : 0;
            autoSpeed = pSpeed > 0 || nSpeed > 0;

            if (!autoSpeed) {
                message = "Auto speed stopped: check pose, up end, side and taught range";
            }
        }

        if (pSpeed > 0) pollen.setVelocity(pSpeed);
        else pollen.setPower(0);

        if (nSpeed > 0) nectar.setVelocity(nSpeed);
        else nectar.setPower(0);

        transfer.setPower(delta(gamepad2.right_trigger > .15, gamepad2.left_trigger > .15));

        if (gamepad2.y && l3 != r3) {
            if (gamepad2.a) {
                message = "Shot unsaved. Release G2 A before saving.";
            } else if (autoSpeed) {
                message = "Shot unsaved. Set wheel speed manually with G2 D-pad.";
            } else {
                saveShot(l3, selected == pollenLayout ? ph : nh,
                        selected == pollenLayout ? pSpeed : nSpeed);
            }
        }

        telemetry.addData("G2 A / launcher", "%s / %s",
                gamepad2.a ? "HELD" : "Released", selected.name);
        telemetry.addData("Turret automatic angle",
                aimStatus(poseReady, a1, pos1, a2, pos2, aim, turn));
        telemetry.addData("Servo commands T/P/N", "%.4f / %.4f / %.4f", t, ph, nh);

        double selectedFraction = selected == pollenLayout ? pf : nf;
        if (selected.usable) telemetry.addData("Selected hood", hoodStatus(selectedFraction));

        telemetry.addData("Drive", holdingPose ? "Holding position" : "Driver control");
        telemetry.addData("Intake / transfer power", "%.2f / %.2f",
                intake.getPower(), transfer.getPower());
        telemetry.addData("Slapdown target / phase", "%s / %s",
                slapUp ? "Up" : "Down", slapPhase);
        telemetry.addData("Intake down preset", "%.2f | G1 hold LB + tap down/up", slapDown);
        telemetry.addData("Slapdown command (both)", "%.3f", slapCommand);

        // This row is rebuilt each loop. Clear the previous copy on refresh.
        telemetry.addData("Slapdown ports / PWM",
                        () -> "L " + portStatus(leftSlap) + " | R " + portStatus(rightSlap))
                .setRetained(false);

        telemetry.addData("Robot quarter", poseConfirmed ? quarter(x, y) : "Unknown");
        telemetry.addData("Pose", "%.1f, %.1f, %.0f deg | confirmed %s",
                x, y, Math.toDegrees(h), poseConfirmed);
        if (!poseConfirmed) {
            telemetry.addLine(poseReady
                    ? "Check the displayed field pose, then tap G1 X to confirm."
                    : "Waiting for a valid Pinpoint field pose.");
        }

        telemetry.addData("Own hive", "%s | %s", blue ? "Blue" : "Red", endStatus());
        telemetry.addData("Shared turn servo: G1 Y switches launcher", selected.name);
        if (up != 0 && poseConfirmed) {
            showLayout(pollenLayout, pf);
            showLayout(nectarLayout, nf);
        }

        telemetry.addData("Pollen / nectar ticks/s", "%d / %d | measured %.0f / %.0f",
                pSpeed, nSpeed, pollen.getVelocity(), nectar.getVelocity());
        telemetry.addData("Last event", message);
        telemetry.update();
    }

    private void selectEnd(boolean audience, boolean scoring) {
        if (!gamepad2.y && audience != scoring) up = audience ? -1 : 1;
    }

    private String endStatus() {
        if (up == 0) return "Choose upright end: G2 L3 audience / R3 scoring";
        return up < 0 ? "Audience up" : "Scoring up";
    }

    private String aimStatus(boolean poseReady, double a1, double pos1,
                             double a2, double pos2, double aim, int turn) {
        if (!pinpointReady()) return "Pinpoint " + odo.getDeviceStatus() + " | waiting";
        if (!poseReady) return "Missing field pose | check coordinates in INIT";
        if (!poseConfirmed) return "Check displayed field pose, then tap G1 X";
        if (up == 0) return endStatus();
        if (!Double.isFinite(selected.yaw)) return "Too close to the opening | move chassis back";
        if (!selected.usable) return "On closed side | check chosen end and robot position";

        if (!Double.isFinite(a1) || !Double.isFinite(pos1)) {
            return "Aim with G2 bumpers, release A and click G1 L3 to save point 1";
        }
        if (!Double.isFinite(a2) || !Double.isFinite(pos2)) {
            return "Change robot heading, aim again, release A and click G1 R3 to save point 2";
        }
        if (!Double.isFinite(turretTarget(a1, a1, pos1, a2, pos2))) {
            return "Re-teach two distinct headings and servo positions";
        }
        if (!Double.isFinite(aim)) {
            double first = wrap(selected.yaw - a1);
            double second = wrap(selected.yaw - a2);
            double error = Math.abs(first) <= Math.abs(second) ? first : second;
            return "Outside taught arc | turn chassis " + (error > 0 ? "left" : "right");
        }
        if (gamepad2.a && turn != 0) return "Manual bumper step";
        return gamepad2.a ? "Tracking | see turret command T" : "Ready | hold G2 A";
    }

    private String hoodStatus(double f) {
        if (!Double.isFinite(get(selected, "near.range"))) return "Teach near shot with G2 Y + L3";
        if (!Double.isFinite(get(selected, "far.range"))) return "Teach far shot with G2 Y + R3";
        if (!Double.isFinite(f)) return "Outside taught distance interval";
        return "In taught hood range";
    }

    private void updateDrive() {
        if (gamepad1.b && !holdingPose) drive.updatePose();
        Pose p = drive.getPose();
        boolean hold = gamepad1.b && pinpointReady()
                && Double.isFinite(p.getX()) && Double.isFinite(p.getY())
                && Double.isFinite(p.getHeading());

        if (hold && !holdingPose) {
            drive.setMaxPower(holdMaxPower);
            drive.holdPoint(new Pose(p.getX(), p.getY(), p.getHeading()));
        } else if (!hold && holdingPose) {
            drive.setMaxPower(DRIVER_MAX_POWER);
            drive.startTeleopDrive(true);
        }

        holdingPose = hold;
        if (!hold) {
            drive.setTeleOpDrive(-gamepad1.left_stick_y, -gamepad1.left_stick_x,
                    -gamepad1.right_stick_x, true);
        }
        drive.update();
    }

    private void updateIntakeAndSlapdown(double now, int trim) {
        boolean collect = gamepad1.right_trigger > INTAKE_DEADBAND;
        boolean eject = gamepad1.left_trigger > INTAKE_DEADBAND;
        double power = 0;
        if (collect != eject) power = collect ? gamepad1.right_trigger : -gamepad1.left_trigger;
        intake.setPower(INTAKE_POWER * power);

        boolean raise = gamepad1.rightBumperWasPressed();
        boolean lower = gamepad1.leftBumperWasPressed();
        boolean jiggle = jiggleButton.pressed(gamepad1.aWasPressed(), gamepad1.a);

        if (raise != lower && !(raise ? gamepad1.left_bumper : gamepad1.right_bumper)) {
            slapUp = raise;
            slapStarted = now;
            slapPhase = SlapPhase.SETTLING;
        } else if (jiggle && !raise && !lower && !gamepad1.left_bumper && !gamepad1.right_bumper) {
            slapStarted = now;
            slapPhase = SlapPhase.JIGGLE_OUT;
        }

        if (slapPhase == SlapPhase.JIGGLE_OUT && now - slapStarted >= JIGGLE_OUT_SEC) {
            slapPhase = SlapPhase.SETTLING;
            slapStarted = now;
        } else if (slapPhase == SlapPhase.SETTLING && now - slapStarted >= SLAP_SETTLE_SEC) {
            slapPhase = SlapPhase.PRESET;
        }

        // While down, hold G1 LB and tap D-pad down/up to adjust and save.
        if (!slapUp && trim != 0) {
            double next = limit((Math.round(slapDown * 100) + trim) / 100.0, 0, SLAP_UP);
            if (Math.abs(next - slapDown) > .0001) {
                slapDown = next;
                cal.edit().putFloat("slap.down", (float) slapDown).apply();
            }
        }

        double preset = slapUp ? SLAP_UP : slapDown;
        double opposite = slapUp ? slapDown : SLAP_UP;
        double position = slapPhase == SlapPhase.JIGGLE_OUT
                ? preset + JIGGLE_FRACTION * (opposite - preset) : preset;
        setSlapPosition(position);
    }

    private void setSlapPosition(double position) {
        leftSlap.setPosition(position);
        rightSlap.setPosition(position);
        slapCommand = position;
    }

    private static String portStatus(Servo servo) {
        int port = servo.getPortNumber();
        if (!(servo.getController() instanceof ServoControllerEx)) return port + " PWM unknown";
        ServoControllerEx controller = (ServoControllerEx) servo.getController();
        return port + (controller.isServoPwmEnabled(port) ? " PWM on" : " PWM off");
    }

    private static final class MatchPress {
        boolean waitForRelease;

        boolean pressed(boolean edge, boolean held) {
            if (!waitForRelease) return edge;
            waitForRelease = held;
            return false;
        }
    }

    private void saveYaw(boolean first) {
        String other = first ? "yaw2" : "yaw1";
        double otherYaw = get(selected, other + ".deg");
        double otherPos = get(selected, other + ".pos");
        float yaw = (float) selected.yaw, pos = (float) t;

        if (Double.isFinite(otherYaw) && Double.isFinite(otherPos)
                && !Double.isFinite(turretTarget(yaw, yaw, pos, otherYaw, otherPos))) {
            message = "Yaw sample skipped: choose a different robot heading and turret position";
            return;
        }

        String key = selected.name + (first ? ".yaw1" : ".yaw2");
        cal.edit().putFloat(key + ".deg", yaw).putFloat(key + ".pos", pos).apply();
        message = "Saved " + key;
    }

    private void showLayout(Launcher launcher, double fraction) {
        String status = launcher.usable
                ? (Double.isFinite(fraction) ? "In taught range" : "Outside / untrained")
                : "Check open side and clearance";
        telemetry.addData(launcher.name + " when aligned", "%.1f in / %.1f deg | %s",
                launcher.range, launcher.yaw, status);

        double height = launcher == pollenLayout ? POLLEN_RELEASE_HEIGHT : NECTAR_RELEASE_HEIGHT;
        if (Double.isFinite(height) && launcher.usable) {
            telemetry.addData(launcher.name + " straight-line distance", "%.1f in",
                    Math.hypot(launcher.range, MOUTH_Z - height));
        }
    }

    private void saveShot(boolean near, double hood, int speed) {
        if (!selected.usable || speed <= 0) {
            message = "Check pose, up end and " + selected.name + " manual wheel speed";
            return;
        }

        double other = get(selected, near ? "far.range" : "near.range");
        float range = (float) selected.range;
        if (Double.isFinite(other) && !(near ? validSpan(range, other) : validSpan(other, range))) {
            message = "Far shot needs at least 1 inch more range than near";
            return;
        }

        String k = selected.name + (near ? ".near." : ".far.");
        cal.edit()
                .putFloat(k + "range", range)
                .putFloat(k + "hood", (float) hood)
                .putFloat(k + "speed", speed)
                .apply();
        message = "Saved " + selected.name + (near ? " near" : " far") + " shot";
    }

    private double get(Launcher launcher, String key) {
        return cal.getFloat(launcher.name + "." + key, Float.NaN);
    }

    private double rangeFraction(Launcher launcher) {
        return launcher.usable
                ? blend(launcher.range, get(launcher, "near.range"), get(launcher, "far.range"))
                : Double.NaN;
    }

    private double mix(Launcher launcher, String key, double f) {
        double a = get(launcher, "near." + key);
        double b = get(launcher, "far." + key);
        return a + f * (b - a);
    }

    static final class Launcher {
        final String name;
        final double pivotForward, pivotLeft, exitForward, exitLeft;
        double yaw, range;
        boolean usable;

        Launcher(String name, double pivotForwardMm, double pivotLeftMm,
                 double exitForwardMm, double exitLeftMm) {
            this.name = name;
            pivotForward = pivotForwardMm / 25.4;
            pivotLeft = pivotLeftMm / 25.4;
            exitForward = exitForwardMm / 25.4;
            exitLeft = exitLeftMm / 25.4;
        }

        void update(double x, double y, double heading,
                    boolean blue, int up, boolean poseConfirmed) {
            yaw = range = Double.NaN;
            usable = false;
            if (!poseConfirmed || up == 0) return;

            double c = Math.cos(heading), s = Math.sin(heading);
            double pivotX = x + c * pivotForward - s * pivotLeft;
            double pivotY = y + s * pivotForward + c * pivotLeft;
            double dx = MID + (blue ? SIDE_X : -SIDE_X) - pivotX;
            double dy = MID + up * END_Y - pivotY;
            double distance = Math.hypot(dx, dy);
            if (!(distance > Math.abs(exitLeft))) return;

            double along = Math.sqrt(distance * distance - exitLeft * exitLeft);
            range = along - exitForward;
            if (range <= 0) return;

            yaw = wrap(relativeYaw(dx, dy, heading)
                    - Math.toDegrees(Math.atan2(exitLeft, along)));
            double fieldHeading = heading + Math.toRadians(yaw);
            usable = -up * Math.sin(fieldHeading) > 1e-8;
        }
    }

    static double blend(double d, double near, double far) {
        if (!(validSpan(near, far) && d >= near - .001 && d <= far + .001)) {
            return Double.NaN;
        }
        return limit((d - near) / (far - near), 0, 1);
    }

    private static boolean validSpan(double near, double far) {
        return far - near >= 1 - .0001;
    }

    static String quarter(double x, double y) {
        return (x < MID ? "Red" : "Blue") + (y < MID ? " audience" : " scoring");
    }

    static double relativeYaw(double dx, double dy, double h) {
        return wrap(Math.toDegrees(Math.atan2(dy, dx) - h));
    }

    static double turretTarget(double yaw, double a, double pa, double b, double pb) {
        double arc = wrap(b - a);
        if (!(pa >= T_MIN - 1e-7 && pa <= T_MAX + 1e-7
                && pb >= T_MIN - 1e-7 && pb <= T_MAX + 1e-7)) {
            return Double.NaN;
        }
        if (!(Math.abs(arc) >= 3 && Math.abs(arc) < 179 && Math.abs(pb - pa) >= .003)) {
            return Double.NaN;
        }

        double f = .5 + wrap(yaw - (a + arc / 2)) / arc;
        if (!(f >= -.00001 && f <= 1.00001)) return Double.NaN;
        return limit(pa + f * (pb - pa), T_MIN, T_MAX);
    }

    static double wrap(double d) {
        double radians = Math.toRadians(d);
        return Math.toDegrees(Math.atan2(Math.sin(radians), Math.cos(radians)));
    }

    private static boolean validPose(double x, double y, double h) {
        return x >= 0 && x <= 144 && y >= 0 && y <= 144
                && (x != 0 || y != 0) && Double.isFinite(h);
    }

    private static double limit(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    private static int delta(boolean plus, boolean minus) {
        return (plus ? 1 : 0) - (minus ? 1 : 0);
    }

    private static int setupWheel(DcMotorEx motor) {
        motor.setPower(0);
        motor.setDirection(DcMotor.Direction.REVERSE);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        return Math.max(0, (int) motor.getMotorType().getAchieveableMaxTicksPerSecond());
    }

    @Override
    public void stop() {
        if (drive != null) drive.breakFollowing();
        if (intake != null) intake.setPower(0);
        if (pollen != null) pollen.setPower(0);
        if (nectar != null) nectar.setPower(0);
        if (transfer != null) transfer.setPower(0);
    }
}