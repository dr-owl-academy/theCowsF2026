package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

import java.util.ArrayDeque;
import java.util.Arrays;

@Autonomous(name = "Blue 1 | Partner neither", group = "The Cows")
public class BlueUselessPartner extends OpMode {
    static final double FIELD = 141.5;
    static final double LANE_X = 119;
    static final double PARK_TIME = 21.0;
    static final double END_TIME = 29.5;

    // Blue coordinates: x, y, heading in degrees, side-lane entry y.
    enum Spot {
        START(85.7, 132.6, 270, 122),
        AWAY(85.7, 131.5, 270, 122),
        CLEAR(85.7, 122, 270, 122),
        GARDEN(131.5, 131, 90, 122),
        TOWARD(85, 19, 90, 22),
        PARK(131.57, 47.06, 270, 47.06);

        final double x, y, degrees, laneY;

        Spot(double x, double y, double degrees, double laneY) {
            this.x = x;
            this.y = y;
            this.degrees = degrees;
            this.laneY = laneY;
        }
    }

    enum Plan {
        PARTNER_NEITHER(Spot.START, Spot.GARDEN, Spot.AWAY, Spot.PARK),
        PARTNER_SHOOTS_ONLY(Spot.START, Spot.GARDEN, Spot.TOWARD, Spot.PARK),
        PARTNER_INTAKES_ONLY(Spot.TOWARD, Spot.PARK),
        PARTNER_DOES_BOTH(Spot.START, Spot.PARK),
        CLEAR_START_AND_HOLD(Spot.CLEAR);

        final Spot[] stops;

        Plan(Spot... stops) {
            this.stops = stops;
        }

        boolean uses(Spot spot) {
            for (Spot stop : stops) {
                if (stop == spot) return true;
            }
            return false;
        }
    }

    // Replace with measured values in this order:
    // turret position, pollen hood, nectar hood, pollen motor RPM, nectar motor RPM.
    static final double[] PRELOAD = {-1, -1, -1, 0, 0};
    static final double[] AWAY    = {-1, -1, -1, 0, 0};
    static final double[] TOWARD  = {-1, -1, -1, 0, 0};

    enum State { DRIVE, DEPLOY, COLLECT, STOW, SPIN_UP, FEED, DONE }

    final Plan plan;
    final boolean red;
    final ArrayDeque<Pose> steps = new ArrayDeque<>();

    State state = State.DONE;
    Spot at = Spot.START;
    Spot destination;
    Follower follower;
    Pose from, target;

    boolean scoring, moving, turning, oldB;
    int stopIndex;
    double stateTime, moveTime;
    double[] shot;
    String status = "Ready";

    DcMotor intake, transfer;
    DcMotorEx pollen, nectar;
    Servo leftArm, rightArm, turret, pollenHood, nectarHood;

    public BlueUselessPartner() {
        this(false, Plan.PARTNER_NEITHER);
    }

    protected BlueUselessPartner(boolean red, Plan plan) {
        this.red = red;
        this.plan = plan;
    }

    @Override
    public void init() {
        follower = Constants.createFollower(hardwareMap);
        telemetry.setMsTransmissionInterval(150);
    }

    @Override
    public void init_loop() {
        if (gamepad1.b && !oldB) scoring = !scoring;
        oldB = gamepad1.b;

        telemetry.addLine("B: scoring / drive-only");
        telemetry.addData("Alliance / partner plan", "%s / %s",
                red ? "RED" : "BLUE", plan);
        telemetry.addData("Our route", Arrays.toString(plan.stops));
        telemetry.addData("Mode", scoring ? "SCORING" : "DRIVE ONLY");
        telemetry.addData("Scoring presets", calibrated() ? "Ready" : "Need calibration");
    }

    Pose pose(double x, double y, double degrees) {
        if (red) {
            return new Pose(FIELD - x, FIELD - y,
                    Math.toRadians((degrees + 180) % 360));
        }
        return new Pose(x, y, Math.toRadians(degrees));
    }

    @Override
    public void start() {
        resetRuntime();
        follower.setStartingPose(pose(at.x, at.y, at.degrees));

        if (scoring && plan != Plan.CLEAR_START_AND_HOLD) {
            if (!calibrated()) {
                finish("Missing shot calibration");
                return;
            }

            pollen = hardwareMap.get(DcMotorEx.class, "pollenShooter");
            nectar = hardwareMap.get(DcMotorEx.class, "nectarShooter");
            transfer = hardwareMap.get(DcMotor.class, "transfer");

            turret = hardwareMap.tryGet(Servo.class, "turret");
            if (turret == null) {
                turret = hardwareMap.get(Servo.class, "turretTurner");
            }
            pollenHood = hardwareMap.get(Servo.class, "pollenHood");
            nectarHood = hardwareMap.get(Servo.class, "nectarHood");

            if (plan.uses(Spot.GARDEN)) {
                intake = hardwareMap.get(DcMotor.class, "intake");
                leftArm = hardwareMap.get(Servo.class, "leftIntakeS");
                rightArm = hardwareMap.get(Servo.class, "rightIntakeS");
                leftArm.setDirection(Servo.Direction.REVERSE);
                rightArm.setDirection(Servo.Direction.FORWARD);
                arm(false);
            }

            pollen.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            nectar.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            motorsOff();
        }

        advance();
    }

    boolean calibrated() {
        return (!plan.uses(Spot.START) || valid(PRELOAD))
                && (!plan.uses(Spot.AWAY) || valid(AWAY))
                && (!plan.uses(Spot.TOWARD) || valid(TOWARD));
    }

    boolean valid(double[] preset) {
        for (int i = 0; i < 3; i++) {
            if (!(preset[i] >= 0 && preset[i] <= 1)) return false;
        }
        return Double.isFinite(preset[3]) && preset[3] > 0
                && Double.isFinite(preset[4]) && preset[4] > 0;
    }

    void enter(State next) {
        state = next;
        stateTime = getRuntime();
    }

    void arm(boolean down) {
        double position = down ? 0.67 : 1.0;
        leftArm.setPosition(position);
        rightArm.setPosition(position);
    }

    void beginShot(double[] preset) {
        if (!scoring) {
            advance();
            return;
        }

        shot = preset;
        turret.setPosition(shot[0]);
        pollenHood.setPosition(shot[1]);
        nectarHood.setPosition(shot[2]);
        pollen.setVelocity(ticks(pollen, shot[3]));
        nectar.setVelocity(ticks(nectar, shot[4]));
        enter(State.SPIN_UP);
    }

    double ticks(DcMotorEx motor, double rpm) {
        return rpm * motor.getMotorType().getTicksPerRev() / 60.0;
    }

    boolean ready(DcMotorEx motor, double rpm) {
        double goal = ticks(motor, rpm);
        return goal > 0 && Math.abs(motor.getVelocity() - goal) <= goal * 0.07;
    }

    void advance() {
        motorsOff();

        if (getRuntime() >= PARK_TIME) {
            driveTo(Spot.PARK);
            return;
        }

        Spot next = plan.stops[stopIndex++];
        if (next == Spot.START) beginShot(PRELOAD);
        else driveTo(next);
    }

    void driveTo(Spot end) {
        destination = end;
        steps.clear();
        double h = at.degrees;
        double nextH = end.degrees;

        if (end == Spot.CLEAR) {
            steps.add(pose(end.x, end.y, nextH));
            enter(State.DRIVE);
            return;
        }

        // Leave the wall straight and turn in the side lane.
        if (at == Spot.START || at == Spot.AWAY || at == Spot.TOWARD) {
            steps.add(pose(at.x, at.laneY, h));
        }
        steps.add(pose(LANE_X, at.laneY, h));
        if (h != nextH) steps.add(pose(LANE_X, at.laneY, nextH));
        steps.add(pose(LANE_X, end.laneY, nextH));

        if (end == Spot.AWAY || end == Spot.TOWARD) {
            steps.add(pose(end.x, end.laneY, nextH));
        }
        steps.add(pose(end.x, end.y, nextH));

        moving = false;
        enter(State.DRIVE);
    }

    void arrived() {
        at = destination;

        if (at == Spot.CLEAR) {
            finish("Stopped clear of start");
            return;
        }
        if (at == Spot.PARK) {
            finish("Parked");
            return;
        }
        if (getRuntime() >= PARK_TIME) {
            driveTo(Spot.PARK);
            return;
        }
        if (at == Spot.AWAY || at == Spot.TOWARD) {
            beginShot(at == Spot.TOWARD ? TOWARD : AWAY);
            return;
        }

        // The only remaining destination is the garden.
        if (!scoring) {
            advance();
            return;
        }
        arm(true);
        enter(State.DEPLOY);
    }

    double distance(Pose a, Pose b) {
        return Math.hypot(a.getX() - b.getX(), a.getY() - b.getY());
    }

    double angle(Pose a, Pose b) {
        return Math.abs(Math.IEEEremainder(
                a.getHeading() - b.getHeading(), 2 * Math.PI));
    }

    void driveTick() {
        Pose here = follower.getPose();
        if (here == null || !Double.isFinite(here.getX())
                || !Double.isFinite(here.getY())
                || !Double.isFinite(here.getHeading())) {
            finish("Lost pose");
            return;
        }

        if (moving) {
            double dx = target.getX() - from.getX();
            double dy = target.getY() - from.getY();
            double len2 = dx * dx + dy * dy;

            double u = len2 == 0 ? 0
                    : ((here.getX() - from.getX()) * dx
                    + (here.getY() - from.getY()) * dy) / len2;
            u = Math.max(0, Math.min(1, u));

            double drift = turning ? distance(here, from)
                    : Math.hypot(here.getX() - from.getX() - u * dx,
                    here.getY() - from.getY() - u * dy);

            if (drift > 0.5 || (!turning && angle(here, target) > Math.toRadians(2))) {
                finish("Left planned segment");
                return;
            }
            if (getRuntime() - moveTime > 4) {
                finish("Waypoint timeout");
                return;
            }
            if (follower.isBusy()) return;

            if (distance(here, target) > 0.5 || angle(here, target) > Math.toRadians(2)) {
                finish("Missed waypoint");
                return;
            }
            moving = false;
        }

        while (!steps.isEmpty()) {
            target = steps.remove();
            turning = distance(here, target) <= 0.5;
            if (turning && angle(here, target) <= Math.toRadians(2)) continue;

            from = here;
            if (turning) {
                follower.turnTo(target.getHeading());
            } else {
                follower.followPath(follower.pathBuilder()
                        .addPath(new BezierLine(here, target))
                        .setConstantHeadingInterpolation(target.getHeading())
                        .build(), true);
            }
            moving = true;
            moveTime = getRuntime();
            return;
        }

        arrived();
    }

    @Override
    public void loop() {
        if (state != State.DONE && getRuntime() >= END_TIME) {
            finish("29.5 s cutoff");
        }
        if (state != State.DONE) follower.update();
        double elapsed = getRuntime() - stateTime;

        switch (state) {
            case DRIVE:
                driveTick();
                break;
            case DEPLOY:
                if (elapsed >= 0.25) {
                    intake.setPower(0.70);
                    enter(State.COLLECT);
                }
                break;
            case COLLECT:
                if (elapsed >= 0.80) {
                    intake.setPower(0);
                    arm(false);
                    enter(State.STOW);
                }
                break;
            case STOW:
                if (elapsed >= 0.25) advance();
                break;
            case SPIN_UP:
                if (elapsed >= 0.40 && ready(pollen, shot[3]) && ready(nectar, shot[4])) {
                    transfer.setPower(1);
                    enter(State.FEED);
                } else if (elapsed >= 2 || getRuntime() >= PARK_TIME) {
                    motorsOff();
                    status = "Skipping shot; parking";
                    driveTo(Spot.PARK);
                }
                break;
            case FEED:
                if (elapsed >= 0.85) advance();
                break;
            case DONE:
                break;
        }

        telemetry.addData("Alliance / plan", "%s / %s", red ? "RED" : "BLUE", plan);
        telemetry.addData("State / destination", "%s / %s", state, destination);
        telemetry.addData("Status", status);
    }

    void motorsOff() {
        if (intake != null) intake.setPower(0);
        if (transfer != null) transfer.setPower(0);
        if (pollen != null) pollen.setPower(0);
        if (nectar != null) nectar.setPower(0);
    }

    void finish(String message) {
        status = message;
        enter(State.DONE);
        stop();
    }

    @Override
    public void stop() {
        motorsOff();
        if (follower != null) follower.breakFollowing();
    }
}