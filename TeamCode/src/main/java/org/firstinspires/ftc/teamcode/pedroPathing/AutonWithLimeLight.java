package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;

import java.util.ArrayList;
import java.util.Collections;
import java.util.EnumSet;
import java.util.List;

import org.firstinspires.ftc.teamcode.pedroPathing.AutonWithLimeLight.Move;
import org.firstinspires.ftc.teamcode.pedroPathing.AutonWithLimeLight.Spot;
import org.firstinspires.ftc.teamcode.pedroPathing.AutonWithLimeLight.Stage;

public final class AutonWithLimeLight{

    public enum Stage {
        SHOOT_PRELOADS,
        DRIVE_TO_INTAKE,
        INTAKE,
        WAIT_FOR_TILT,
        DRIVE_TO_SHOT,
        SHOOT,
        DRIVE_TO_PARK,
        DONE,
        BLOCKED
    }

    // Robot-center coordinates in inches.
    public enum Spot {
        START(85.7, 132.6),
        AWAY_SHOT(85.7, 131.5),
        FIRST_FLOWER(124.0, 94.8),
        SECOND_FLOWER(85, 19),
        GARDEN(131.5, 131),
        PARK(131.57, 47.06);

        public final double x, y;

        Spot(double x, double y) {
            this.x = x;
            this.y = y;
        }
    }

    private Stage state = Stage.SHOOT_PRELOADS;
    private Spot destination = Spot.START;
    private Spot shotFromTilt;

    private final EnumSet<Spot> full = EnumSet.of(
            Spot.FIRST_FLOWER, Spot.SECOND_FLOWER, Spot.GARDEN
    );

    private final HiveDrive drive;

    // The auton state machine. Each case runs when its action finishes.
    private void advanceState(double robotX, double robotY) {
        switch (state) {
            case SHOOT_PRELOADS:
                driveToPickup(Spot.FIRST_FLOWER);
                break;

            case DRIVE_TO_INTAKE:
                state = Stage.INTAKE;
                break;

            case INTAKE:
                full.remove(destination);

                if (shotFromTilt == null) {
                    state = Stage.WAIT_FOR_TILT;
                } else {
                    driveToShot();
                }
                break;

            case WAIT_FOR_TILT:
                driveToShot();
                break;

            case DRIVE_TO_SHOT:
                state = Stage.SHOOT;
                break;

            case SHOOT:
                if (full.isEmpty()) {
                    destination = Spot.PARK;
                    state = Stage.DRIVE_TO_PARK;
                } else {
                    driveToPickup(nearestFullPickup(robotX, robotY));
                }
                break;

            case DRIVE_TO_PARK:
                state = Stage.DONE;
                break;

            case DONE:
            case BLOCKED:
                break;
        }
    }

    private void driveToPickup(Spot pickup) {
        shotFromTilt = null;
        destination = pickup;
        state = Stage.DRIVE_TO_INTAKE;
    }

    private void driveToShot() {
        destination = shotFromTilt;
        state = Stage.DRIVE_TO_SHOT;
    }

    private Spot nearestFullPickup(double x, double y) {
        Spot nearest = full.iterator().next();
        double shortest = Double.POSITIVE_INFINITY;

        for (Spot pickup : full) {
            double distance = Math.hypot(pickup.x - x, pickup.y - y);

            if (distance < shortest) {
                nearest = pickup;
                shortest = distance;
            }
        }

        return nearest;
    }

    // Pass fresh "toward" or "away" labels from your existing Limelight code.
    public void observeTilt(String label) {
        if (state != Stage.DRIVE_TO_INTAKE
                && state != Stage.INTAKE
                && state != Stage.WAIT_FOR_TILT) {
            return;
        }
        if (label == null) return;

        String tilt = label.trim();

        if ("toward".equalsIgnoreCase(tilt)) {
            shotFromTilt = Spot.SECOND_FLOWER;
        } else if ("away".equalsIgnoreCase(tilt)) {
            shotFromTilt = Spot.AWAY_SHOT;
        } else {
            return;
        }

        if (state == Stage.WAIT_FOR_TILT) {
            advanceStateAtDestination();
        }
    }

    // Call after the shooter finishes firing the load.
    public void shotFinished(double robotX, double robotY) {
        if (state == Stage.SHOOT_PRELOADS || state == Stage.SHOOT) {
            advanceState(robotX, robotY);
        }
    }

    // Call after the intake finishes collecting the load.
    public void intakeFinished() {
        if (state == Stage.INTAKE) {
            advanceStateAtDestination();
        }
    }

    private void advanceStateAtDestination() {
        advanceState(destination.x, destination.y);
    }

    // Call after follower.update() in every OpMode loop.
    // In your OpMode's stop(), call follower.breakFollowing().
    public void updateDrive(Follower follower) {
        updateDrive(follower, HiveDrive.dockingHeading(destination, state));
    }

    public void updateDrive(Follower follower, double targetHeading) {
        if (drive.update(follower, destination, state, targetHeading)) {
            advanceStateAtDestination();
        } else if (drive.blockReason() != null) {
            state = Stage.BLOCKED;
        }
    }

    public Stage stage() {
        return state;
    }

    public Spot destination() {
        return destination;
    }

    public String blockReason() {
        return drive.blockReason();
    }

    // Centered 431 mm by 436.7 mm robot, converted to half-lengths in inches.
    private static final double HALF_LENGTH = 431.0 / 25.4 / 2;
    private static final double HALF_WIDTH = 436.7 / 25.4 / 2;

    public AutonWithLimeLight() {
        this(HALF_LENGTH, HALF_LENGTH, HALF_WIDTH, HALF_WIDTH, 1.0);
    }

    public AutonWithLimeLight(double front, double back, double left,
                            double right, double margin) {
        drive = new HiveDrive(front, back, left, right, margin);
    }

    void arrived() {
        if (state != Stage.DRIVE_TO_INTAKE
                && state != Stage.DRIVE_TO_SHOT
                && state != Stage.DRIVE_TO_PARK) {
            return;
        }

        drive.arrived(destination);
        advanceStateAtDestination();
    }

    List<Move> motionPlan(double x, double y, double heading, double targetHeading) {
        List<Move> moves = drive.motionPlan(
                x, y, heading, targetHeading, destination, state
        );
        if (drive.blockReason() != null) state = Stage.BLOCKED;
        return moves;
    }

    public static final class Move {
        public final double x, y, heading;
        public final boolean turn;
        final boolean initialDeparture;

        Move(double x, double y, double heading, boolean turn) {
            this(x, y, heading, turn, false);
        }

        Move(double x, double y, double heading, boolean turn, boolean initialDeparture) {
            this.x = x;
            this.y = y;
            this.heading = heading;
            this.turn = turn;
            this.initialDeparture = initialDeparture;
        }
    }
}

// Driving helper. Keep this in the same file.
final class HiveDrive {
    private static final double LANE_X = 119;
    private static final double START_HEADING = Math.toRadians(270);
    private static final long WAYPOINT_TIMEOUT_NS = 8_000_000_000L;

    private final FieldClearance field;
    private final double positionTolerance;
    private final double headingTolerance;

    private Spot lastStop = Spot.START;
    private String blocked;
    private List<Move> active;
    private int index;
    private boolean commanded;
    private double fromX, fromY;
    private long commandStart;

    HiveDrive(double front, double back, double left, double right, double margin) {
        field = new FieldClearance(front, back, left, right, margin);

        double reach = Math.hypot(Math.max(front, back), Math.max(left, right));
        positionTolerance = Math.min(0.65, margin / 2);
        headingTolerance = Math.min(Math.toRadians(3), margin / (2 * reach));
    }

    String blockReason() {
        return blocked;
    }

    void arrived(Spot destination) {
        lastStop = destination;
        active = null;
        index = 0;
        commanded = false;
    }

    static double dockingHeading(Spot destination, Stage state) {
        switch (destination) {
            case FIRST_FLOWER:
                return 0;
            case GARDEN:
                return Math.PI / 2;
            case SECOND_FLOWER:
                return state == Stage.DRIVE_TO_SHOT ? Math.PI / 2 : START_HEADING;
            default:
                return START_HEADING;
        }
    }

    private static double laneY(Spot stop) {
        switch (stop) {
            case SECOND_FLOWER:
                return 22;
            case FIRST_FLOWER:
            case PARK:
                return stop.y;
            default:
                return 122;
        }
    }

    private static boolean isDriveStage(Stage state) {
        return state == Stage.DRIVE_TO_INTAKE
                || state == Stage.DRIVE_TO_SHOT
                || state == Stage.DRIVE_TO_PARK;
    }

    private boolean firstDeparture(Stage state) {
        return lastStop == Spot.START && state == Stage.DRIVE_TO_INTAKE;
    }

    private static double angleError(double a, double b) {
        return Math.abs(Math.IEEEremainder(a - b, 2 * Math.PI));
    }

    // The first move leaves the starting wall straight inward.
    private String openingLineIssue(double x, double y, double endX, double endY, double h) {
        if (Math.abs(x - Spot.START.x) > positionTolerance
                || Math.abs(endX - Spot.START.x) > positionTolerance
                || endY > y
                || angleError(h, START_HEADING) > headingTolerance) {
            return "Initial departure must move straight inward at the setup heading";
        }

        return field.lineIssue(x, y, endX, endY, h, true);
    }

    private void block(String reason) {
        blocked = reason;
        active = null;
        commanded = false;
    }

    private boolean stopDrive(Follower follower, String reason) {
        block(reason);
        follower.breakFollowing();
        return false;
    }

    private static boolean hasStagingApproach(Spot spot) {
        return spot == Spot.AWAY_SHOT || spot == Spot.SECOND_FLOWER;
    }

    List<Move> motionPlan(double x, double y, double heading, double targetHeading,
                          Spot destination, Stage state) {
        if (blocked != null || !isDriveStage(state)) {
            return Collections.emptyList();
        }

        boolean opening = firstDeparture(state);
        String issue = opening
                ? openingLineIssue(x, y, x, y, heading)
                : field.lineIssue(x, y, x, y, heading);

        if (issue == null) {
            issue = field.lineIssue(
                    destination.x, destination.y,
                    destination.x, destination.y, targetHeading
            );
        }

        if (issue != null) {
            block(lastStop + " to " + destination + ": endpoint clearance: " + issue);
            return Collections.emptyList();
        }

        List<Move> moves = new ArrayList<>();
        boolean mustTurn = angleError(heading, targetHeading) > 1e-7;

        if (Math.hypot(x - destination.x, y - destination.y) < 1e-6
                && (!mustTurn || field.turnIssue(x, y) == null)) {
            if (mustTurn) moves.add(new Move(x, y, targetHeading, true));
            return moves;
        }

        // Leave the pickup or shooting spot, then use the lane beside the hive.
        if (opening) {
            moves.add(new Move(x, laneY(lastStop), heading, false, true));
        } else if (hasStagingApproach(lastStop)) {
            moves.add(new Move(lastStop.x, laneY(lastStop), heading, false));
        }

        moves.add(new Move(LANE_X, laneY(lastStop), heading, false));

        if (mustTurn) {
            moves.add(new Move(LANE_X, laneY(lastStop), targetHeading, true));
        }

        moves.add(new Move(LANE_X, laneY(destination), targetHeading, false));

        if (hasStagingApproach(destination)) {
            moves.add(new Move(destination.x, laneY(destination), targetHeading, false));
        }

        moves.add(new Move(destination.x, destination.y, targetHeading, false));

        // Check each move before sending the route to Pedro.
        List<Move> checked = new ArrayList<>();

        for (Move move : moves) {
            if (!move.turn && Math.hypot(move.x - x, move.y - y) < 1e-6) {
                continue;
            }

            if (move.turn) {
                issue = field.turnIssue(x, y);
            } else if (move.initialDeparture) {
                issue = openingLineIssue(x, y, move.x, move.y, move.heading);
            } else {
                issue = field.lineIssue(x, y, move.x, move.y, move.heading);
            }

            if (issue != null) {
                block(lastStop + " to " + destination + ": " + issue);
                return Collections.emptyList();
            }

            checked.add(move);
            x = move.x;
            y = move.y;
        }

        return checked;
    }

    // Returns true when the robot finishes the whole leg.
    boolean update(Follower follower, Spot destination, Stage state, double targetHeading) {
        if (blocked != null || state == Stage.BLOCKED) {
            follower.breakFollowing();
            return false;
        }
        if (!isDriveStage(state)) return false;

        Pose pose = follower.getPose();
        if (pose == null) return stopDrive(follower, "No localization pose");

        double x = pose.getX();
        double y = pose.getY();
        double h = pose.getHeading();

        boolean opening = firstDeparture(state) && (active == null
                || (index < active.size() && active.get(index).initialDeparture));

        String issue = opening
                ? openingLineIssue(x, y, x, y, h)
                : field.lineIssue(x, y, x, y, h);

        if (issue != null) return stopDrive(follower, "Current footprint: " + issue);

        if (active == null) {
            double arrivalHeading = state == Stage.DRIVE_TO_PARK ? h : targetHeading;
            List<Move> plan = motionPlan(x, y, h, arrivalHeading, destination, state);

            if (blocked != null) {
                follower.breakFollowing();
                return false;
            }

            active = plan;
            index = 0;
            commanded = false;
        }

        if (index == active.size()) {
            arrived(destination);
            return true;
        }

        Move move = active.get(index);
        issue = liveMoveIssue(x, y, h, move);
        if (issue != null) return stopDrive(follower, issue);

        if (!commanded) {
            if (atWaypoint(pose, move)) {
                index++;
                return false;
            }

            fromX = x;
            fromY = y;
            commandStart = System.nanoTime();

            if (move.turn) {
                if (Math.hypot(move.x - x, move.y - y) > positionTolerance) {
                    return stopDrive(follower, "Missed turn waypoint");
                }
                follower.turnTo(move.heading);
            } else {
                Pose end = new Pose(move.x, move.y, move.heading);
                follower.followPath(
                        follower.pathBuilder()
                                .addPath(new BezierLine(pose, end))
                                .setConstantHeadingInterpolation(move.heading)
                                .build(),
                        true
                );
            }

            commanded = true;
            return false;
        }

        double drift = move.turn
                ? Math.hypot(x - fromX, y - fromY)
                : distanceToLine(x, y, fromX, fromY, move.x, move.y);

        if (drift > positionTolerance) {
            return stopDrive(follower, "Left checked path");
        }
        if (System.nanoTime() - commandStart > WAYPOINT_TIMEOUT_NS) {
            return stopDrive(follower, "Timed out reaching waypoint");
        }
        if (follower.isBusy()) return false;
        if (!atWaypoint(pose, move)) {
            return stopDrive(follower, "Follower ended outside waypoint tolerance");
        }

        commanded = false;
        index++;
        return false;
    }

    private boolean atWaypoint(Pose pose, Move move) {
        return Math.hypot(move.x - pose.getX(), move.y - pose.getY()) <= positionTolerance
                && angleError(pose.getHeading(), move.heading) <= headingTolerance;
    }

    private String liveMoveIssue(double x, double y, double h, Move move) {
        if (move.turn) return field.turnIssue(x, y);

        String issue = move.initialDeparture && y >= move.y
                ? openingLineIssue(x, y, move.x, move.y, move.heading)
                : field.lineIssue(x, y, move.x, move.y, move.heading);

        if (issue == null && angleError(h, move.heading) > headingTolerance) {
            return "Heading outside margin on straight segment";
        }

        return issue;
    }

    private static double distanceToLine(double x, double y, double ax, double ay,
                                         double bx, double by) {
        double dx = bx - ax;
        double dy = by - ay;

        if (dx == 0 && dy == 0) return Math.hypot(x - ax, y - ay);

        double t = ((x - ax) * dx + (y - ay) * dy) / (dx * dx + dy * dy);
        t = Math.max(0, Math.min(1, t));

        return Math.hypot(x - (ax + t * dx), y - (ay + t * dy));
    }
}

// Field geometry in inches. Verify the modeled clearances on your physical field.
final class FieldClearance {
    private static final double FIELD_SIZE = 141.5;

    private static final class Obstacle {
        final String name;
        final double minX, maxX, minY, maxY;

        Obstacle(String name, double minX, double maxX, double minY, double maxY) {
            this.name = name;
            this.minX = minX;
            this.maxX = maxX;
            this.minY = minY;
            this.maxY = maxY;
        }
    }

    private static final Obstacle[] OBSTACLES = {
            new Obstacle("hive frame keep-out", 39, 103, 35, 106),
            new Obstacle("top flower", 43, 50.5, 133.9, FIELD_SIZE),
            new Obstacle("right flower", 133.9, FIELD_SIZE, 91, 98.5),
            new Obstacle("bottom flower", 90.8, 98.3, 0, 7.6),
            new Obstacle("left flower", 0, 7.6, 43, 50.8)
    };

    private final double front, back, left, right, margin, turnRadius;

    FieldClearance(double front, double back, double left, double right, double margin) {
        if (!(positive(front) && positive(back) && positive(left)
                && positive(right) && positive(margin))) {
            throw new IllegalArgumentException(
                    "Robot extents and clearance margin must be finite and positive."
            );
        }

        this.front = front;
        this.back = back;
        this.left = left;
        this.right = right;
        this.margin = margin;
        this.turnRadius = Math.hypot(Math.max(front, back), Math.max(left, right)) + margin;
    }

    private static boolean positive(double value) {
        return Double.isFinite(value) && value > 0;
    }

    String lineIssue(double ax, double ay, double bx, double by, double headingRadians) {
        return lineIssue(ax, ay, bx, by, headingRadians, false);
    }

    String lineIssue(double ax, double ay, double bx, double by,
                     double headingRadians, boolean leavingStartWall) {
        if (!(Double.isFinite(ax) && Double.isFinite(ay) && Double.isFinite(bx)
                && Double.isFinite(by) && Double.isFinite(headingRadians))) {
            return "nonfinite line endpoint or heading";
        }

        double c = Math.cos(headingRadians);
        double s = Math.sin(headingRadians);

        double posX = Math.max(front * c, -back * c) + Math.max(-left * s, right * s) + margin;
        double negX = Math.max(-front * c, back * c) + Math.max(left * s, -right * s) + margin;
        double posY = Math.max(front * s, -back * s) + Math.max(left * c, -right * c) + margin;
        double negY = Math.max(-front * s, back * s) + Math.max(-left * c, right * c) + margin;

        double top = Math.max(ay, by) + posY;
        if (leavingStartWall && top - margin > FIELD_SIZE + 1e-8) {
            return "top field wall";
        }

        String wall = wallIssue(
                Math.min(ax, bx) - negX,
                Math.max(ax, bx) + posX,
                Math.min(ay, by) - negY,
                leavingStartWall ? Double.NEGATIVE_INFINITY : top
        );
        if (wall != null) return wall;

        for (Obstacle box : OBSTACLES) {
            if (segmentHitsBox(
                    ax, ay, bx, by,
                    box.minX - posX, box.maxX + negX,
                    box.minY - posY, box.maxY + negY
            )) {
                return box.name;
            }
        }

        return null;
    }

    String turnIssue(double x, double y) {
        if (!(Double.isFinite(x) && Double.isFinite(y))) {
            return "nonfinite turn center";
        }

        String wall = wallIssue(
                x - turnRadius, x + turnRadius,
                y - turnRadius, y + turnRadius
        );
        if (wall != null) return wall;

        for (Obstacle box : OBSTACLES) {
            double nearestX = Math.max(box.minX, Math.min(x, box.maxX));
            double nearestY = Math.max(box.minY, Math.min(y, box.maxY));

            if (Math.hypot(x - nearestX, y - nearestY) <= turnRadius) {
                return box.name;
            }
        }

        return null;
    }

    private static String wallIssue(double minX, double maxX, double minY, double maxY) {
        if (minX <= 0) return "left field wall";
        if (maxX >= FIELD_SIZE) return "right field wall";
        if (minY <= 0) return "bottom field wall";
        if (maxY >= FIELD_SIZE) return "top field wall";
        return null;
    }

    private static boolean segmentHitsBox(double ax, double ay, double bx, double by,
                                          double minX, double maxX, double minY, double maxY) {
        double enter = 0.0;
        double exit = 1.0;
        double dx = bx - ax;

        if (dx == 0.0) {
            if (ax < minX || ax > maxX) return false;
        } else {
            double t1 = (minX - ax) / dx;
            double t2 = (maxX - ax) / dx;
            enter = Math.max(enter, Math.min(t1, t2));
            exit = Math.min(exit, Math.max(t1, t2));
            if (enter > exit) return false;
        }

        double dy = by - ay;
        if (dy == 0.0) return ay >= minY && ay <= maxY;

        double t1 = (minY - ay) / dy;
        double t2 = (maxY - ay) / dy;
        enter = Math.max(enter, Math.min(t1, t2));
        exit = Math.min(exit, Math.max(t1, t2));

        return enter <= exit;
    }
}