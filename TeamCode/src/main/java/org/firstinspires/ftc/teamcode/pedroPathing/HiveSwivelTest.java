package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

@TeleOp(name = "Hive Swivel Test", group = "Test")
public class HiveSwivelTest extends OpMode {
    // Set these to the robot's actual practice starting pose.
    private static final double START_X = 120.0;
    private static final double START_Y = 120.0;
    private static final double START_HEADING = 0.0;

    private static final double MIN_POSITION = 0.47;
    private static final double MAX_POSITION = 0.53;
    private static final double STEP = 0.0062;

    // Pollen pivot offset from the robot center, in inches.
    private static final double PIVOT_FORWARD = -135.31 / 25.4;
    private static final double PIVOT_LEFT = -92.0 / 25.4;

    private GoBildaPinpointDriver pinpoint;
    private Servo swivel;
    private boolean confirmed;
    private double position = 0.50;
    private double firstAngle = Double.NaN;
    private double secondAngle = Double.NaN;
    private double firstPosition;
    private double secondPosition;

    @Override
    public void init() {
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        swivel = hardwareMap.get(Servo.class, "turretTurner");
    }

    @Override
    public void init_loop() {
        pinpoint.update();
        Pose2D pose = pinpoint.getPosition();

        if (gamepad1.xWasPressed() && ready()) {
            pinpoint.setPosition(new Pose2D(
                    DistanceUnit.INCH, START_X, START_Y,
                    AngleUnit.DEGREES, START_HEADING));
            confirmed = false;
        } else if (!validPose(pose)) {
            confirmed = false;
        } else if (gamepad1.aWasPressed()) {
            confirmed = true;
        }

        showPose(pose);
        telemetry.addData("G1 X sets practice pose", "%.1f, %.1f in | %.1f deg",
                START_X, START_Y, START_HEADING);
        telemetry.addLine("G1 A confirms the displayed pose.");
        telemetry.update();
    }

    @Override
    public void loop() {
        pinpoint.update();
        Pose2D pose = pinpoint.getPosition();
        if (!validPose(pose)) {
            confirmed = false;
        }

        boolean leftTap = gamepad2.leftBumperWasPressed();
        boolean rightTap = gamepad2.rightBumperWasPressed();
        if (leftTap != rightTap) {
            position += leftTap ? STEP : -STEP;
        }
        position = Math.max(MIN_POSITION, Math.min(MAX_POSITION, position));

        boolean saveFirst = gamepad1.leftStickButtonWasPressed();
        boolean saveSecond = gamepad1.rightStickButtonWasPressed();
        String status = "Manual";

        if (!confirmed) {
            status = "Confirm the field pose during INIT";
        } else {
            double x = pose.getX(DistanceUnit.INCH);
            double y = pose.getY(DistanceUnit.INCH);
            double heading = pose.getHeading(AngleUnit.RADIANS);
            double targetX = x >= 72.0 ? 84.75 : 59.25;
            double targetY = y >= 72.0 ? 87.77 : 56.23;

            double pivotX = x + PIVOT_FORWARD * Math.cos(heading)
                    - PIVOT_LEFT * Math.sin(heading);
            double pivotY = y + PIVOT_FORWARD * Math.sin(heading)
                    + PIVOT_LEFT * Math.cos(heading);
            double angle = wrap(Math.atan2(targetY - pivotY, targetX - pivotX) - heading);

            if (!gamepad2.a && saveFirst != saveSecond) {
                if (saveFirst) {
                    firstAngle = angle;
                    firstPosition = position;
                } else {
                    secondAngle = angle;
                    secondPosition = position;
                }
                status = saveFirst ? "Saved point 1" : "Saved point 2";
            } else if (gamepad2.a && !gamepad2.left_bumper && !gamepad2.right_bumper) {
                double span = wrap(secondAngle - firstAngle);
                if (!Double.isFinite(span) || Math.abs(span) < Math.toRadians(3)
                        || Math.abs(span) >= Math.toRadians(179)
                        || firstPosition == secondPosition) {
                    status = "Teach two different swivel positions";
                } else {
                    double fraction = wrap(angle - firstAngle) / span;
                    if (fraction >= 0.0 && fraction <= 1.0) {
                        position = firstPosition + fraction * (secondPosition - firstPosition);
                        status = "Tracking";
                    } else {
                        status = "Target outside taught range";
                    }
                }
            }
            telemetry.addData("Nearest opening XY", "%.2f, %.2f in", targetX, targetY);
        }

        swivel.setPosition(position);
        showPose(pose);
        telemetry.addData("Swivel", "%s | %.4f", status, position);
        telemetry.addData("Points taught", "%s / %s",
                Double.isFinite(firstAngle), Double.isFinite(secondAngle));
        telemetry.update();
    }

    private boolean ready() {
        return pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
    }

    private boolean validPose(Pose2D pose) {
        double x = pose.getX(DistanceUnit.INCH);
        double y = pose.getY(DistanceUnit.INCH);
        return ready()
                && x >= 0.0 && x <= 144.0
                && y >= 0.0 && y <= 144.0
                && (x != 0.0 || y != 0.0)
                && Double.isFinite(pose.getHeading(AngleUnit.RADIANS));
    }

    private void showPose(Pose2D pose) {
        telemetry.addData("Pinpoint", "%s | confirmed %s", pinpoint.getDeviceStatus(), confirmed);
        telemetry.addData("Field pose", "%.1f, %.1f in | %.1f deg",
                pose.getX(DistanceUnit.INCH), pose.getY(DistanceUnit.INCH),
                pose.getHeading(AngleUnit.DEGREES));
    }

    private static double wrap(double angle) {
        return Math.atan2(Math.sin(angle), Math.cos(angle));
    }
}