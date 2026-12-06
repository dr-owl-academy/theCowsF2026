package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "Intake Servo Test", group = "Test")
public class servoTest extends OpMode {

    private Servo rightIntakeS;
    private Servo leftIntakeS;

    // Start in the UP position (1.0)
    private double intakePosition = 0.95;
    private final double STEP = 0.;

    // Variables to detect single button presses (edge detection)
    private boolean lastRightBumper = false;
    private boolean lastLeftBumper = false;

    @Override
    public void init() {
        // Map servos to the exact names in your Robot Configuration
        rightIntakeS = hardwareMap.get(Servo.class, "rightIntakeS");
        leftIntakeS = hardwareMap.get(Servo.class, "leftIntakeS");

        // Reverse the left servo so 1.0 is UP and 0.0 is DOWN for both
        leftIntakeS.setDirection(Servo.Direction.REVERSE);

        // Move both servos to the starting UP position (1.0)
        rightIntakeS.setPosition(intakePosition);
        leftIntakeS.setPosition(intakePosition);

        telemetry.addData("Status", "Initialized - Intake UP (1.0)");
    }

    @Override
    public void loop() {
        // Check if Right Bumper was JUST pressed -> Move DOWN by 0.5
        if (gamepad1.right_bumper && !lastRightBumper) {
            intakePosition -= STEP;
        }

        // Check if Left Bumper was JUST pressed -> Move UP by 0.5
        // (Note: Change to gamepad1.right_trigger > 0.5 if you meant right trigger instead of left bumper)
        if (gamepad1.left_bumper && !lastLeftBumper) {
            intakePosition += STEP;
        }

        // Keep the position safely clamped between 0.0 and 1.0
        intakePosition = Range.clip(intakePosition, 0.0, 1.0);

        // Update servo positions
        rightIntakeS.setPosition(intakePosition);
        leftIntakeS.setPosition(intakePosition);

        // Save current button states for the next loop cycle
        lastRightBumper = gamepad1.right_bumper;
        lastLeftBumper = gamepad1.left_bumper;

        // Display current position on the Driver Station
        telemetry.addData("Intake Position", intakePosition);
        telemetry.addData("Controls", "Right Bumper = Down (-0.5) | Left Bumper = Up (+0.5)");
        telemetry.update();
    }
}