package org.firstinspires.ftc.teamcode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.Mechanisms.Sensors;

@TeleOp(name = "Aiden_sensor_test")
public class Aiden_sensor_test extends OpMode {
    private Sensors sensors;

    @Override
    public void init(){
        sensors=new Sensors(hardwareMap);
    }

    @Override
    public void loop(){
        sensors.updateItemCount(true, false);
        int numberOfPresses = sensors.getItemCount();
        telemetry.addData("Touch Sensor Press Count", numberOfPresses);
        telemetry.update();
    }

    @TeleOp(name = "flywheeltest")
    public static class flywheelMotor extends OpMode {
        private DcMotorEx flywheelMotor;
        private double ticksPerRev;
        private int powerPercent = 0;

        private boolean previousUp = false;
        private boolean previousDown = false;

        @Override
        public void init() {
            flywheelMotor = hardwareMap.get(DcMotorEx.class, "testMotor");
            flywheelMotor.setDirection(DcMotor.Direction.REVERSE);
            flywheelMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            flywheelMotor.setPower(0);

            ticksPerRev = flywheelMotor.getMotorType().getTicksPerRev();
        }

        @Override
        public void loop() {
            if (gamepad1.dpad_up && !previousUp) {
                powerPercent = Math.min(100, powerPercent + 10);
            } else if (gamepad1.dpad_down && !previousDown) {
                powerPercent = Math.max(0, powerPercent - 10);
            }

            previousUp = gamepad1.dpad_up;
            previousDown = gamepad1.dpad_down;

            flywheelMotor.setPower(powerPercent / 100.0);

            telemetry.addData("Power", "%d%%", powerPercent);
            if (ticksPerRev > 0) {
                double ticksPerSecond = Math.abs(flywheelMotor.getVelocity());
                double rpm = ticksPerSecond * 60.0 / ticksPerRev;
                telemetry.addData("Motor speed", "%.0f RPM", rpm);
            } else {
                telemetry.addData("Motor speed", "Check motor type in configuration");
            }
            telemetry.update();
        }

        @Override
        public void stop() {
            flywheelMotor.setPower(0);
        }
    }
}
