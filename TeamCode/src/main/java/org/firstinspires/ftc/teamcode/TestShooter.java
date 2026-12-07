package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "Motor Servo Test", group = "Test")
public class TestShooter extends LinearOpMode {

    // Configurable class for Panels & FTC Dashboard tuning
    @Configurable
    public static class ShooterTuning {
        public static double kp = 47;
        public static double ki = 0;
        public static double kd = 0;
        public static double kf = 15;
        public static double targetVelocity = 1000.0;
    }

    private DcMotorEx motor1;
    private DcMotorEx motor2;
    private Servo servo1;
    private TelemetryManager panelsTelemetry;

    @Override
    public void runOpMode() {

        motor1 = hardwareMap.get(DcMotorEx.class, "shooter1");
        motor2 = hardwareMap.get(DcMotorEx.class, "shooter2");
        //servo1 = hardwareMap.get(Servo.class, "servo1");

        motor1.setDirection(DcMotor.Direction.FORWARD);
        motor2.setDirection(DcMotor.Direction.FORWARD);

        // Ensure motors run using encoders for velocity control
        motor1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        double servoPosition = 0.5;
        //servo1.setPosition(servoPosition);

        // Initialize Panels telemetry manager for Java via the Kotlin singleton instance
        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();

        waitForStart();

        while (opModeIsActive()) {

            // Apply live PIDF coefficients from Panels configurables (kept exactly as requested)
            PIDFCoefficients pidf = new PIDFCoefficients(
                    ShooterTuning.kp,
                    ShooterTuning.ki,
                    ShooterTuning.kd,
                    ShooterTuning.kf
            );

            motor1.setVelocityPIDFCoefficients(ShooterTuning.kp,
                    ShooterTuning.ki,
                    ShooterTuning.kd,
                    ShooterTuning.kf);
            motor2.setVelocityPIDFCoefficients(ShooterTuning.kp,
                    ShooterTuning.ki,
                    ShooterTuning.kd,
                    ShooterTuning.kf);

            // Set both motors to the target velocity (ticks/sec)
            motor1.setVelocity(ShooterTuning.targetVelocity);
            motor2.setVelocity(ShooterTuning.targetVelocity);

            // Left bumper: decrease target velocity
            if (gamepad1.leftBumperWasPressed()) {
                ShooterTuning.targetVelocity -= 50;
            }

            // Right bumper: increase target velocity
            if (gamepad1.rightBumperWasPressed()) {
                ShooterTuning.targetVelocity += 50;
            }

            // Y: increase servo position
//            if (gamepad1.yWasPressed()) {
//                servoPosition += 0.005;
//            }
//
//            // A: decrease servo position
//            if (gamepad1.aWasPressed()) {
//                servoPosition -= 0.005;
//            }
//
//            servo1.setPosition(servoPosition);

            // --- PANELS GRAPHING & TELEMETRY ---
            panelsTelemetry.addData("Target Velocity", ShooterTuning.targetVelocity);
            panelsTelemetry.addData("Motor 1 Velocity", motor1.getVelocity());
            panelsTelemetry.addData("Motor 2 Velocity", motor2.getVelocity());

//            // Telemetry for monitoring actual vs target velocity and tuning values
//            telemetry.addData("Target Velocity", "%.1f", ShooterTuning.targetVelocity);
//            telemetry.addData("Motor 1 Vel", "%.1f", motor1.getVelocity());
//            telemetry.addData("Motor 2 Vel", "%.1f", motor2.getVelocity());
//            telemetry.addData("KP", ShooterTuning.kp);
//            telemetry.addData("KI", ShooterTuning.ki);
//            telemetry.addData("KD", ShooterTuning.kd);
//            telemetry.addData("KF", ShooterTuning.kf);
//            telemetry.addData("Servo Position", "%.2f", servoPosition);

            // Updates both Driver Station screen and Panels dashboard
            panelsTelemetry.update(telemetry);
            sleep(20);
        }
    }
}