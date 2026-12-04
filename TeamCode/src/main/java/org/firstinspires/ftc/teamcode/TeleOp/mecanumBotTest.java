package org.firstinspires.ftc.teamcode.TeleOp;

import static java.lang.Math.abs;
import static java.lang.Math.max;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp(name = "Mecanum Bot Test", group = "debug")
public class mecanumBotTest extends OpMode {
    // goBILDA 6000 RPM motor built-in encoder: 28 ticks per revolution
    private static final double LAUNCHER_TICKS_PER_REV = 28.0;
    private static final double LAUNCHER_TARGET_RPM = 3000.0;

    // Drivetrain and mechanism motors
    DcMotor FL, BL, FR, BR, intake, transfer, trigger;
    DcMotorEx launch;
    // Drive speed multipliers and target launcher RPM
    public double powerScale = 1.0;
    public double rotScale = 1.0;
    public double launchTargetRPM = LAUNCHER_TARGET_RPM;
    // Drive axes and normalization denominator
    public double y, x, r, denominator;

    @Override
    public void init() {
        // Map drivetrain motors (ports 0-3) and mechanism motors (ports 4-7)
        FL = hardwareMap.get(DcMotor.class, "motor0");
        BL = hardwareMap.get(DcMotor.class, "motor1");
        FR = hardwareMap.get(DcMotor.class, "motor2");
        BR = hardwareMap.get(DcMotor.class, "motor3");
        intake = hardwareMap.get(DcMotor.class, "motor4");
        transfer = hardwareMap.get(DcMotor.class, "motor5");
        trigger = hardwareMap.get(DcMotor.class, "motor6");
        launch = hardwareMap.get(DcMotorEx.class, "motor7");

        // Hold position when zero power is applied
        FL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        FR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        trigger.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        launch.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Use built-in encoder velocity PIDF to maintain constant RPM under
        // load/voltage changes
        launch.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        launch.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Default to 3000 RPM for the whole match
        launchTargetRPM = LAUNCHER_TARGET_RPM;

    }

    @Override
    public void loop() {
        // Read drive inputs (invert left_stick_y so pushing forward is positive)
        y = -gamepad1.left_stick_y;
        x = gamepad1.left_stick_x;
        r = gamepad1.right_stick_x * rotScale;

        // Normalize wheel powers so none exceed 1.0
        denominator = max(abs(y) + abs(x) + abs(r), 1.0);

        // Calculate and apply mecanum wheel powers (right side inverted)
        FL.setPower((y + x + r) / denominator * powerScale);
        BL.setPower((y - x + r) / denominator * powerScale);
        FR.setPower(-1 * (y - x - r) / denominator * powerScale);
        BR.setPower(-1 * (y + x - r) / denominator * powerScale);

        // Right trigger runs intake & transfer forward; left trigger reverses both
        if (gamepad1.right_trigger > 0) {
            intake.setPower(1.0);
            transfer.setPower(1.0);
        } else if (gamepad1.left_trigger > 0) {
            intake.setPower(-1.0);
            transfer.setPower(-1.0);
        } else {
            intake.setPower(0.0);
            transfer.setPower(0.0);
        }

        // Right bumper runs trigger motor forward; left bumper runs it backwards
        if (gamepad1.right_bumper) {
            trigger.setPower(1.0);
        } else if (gamepad1.left_bumper) {
            trigger.setPower(-1.0);
        } else {
            trigger.setPower(0.0);
        }

        // Hold shooter at 3000 RPM using encoder velocity control (dpad_down = off,
        // dpad_up = 3000 RPM)
        if (gamepad1.dpad_down) {
            launchTargetRPM = 0.0;
        } else if (gamepad1.dpad_up) {
            launchTargetRPM = LAUNCHER_TARGET_RPM;
        }
        double targetTicksPerSec = (launchTargetRPM / 60.0) * LAUNCHER_TICKS_PER_REV;
        launch.setVelocity(targetTicksPerSec);

        // Display target and actual shooter RPM on the Driver Station
        double currentRPM = (launch.getVelocity() / LAUNCHER_TICKS_PER_REV) * 60.0;
        telemetry.addData("Launcher Target RPM", launchTargetRPM);
        telemetry.addData("Launcher Actual RPM", "%.0f", currentRPM);
    }
}