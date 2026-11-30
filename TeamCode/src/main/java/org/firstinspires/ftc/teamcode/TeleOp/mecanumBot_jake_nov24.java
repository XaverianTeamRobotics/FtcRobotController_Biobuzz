package org.firstinspires.ftc.teamcode.TeleOp;

import static java.lang.Math.abs;
import static java.lang.Math.max;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp(name = "19460 test Jake Mec", group = "debug")
public class mecanumBot_jake_nov24 extends OpMode {
    // Drivetrain and mechanism motors
    DcMotor FL, BL, FR, BR, intake, transfer, trigger, launch;
    // Drive speed multipliers and latched launcher power
    public double powerScale = 1.0;
    public double rotScale = 1.0;
    public double launchPower = 0.0;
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
        launch = hardwareMap.get(DcMotor.class, "motor7");

        // Hold position when zero power is applied
        FL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        FR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        trigger.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        launch.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Start with launcher off
        launchPower = 0.0;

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

        // Latch launcher speed based on D-pad presses (stays at last selected speed)
        if (gamepad1.dpad_up) {
            launchPower = 1.0;   // 100% power
        } else if (gamepad1.dpad_left) {
            launchPower = 0.9;   // 90% power
        } else if (gamepad1.dpad_right) {
            launchPower = 0.8;   // 80% power
        } else if (gamepad1.dpad_down) {
            launchPower = 0.0;   // Off
        }
        launch.setPower(launchPower);
    }
}




