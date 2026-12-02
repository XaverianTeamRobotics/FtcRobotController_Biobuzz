package org.firstinspires.ftc.teamcode.TeleOp;

import static java.lang.Math.abs;
import static java.lang.Math.max;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.autonomous.Constants;

@TeleOp(name = "19460 Main with Turret", group = "debug")
public class marcoTurretBot extends OpMode {
    // Drivetrain and mechanism motors
    DcMotor FL, BL, FR, BR, intake, transfer, trigger, launch;
    // Drive speed multipliers and latched launcher power
    public double powerScale = 1.0;
    public double rotScale = 1.0;
    public double launchPower = 0.0;
    // Drive axes and normalization denominator
    public double y, x, r, denominator;

    private Follower follower;
    private Servo servo;

    // Los pointos importantos
    private static final double TARGET_X = 84.0;
    private static final double TARGET_Y = 53.0;

    // Gear ratio: 2.75 servo rotations per 1 turret rotation
    private static final double GEAR_RATIO = 2.75;
    // Total servo range in radians (8 * PI) but it's not fully 8 * PI
    private static final double SERVO_MAX_RADIANS = 8.0 * Math.PI - Math.PI/7;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        servo = hardwareMap.get(Servo.class, "servo0");

        follower.setPose(new Pose(70.7, 9.8, Math.PI / 2));
        servo.setPosition(0.5);

        // Mechanism motors (ports 4-7)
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
        follower.manual(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x
        );
        follower.update();

        Pose robotPose = follower.pose();

        // Calculate angle from robot to target (84, 53)
        double deltaX = TARGET_X - robotPose.x();
        double deltaY = TARGET_Y - robotPose.y();
        double fieldTargetAngle = Math.atan2(deltaY, deltaX);

        // Convert field angle to robot turret angle
        double desiredTurretAngle = fieldTargetAngle - robotPose.heading();

        // Set servo position
        double servoPos = turretAngleToServo(desiredTurretAngle);
        servo.setPosition(servoPos);

        telemetry.addData("x", robotPose.x());
        telemetry.addData("y", robotPose.y());
        telemetry.addData("heading", robotPose.heading());
        telemetry.addData("targetAngle", fieldTargetAngle);
        telemetry.addData("turretAngle", wrapAngle(desiredTurretAngle));
        telemetry.addData("servo", servoPos);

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

    /**
     * Wraps any angle in radians to the range [-PI, PI)
     */
    private double wrapAngle(double radians) {
        double wrapped = (radians + Math.PI) % (2.0 * Math.PI);
        if (wrapped < 0) {
            wrapped += 2.0 * Math.PI;
        }
        return wrapped - Math.PI;
    }

    /**
     * Converts a desired turret angle (in radians) to a servo position [0.0, 1.0]
     */
    public double turretAngleToServo(double turretRadians) {
        // Prevents the servo from getting goofed by compound robot turning
        double wrappedTurretAngle = wrapAngle(turretRadians);

        // El Math
        double servoRadians = wrappedTurretAngle * GEAR_RATIO;

        /*
         * Have to add/subtract servo angle goal angle from 0.5 because servo is
         * on [0,1] range rather than [-1,1] range, so 0.5 is the center
         *
         * note: use '-' or '+' depending on whether the servo is turning the right way
         */
        return 0.5 + (servoRadians / SERVO_MAX_RADIANS);
    }
}