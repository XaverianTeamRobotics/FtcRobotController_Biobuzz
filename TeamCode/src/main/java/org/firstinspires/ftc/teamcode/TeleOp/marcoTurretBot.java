
package org.firstinspires.ftc.teamcode.TeleOp;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.autonomous.Constants;

@TeleOp(name = "19460 Main with Turret", group = "debug")
public class marcoTurretBot extends OpMode {

    // Launcher constants
    private static final double LAUNCHER_TICKS_PER_REV = 28.0;
    private static final double LAUNCHER_TARGET_RPM = 4000.0;

    public double launchTargetRPM = LAUNCHER_TARGET_RPM;

    // Motors
    DcMotor intake, transfer, trigger;
    DcMotorEx launch;

    // Drive settings
    public double powerScale = 1.0;
    public double rotScale = 1.0;
    public double launchPower = 0.0;

    public double y, x, r, denominator;

    // PedroPathing
    private Follower follower;

    // Turret servo
    private Servo servo;

    // Field target coordinates
    private static final double TARGET_X = 84.0;
    private static final double TARGET_Y = 53.0;

    // ==========================================
    // TURRET CALIBRATION
    // ==========================================

    // Servo center position
    private static final double SERVO_CENTER = 0.5;

    // Turret angle when servo is centered
    private static final double TURRET_CENTER = Math.PI / 2.0;

    // Physical turret limits
    private static final double TURRET_MIN = -Math.PI / 2.0;
    private static final double TURRET_MAX = 3.0 * Math.PI / 2.0;

    // Servo operating limits
    private static final double SERVO_MIN =
            0.5 - (555.0 / 2500.0);

    private static final double SERVO_MAX =
            0.5 + (555.0 / 2500.0);

    // Servo movement per turret radian
    private static final double SERVO_PER_RADIAN =
            (555.0 / 2500.0) / Math.PI;

    // Adjust this if your turret's forward direction
    // does not perfectly match the robot's forward direction.
    private static final double TURRET_OFFSET = 0.0;

    @Override
    public void init() {

        follower = Constants.create(hardwareMap);

        servo = hardwareMap.get(Servo.class, "servo0");

        follower.setPose(new Pose(70.7, 9.8, Math.PI / 2.0));

        servo.setPosition(SERVO_CENTER);

        // Mechanism motors
        intake = hardwareMap.get(DcMotor.class, "motor4");
        transfer = hardwareMap.get(DcMotor.class, "motor5");
        trigger = hardwareMap.get(DcMotor.class, "motor6");
        launch = hardwareMap.get(DcMotorEx.class, "motor7");

        // Brake behavior
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        trigger.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        launch.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Launcher encoder
        launch.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        launch.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        launchTargetRPM = LAUNCHER_TARGET_RPM;
        launchPower = 0.0;
    }

    @Override
    public void loop() {

        // ==========================================
        // DRIVETRAIN
        // ==========================================

        follower.manual(
                gamepad1.left_stick_y,
                gamepad1.left_stick_x,
                gamepad1.right_stick_x
        );

        follower.update();

        Pose robotPose = follower.pose();

        // ==========================================
        // TURRET TARGETING
        // ==========================================

        // Vector from robot to target
        double deltaX = TARGET_X - robotPose.x();
        double deltaY = TARGET_Y - robotPose.y();

        // Field-relative target angle
        double fieldTargetAngle = Math.atan2(deltaY, deltaX);

        // Convert to robot-relative turret angle
        double desiredTurretAngle =
                fieldTargetAngle - robotPose.heading() - TURRET_OFFSET;

        // Wrap to the equivalent angle closest to turret center
        double wrappedTurretAngle =
                wrapAroundCenter(desiredTurretAngle);

        // Convert angle to servo position
        double servoPos =
                turretAngleToServo(wrappedTurretAngle);

        // Command turret
        servo.setPosition(servoPos);

        // ==========================================
        // TURRET TELEMETRY
        // ==========================================

        telemetry.addData("Robot X", robotPose.x());
        telemetry.addData("Robot Y", robotPose.y());

        telemetry.addData("Robot Heading (deg)",
                Math.toDegrees(robotPose.heading()));

        telemetry.addData("Field Target Angle (deg)",
                Math.toDegrees(fieldTargetAngle));

        telemetry.addData("Desired Turret Angle (deg)",
                Math.toDegrees(desiredTurretAngle));

        telemetry.addData("Wrapped Turret Angle (deg)",
                Math.toDegrees(wrappedTurretAngle));

        telemetry.addData("Servo Position", servoPos);

        telemetry.addData("Turret Target Distance",
                Math.hypot(deltaX, deltaY));

        // ==========================================
        // INTAKE AND TRANSFER
        // ==========================================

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

        // ==========================================
        // TRIGGER MOTOR
        // ==========================================

        if (gamepad1.right_bumper) {

            trigger.setPower(1.0);

        } else if (gamepad1.left_bumper) {

            trigger.setPower(-1.0);

        } else {

            trigger.setPower(0.0);
        }

        // ==========================================
        // LAUNCHER RPM CONTROL
        // ==========================================

        if (gamepad1.dpad_down) {

            launchTargetRPM = 0.0;

        } else if (gamepad1.dpad_up) {

            launchTargetRPM = LAUNCHER_TARGET_RPM;

        } else if (gamepad1.dpad_left) {

            launchTargetRPM = LAUNCHER_TARGET_RPM * 0.9;

        } else if (gamepad1.dpad_right) {

            launchTargetRPM = LAUNCHER_TARGET_RPM * 0.8;
        }

        double targetTicksPerSec =
                (launchTargetRPM / 60.0) * LAUNCHER_TICKS_PER_REV;

        launch.setVelocity(targetTicksPerSec);

        double currentRPM =
                (launch.getVelocity() / LAUNCHER_TICKS_PER_REV) * 60.0;

        telemetry.addData("Launcher Target RPM", launchTargetRPM);
        telemetry.addData("Launcher Actual RPM", "%.0f", currentRPM);

        telemetry.update();
    }

    // ==========================================
    // ANGLE WRAPPING
    // ==========================================

    /**
     * Wraps an angle into the interval centered at PI/2:
     *
     * [-PI/2, 3PI/2)
     *
     * This selects the equivalent angle closest to
     * the turret's center position.
     */
    private double wrapAroundCenter(double radians) {

        double offset = radians - TURRET_CENTER;

        offset = Math.IEEEremainder(offset, 2.0 * Math.PI);

        return TURRET_CENTER + offset;
    }

    // ==========================================
    // TURRET ANGLE TO SERVO CONVERSION
    // ==========================================

    /**
     * Converts turret angle into servo position.
     *
     * Turret -PI/2 -> Servo 0.278
     * Turret  PI/2 -> Servo 0.500
     * Turret 3PI/2 -> Servo 0.722
     *
     * The 2.75:1 gear ratio is already incorporated
     * into the measured servo-to-turret calibration.
     */
    public double turretAngleToServo(double turretRadians) {

        double wrappedTurretAngle =
                wrapAroundCenter(turretRadians);

        // Keep commanded angle within physical limits
        wrappedTurretAngle = Range.clip(
                wrappedTurretAngle,
                TURRET_MIN,
                TURRET_MAX
        );

        double offsetFromCenter =
                wrappedTurretAngle - TURRET_CENTER;

        double servoPos =
                SERVO_CENTER + (offsetFromCenter * SERVO_PER_RADIAN);

        // Keep servo within calibrated operating range
        return Range.clip(servoPos, SERVO_MIN, SERVO_MAX);
    }
}
