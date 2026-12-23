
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

import java.lang.annotation.Target;

@TeleOp(name = "19460 Main with Turret V2", group = "debug")
public class marcoTurretBot2 extends OpMode {

    // Launcher constants
    private static final double LAUNCHER_TICKS_PER_REV = 28.0;
    private static final double LAUNCHER_TARGET_RPM = 5000.0;

    public double launchTargetRPM = LAUNCHER_TARGET_RPM;

    // Motors
    DcMotor intake, transfer, trigger;
    DcMotorEx launch;

    // Drive settings
    public double powerScale = 1.0;
    public double rotScale = 1.0;
    public double launchPower = 0.0;

    // PedroPathing
    private Follower follower;

    // Turret servo
    private Servo servo;

    // Field target coordinates
    public static double TARGET_X = 84.0;
    public static double TARGET_Y = 53.0;

    // ==========================================
    // TURRET CALIBRATION
    // ==========================================

    // Turret angle is relative to robot forward, so zero means straight ahead.
    private static final double SERVO_CENTER = 0.51;
    private static final double TURRET_CENTER = 0.0;
    // Both servo limits face backward, through opposite half-turn paths.
    private static final double TURRET_SERVO_LEFT_LIMIT_ANGLE = TURRET_CENTER + Math.PI;
    private static final double TURRET_SERVO_RIGHT_LIMIT_ANGLE = TURRET_CENTER - Math.PI;
    private static final double TURRET_MIN = Math.min(
            TURRET_SERVO_LEFT_LIMIT_ANGLE, TURRET_SERVO_RIGHT_LIMIT_ANGLE
    );
    private static final double TURRET_MAX = Math.max(
            TURRET_SERVO_LEFT_LIMIT_ANGLE, TURRET_SERVO_RIGHT_LIMIT_ANGLE
    );
    private static final double TURRET_GEAR_RATIO = 1.0;
    private static final double SERVO_UNITS_PER_TURRET_HALF_TURN = 570.0 / 2500.0;
    private static final double SERVO_UNITS_PER_SERVO_RADIAN =
            SERVO_UNITS_PER_TURRET_HALF_TURN / (TURRET_GEAR_RATIO * Math.PI);
    private static final double SERVO_MIN = SERVO_CENTER - SERVO_UNITS_PER_TURRET_HALF_TURN;
    private static final double SERVO_MAX = SERVO_CENTER + SERVO_UNITS_PER_TURRET_HALF_TURN;
    private static final double TURRET_OFFSET = 0.0;
    private double mul = 1.0;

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
        mul = 1.0;
    }

    @Override
    public void loop() {

        // ==========================================
        // DRIVETRAIN
        // ==========================================

        follower.manual(
                -gamepad1.left_stick_y,
                gamepad1.left_stick_x,
                -gamepad1.right_stick_x
        );

        follower.update();

        Pose robotPose = follower.pose();

        double deltaX = TARGET_X - robotPose.x();
        double deltaY = TARGET_Y - robotPose.y();
        double targetBearing = Math.atan2(deltaY, deltaX);
        double wrappedTurretAngle = wrapAroundCenter(
                targetBearing - robotPose.heading() - TURRET_OFFSET
        );
        double servoPosition = getServoPose(
                robotPose.x(), robotPose.y(), robotPose.heading()
        );

        servo.setPosition(servoPosition);
        telemetry.addData("Turret target bearing (deg)", Math.toDegrees(targetBearing));
        double turretFacingDegrees = Math.toDegrees(wrappedTurretAngle);
        if (turretFacingDegrees < 0.0) {
            turretFacingDegrees += 360.0;
        }
        String turretRoute = servoPosition <= SERVO_MIN + 1e-6
                ? "Right turn (servo left limit)"
                : servoPosition >= SERVO_MAX - 1e-6
                ? "Left turn (servo right limit)"
                : "Within servo travel";
        telemetry.addData("Turret facing relative to robot (deg)", turretFacingDegrees);
        telemetry.addData("Turret route", turretRoute);
        telemetry.addData("Servo position", "%.3f", servoPosition);
        telemetry.addData("Target distance (in)", Math.hypot(deltaX, deltaY));
        telemetry.addData("Robot Heading", robotPose.heading());
        telemetry.addData("X:", robotPose.x());
        telemetry.addData("Y:", robotPose.y());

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
            mul = 1.0;

        } else if (gamepad1.dpad_up) {

            launchTargetRPM = LAUNCHER_TARGET_RPM;
            mul = 1.0;

        } else if (gamepad1.dpad_left) {

            launchTargetRPM = LAUNCHER_TARGET_RPM * 0.9;
            mul = 1.0;

        } else if (gamepad1.dpad_right) {

            launchTargetRPM = LAUNCHER_TARGET_RPM * 0.8;
            mul = 1.0;
        } else if (gamepad1.y) {
            mul = 1.5;
        }

        double targetTicksPerSec =
                (launchTargetRPM / 60.0) * LAUNCHER_TICKS_PER_REV * mul;

        launch.setVelocity(targetTicksPerSec);

        double currentRPM =
                (launch.getVelocity() / LAUNCHER_TICKS_PER_REV) * 60.0;

        telemetry.addData("Launcher Target RPM", launchTargetRPM);
        telemetry.addData("Launcher Actual RPM", "%.0f", currentRPM);
        String payload = String.format(
                java.util.Locale.US,
                "##rs-tracking:pos.x=%.3f,pos.y=%.3f,pos.theta=%.3f,pos.turret_angle=%.3f##",
                robotPose.x(), robotPose.y(), robotPose.heading(),
                Math.toDegrees(wrappedTurretAngle)
        );

        telemetry.addData("rs-tracking", payload);

        telemetry.update();

        if (gamepad1.x){
            follower.setX(70.7);
            follower.setY(9.8);
        }
        if (robotPose.y()>=72.0){
            TARGET_Y = 81.0;
        }
        if (robotPose.y()<72.0){
            TARGET_Y = 53.0;
        }
    }


    public double getServoPose(double x, double y, double heading) {
        double targetBearing = Math.atan2(TARGET_Y - y, TARGET_X - x);
        double turretAngle = wrapAroundCenter(targetBearing - heading - TURRET_OFFSET);
        return turretAngleToServo(turretAngle);
    }

    private double wrapAroundCenter(double radians) {
        double offset = Math.IEEEremainder(radians - TURRET_CENTER, 2.0 * Math.PI);
        return Range.clip(
                TURRET_CENTER + offset,
                TURRET_MIN,
                TURRET_MAX
        );
    }

    private double turretAngleToServo(double turretRadians) {
        double servoPosition = SERVO_CENTER
                + (turretRadians - TURRET_CENTER)
                * TURRET_GEAR_RATIO
                * SERVO_UNITS_PER_SERVO_RADIAN;
        return Range.clip(servoPosition, SERVO_MIN, SERVO_MAX);
    }
}
