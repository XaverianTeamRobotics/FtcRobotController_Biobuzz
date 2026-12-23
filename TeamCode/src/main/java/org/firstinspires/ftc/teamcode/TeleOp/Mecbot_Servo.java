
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
import org.firstinspires.ftc.teamcode.autonomous.mecConstants;

@TeleOp(name = "Marco's Mecanum Bot with Servo", group = "debug")
public class Mecbot_Servo extends OpMode {

    public double angleToTarget;




    // PedroPathing
    private Follower follower;

    // Turret servo
    private Servo servo;

    // Field target coordinates
    private static final double TARGET_X = 90.0;
    private static final double TARGET_Y = 61.0;

    // ==========================================
    // TURRET CALIBRATION
    // ==========================================

    // Servo and turret calibration
    private static final double SERVO_CENTER = 0.5;

    @Override
    public void init() {

        follower = mecConstants.create(hardwareMap);

        servo = hardwareMap.get(Servo.class, "servo0");

        follower.setPose(new Pose(70.7, 9.8, Math.PI / 2.0));

        servo.setPosition(SERVO_CENTER);
    }

    @Override
    public void loop() {

        // ==========================================
        // DRIVETRAIN
        // ==========================================

        follower.manual(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x
        );

        follower.update();

        Pose robotPose = follower.pose();

        double deltaX = TARGET_X - robotPose.x();
        double deltaY = TARGET_Y - robotPose.y();
        servo.setPosition(angleToServo(robotPose.x(), robotPose.y()));
        telemetry.addData("Target Angle (Degrees)", angleToTarget * (180/Math.PI));
        telemetry.addData("Servo Position", servo.getPosition());
        telemetry.addData("Robot X:", robotPose.x());
        telemetry.addData("Robot Y:", robotPose.y());
        telemetry.addData("Robot Heading (Degrees)", robotPose.heading() * (180/Math.PI));
        telemetry.addData("Target distance (in)", Math.hypot(deltaX, deltaY));

        // ==========================================
        // INTAKE AND TRANSFER
        // ==========================================

        telemetry.update();
    }

    private double angleToServo(double x, double y) {
        angleToTarget = Math.atan2(y - TARGET_Y, x - TARGET_X);
        return (-(((angleToTarget)/(2*Math.PI))/(4.9))+0.5);
    }
}
