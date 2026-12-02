package org.firstinspires.ftc.teamcode.TeleOp;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.autonomous.Constants;

@TeleOp(name = "Example TeleOp")
public class pedroMecanumBot extends OpMode {

    private Follower follower;
    Servo servo;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        servo = hardwareMap.get(Servo.class, "servo0");
        follower.setPose(new Pose(70.7,9.8,Math.PI/2));
        servo.setPosition(0.5);
    }

    @Override
    public void loop() {
        follower.manual(
                -gamepad1.left_stick_y,
                gamepad1.left_stick_x,
                gamepad1.right_stick_x
        );
        follower.update();
        Pose robotPose = follower.pose();
        //servo.setPosition((robotPose.heading()+Math.atan((robotPose.x()-122)/(robotPose.y()-122)))/2*Math.PI);
        servo.setPosition(0.5-(robotPose.heading())/(4*Math.PI));
        telemetry.addData("x: ", robotPose.x());
        telemetry.addData("y: ", robotPose.y());
        telemetry.addData("servo: ", servo.getPosition());
    }
}