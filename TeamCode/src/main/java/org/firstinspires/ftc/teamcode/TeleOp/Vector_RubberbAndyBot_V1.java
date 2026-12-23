package org.firstinspires.ftc.teamcode.TeleOp;


import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "RubberbAndyBot", group = "teleop")
public class Vector_RubberbAndyBot_V1 extends OpMode
{

    DcMotor leftSide, rightSide, catapult;
    Servo flower, intake;

    @Override
    public void init() {

        flower = hardwareMap.get(Servo.class, "flower");
        intake = hardwareMap.get(Servo.class, "intake");

        leftSide = hardwareMap.get(DcMotor.class, "leftDrive");
        rightSide = hardwareMap.get(DcMotor.class, "rightDrive");
        catapult = hardwareMap.get(DcMotor.class, "catapult");

    }

    @Override
    public void loop()
    {

        leftSide.setPower(gamepad1.left_stick_y);
        rightSide.setPower(gamepad1.right_stick_y);

        if(gamepad1.left_trigger_pressed)
        {
            catapult.setPower(0.9);
        } else {
            catapult.setPower(0.0);
        }

        if(gamepad1.right_trigger_pressed)
        {
            flower.setPosition(0.9);
        } else {
            flower.setPosition(0.5);
        }

        if(gamepad1.dpad_up)
        {
            intake.setPosition(0.0);
        } else
        {
            if(gamepad1.dpad_down) {
                intake.setPosition(1.0);
            } else {
                intake.setPosition(0.5);
            }
        }
    }
}
