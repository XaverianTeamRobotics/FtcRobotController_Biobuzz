package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "servo test", group = "debug")
public class servoTest extends OpMode {
    @Override
    public void init() {
        Servo servo = hardwareMap.get(Servo.class, "servo0");
        servo.setPosition(0.5);
    }

    @Override
    public void loop() {
    }
}
