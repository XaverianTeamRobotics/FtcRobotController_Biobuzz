package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import android.graphics.Color;

import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.hardware.OpticalDistanceSensor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.SwitchableLight;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@TeleOp(name = "Vector Color SERVO  ", group = "teleop")
public class Vector_Color_Servo1 extends OpMode {

    private NormalizedColorSensor colorSensor;
    final float[] hsvValues = new float[3];


    //Servo for lifter plate 1
    Servo exchange1Servo;
    Servo exchange2Servo;

    // Tune these presets (0.0 to 1.0) after testing with telemetry
    private static final double ZERO_POS   = 0.50;
    private static final double POLLEN_POS = 1.0;
    private static final double NECTAR_POS  = 0.82;
    private static final double NUDGE_STEP = 0.002;
    private static final double EXCHANGE2TARGET_POS = 1.0;

    double targetPos = ZERO_POS;
    double currentPos = ZERO_POS;
    // Speed in servo position units per second (0.5 = full 0->1 travel in 2 seconds)
    private static final double SERVO_SPEED = 0.50;
    ElapsedTime loopTimer ;
    double targetPos2 = ZERO_POS;
    boolean startMove = false;
    boolean launch = false;


    @Override
    public void init() {
        colorSensor = hardwareMap.get(NormalizedColorSensor.class, "colorSensor");
        colorSensor.setGain(2);

        exchange1Servo = hardwareMap.get(Servo.class, "exchange1Servo");
        exchange1Servo.setPosition(ZERO_POS);

        exchange2Servo = hardwareMap.get(Servo.class, "exchange2Servo");
        exchange2Servo.setPosition(ZERO_POS);

        loopTimer = new ElapsedTime();
        loopTimer.reset();

        if (colorSensor instanceof SwitchableLight) {
            ((SwitchableLight) colorSensor).enableLight(true);
        }
    }

    @Override
    public void loop() {

        //for incremental moving of exchange 2 servo
        double dt = loopTimer.seconds();
        loopTimer.reset();

        NormalizedRGBA colors = colorSensor.getNormalizedColors();
        Color.colorToHSV(colors.toColor(), hsvValues);

        double distanceCm = Double.NaN;
        if (colorSensor instanceof DistanceSensor) {
            distanceCm = ((DistanceSensor) colorSensor).getDistance(DistanceUnit.CM);
        }

        // Gate color checks by distance so background light does not trigger false hits
        String detected = "none";
        if (distanceCm < 5.0) {
            float hue = hsvValues[0];
            if (hue < 30 || hue > 330) {
                detected = "red";
            } else if (hue > 200 && hue < 260) {
                detected = "blue";
            } else if (hue >89 && hue < 95) {
                detected = "yellow";
            }
        }

        if(gamepad1.triangle)
        {
            if (detected.equals("red") || detected.equals("blue")) {
                exchange1Servo.setPosition(NECTAR_POS);

            } else if (detected.equals("yellow")) {
                exchange1Servo.setPosition(POLLEN_POS);
            }
        }

        if(gamepad1.cross)
        {
            exchange1Servo.setPosition(ZERO_POS);
        }



        if(gamepad1.square)
        {
            targetPos = EXCHANGE2TARGET_POS;

            startMove = true;


        }

        if(startMove)
        {
            // Keep target inside safe mechanical stops
            targetPos = Range.clip(targetPos, ZERO_POS, EXCHANGE2TARGET_POS);

            // Step currentPos toward targetPos without overshooting
            double maxStep = SERVO_SPEED * dt;
            double error = targetPos - currentPos;

            if (Math.abs(error) <= maxStep) {
                currentPos = targetPos;
            } else {
                currentPos += Math.signum(error) * maxStep;
            }

            exchange2Servo.setPosition(currentPos);

        }

        if(gamepad1.circle)
        {
            launch = true;
            startMove = false;
            // do something about lanching the ball here.
            exchange2Servo.setPosition(ZERO_POS);
            exchange1Servo.setPosition(ZERO_POS);
        }

        launch = false;

        telemetry.addData("Detected", detected);
        telemetry.addData("Distance (cm)", "%.2f", distanceCm);
        telemetry.addData("Hue", "%.1f", hsvValues[0]);
        telemetry.addData("RGBA", "R:%.3f G:%.3f B:%.3f A:%.3f",
                colors.red, colors.green, colors.blue, colors.alpha);

        telemetry.addData("Target Position", "%.3f", targetPos);
        telemetry.addData("Commanded Position", "%.3f", exchange1Servo.getPosition());

        telemetry.addData("Current Pos", "%.3f", currentPos);
        telemetry.addData("Target Pos", "%.3f", targetPos);
        telemetry.addData("Loop dt (ms)", "%.1f", dt * 1000.0);

        telemetry.update();

    }
}
