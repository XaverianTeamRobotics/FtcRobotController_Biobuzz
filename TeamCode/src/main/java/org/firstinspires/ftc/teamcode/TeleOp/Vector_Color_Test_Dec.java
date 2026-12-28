package org.firstinspires.ftc.teamcode.TeleOp;


import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import android.graphics.Color;

import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.hardware.OpticalDistanceSensor;
import com.qualcomm.robotcore.hardware.SwitchableLight;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@TeleOp(name = "Vector Color Dec  ", group = "teleop")
public class Vector_Color_Test_Dec extends OpMode {

    private NormalizedColorSensor colorSensor;
    final float[] hsvValues = new float[3];

   // NormalizedColorSensor sensor = hardwareMap.get(NormalizedColorSensor.class, "colorSensor");

     //float dist = ((OpticalDistanceSensor) sensor).getLightDetected();
     //telemetry.addData("R/G/B", "%.2f %.2f %.2f", rgba.red, rgba.green, rgba.blue);
    //telemetry.addData("Light", "%.3f", dist);



    @Override
    public void init() {
        colorSensor = hardwareMap.get(NormalizedColorSensor.class, "colorSensor");
        colorSensor.setGain(2);

        if (colorSensor instanceof SwitchableLight) {
            ((SwitchableLight) colorSensor).enableLight(true);
        }
    }

    @Override
    public void loop() {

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

        telemetry.addData("Detected", detected);
        telemetry.addData("Distance (cm)", "%.2f", distanceCm);
        telemetry.addData("Hue", "%.1f", hsvValues[0]);
        telemetry.addData("RGBA", "R:%.3f G:%.3f B:%.3f A:%.3f",
                colors.red, colors.green, colors.blue, colors.alpha);
        telemetry.update();

    }
}
