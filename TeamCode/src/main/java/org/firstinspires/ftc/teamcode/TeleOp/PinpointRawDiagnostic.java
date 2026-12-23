package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

@TeleOp(name = "Pinpoint Raw Diagnostic", group = "Diagnostic")
public class PinpointRawDiagnostic extends LinearOpMode {

    @Override
    public void runOpMode() {
        GoBildaPinpointDriver pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        // Configure pod type and offsets to match your Constants
        pinpoint.setOffsets(-0.7491778576467919, -0.6242441943311315, DistanceUnit.INCH);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.REVERSED,
                GoBildaPinpointDriver.EncoderDirection.FORWARD
        );

        // Keep the robot completely still during this call
        pinpoint.resetPosAndIMU();

        telemetry.addLine("Pinpoint initialized. Keep robot still and press Play.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            pinpoint.update();

            Pose2D pos = pinpoint.getPosition();

            telemetry.addData("Device Status", pinpoint.getDeviceStatus());
            telemetry.addData("Loop Frequency (Hz)", String.format("%.1f", pinpoint.getFrequency()));
            telemetry.addData("Heading (Degrees)", String.format("%.2f", pos.getHeading(AngleUnit.DEGREES)));
            telemetry.addData("Heading (Radians)", String.format("%.4f", pos.getHeading(AngleUnit.RADIANS)));
            telemetry.addData("X Position (in)", String.format("%.2f", pos.getX(DistanceUnit.INCH)));
            telemetry.addData("Y Position (in)", String.format("%.2f", pos.getY(DistanceUnit.INCH)));
            telemetry.addData("Raw X Encoder Ticks", pinpoint.getEncoderX());
            telemetry.addData("Raw Y Encoder Ticks", pinpoint.getEncoderY());
            telemetry.update();
        }
    }
}
