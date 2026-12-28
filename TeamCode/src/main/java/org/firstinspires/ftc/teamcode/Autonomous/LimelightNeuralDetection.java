package org.firstinspires.ftc.teamcode.autonomous;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import java.util.List;

@Autonomous(name = "Limelight Neural Detection", group = "Autonomous")
public class LimelightNeuralDetection extends LinearOpMode {

    private Limelight3A limelight;

    @Override
    public void runOpMode() {
        // 1. Initialize Limelight from hardwareMap
        limelight = hardwareMap.get(Limelight3A.class, "limelight");

        // 2. Switch to your Neural Detector pipeline index (0-9)
        limelight.pipelineSwitch(0);

        // 3. Start polling data (required, otherwise getLatestResult() returns null)
        limelight.start();

        waitForStart();

        while (opModeIsActive()) {

            LLResult result = limelight.getLatestResult();

            if (result != null && result.isValid()) {
                // Primary target offsets (in degrees / percentage)
                double tx = result.getTx(); // Horizontal offset (-29.8 to 29.8 deg)
                double ty = result.getTy(); // Vertical offset (-24.85 to 24.85 deg)
                double ta = result.getTa(); // Target area (0% to 100% of image)

                telemetry.addData("Primary Target X", tx);
                telemetry.addData("Primary Target Y", ty);
                telemetry.addData("Primary Area", ta);

                // Optional: Loop through ALL detected objects by class label
                List<LLResultTypes.DetectorResult> detections = result.getDetectorResults();
                for (LLResultTypes.DetectorResult detection : detections) {
                    String className = detection.getClassName(); // From labels.txt
                    double confidence = detection.getConfidence();
                    double detX = detection.getTargetXDegrees();
                    double detY = detection.getTargetYDegrees();

                    telemetry.addData("Detected", "%s (%.2f) at X: %.1f, Y: %.1f",
                            className, confidence, detX, detY);
                }
            } else {
                telemetry.addData("Vision", "No targets detected");
            }
            telemetry.update();
        }

        limelight.stop();
    }
}
