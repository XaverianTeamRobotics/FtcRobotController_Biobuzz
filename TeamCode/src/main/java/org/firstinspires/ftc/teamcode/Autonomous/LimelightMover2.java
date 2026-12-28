package org.firstinspires.ftc.teamcode.autonomous;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
// TODO: Ensure mecConstants is imported from your constants package

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import java.util.List;

@Autonomous(name = "Limelight Robot Mover 2", group = "Autonomous")
public class LimelightMover2 extends LinearOpMode {
    private Limelight3A limelight;
    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final Pose start = poseFactory.of(79.9793, 9.2982, 90);
    private final Pose path1 = poseFactory.of(108.0562, 31.6614, 90);
    private final Pose path1Control1 = poseFactory.of(77.6156, 35.6781, 0);
    private final Pose path1Control2 = poseFactory.of(106.0764, 16.7686, 0);
    private final Pose point2 = poseFactory.of(118.1812, 70.9599, 90);
    private double pollenx = 0.0;
    private double polleny = 0.0;
    private Pose pollenPose = poseFactory.of(pollenx, polleny, 90);
    private Pose robotPose;
    private boolean searching = true;
    private boolean targetAcquired = false; // Prevents repeatedly driving into the wall after arriving

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, path1()),
                follow(follower, path2())
        );
    }

    @Override
    public void runOpMode() {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(0);
        limelight.start();
        Scheduler.reset();
        follower = mecConstants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            // Convert heading from radians back to degrees when constructing Pose via PoseFactory.degrees()
            double currentHeadingDeg = Math.toDegrees(follower.pose().heading());
            robotPose = poseFactory.of(follower.pose().x(), follower.pose().y(), currentHeadingDeg);
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading (deg)", currentHeadingDeg);

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            LLResult result = limelight.getLatestResult();
            if (result != null && result.isValid() && !follower.isBusy() && searching && !targetAcquired) {
                double tx = result.getTx(); // Horizontal offset (-29.8 to 29.8 deg)
                double ty = result.getTy(); // Vertical offset (-24.85 to 24.85 deg)
                double ta = result.getTa(); // Target area (0% to 100% of image)

                telemetry.addData("Primary Target X", tx);
                telemetry.addData("Primary Target Y", ty);
                telemetry.addData("Primary Area", ta);

                if (ta > 0) {
                    // FIX 1: follower.pose().heading() is in RADIANS, so subtract tx in radians
                    // Note: If the robot still turns the wrong way horizontally, change '-' to '+' (e.g., if camera is upside down)
                    double targetAngleRad = follower.pose().heading() - Math.toRadians(tx);

                    // FIX 2: Cap maximum travel distance (e.g., 36 inches) so a small 'ta' doesn't send it into the wall
                    double distance = Math.min(36.0, 31.75 / Math.sqrt(ta));

                    pollenx = follower.pose().x() + (distance * Math.cos(targetAngleRad));
                    polleny = follower.pose().y() + (distance * Math.sin(targetAngleRad));

                    telemetry.addData("Calculated Distance", distance);
                    telemetry.addData("Pollen X", pollenx);
                    telemetry.addData("Pollen Y", polleny);

                    // Update pollenPose with the new coordinates (heading in degrees for PoseFactory.degrees())
                    pollenPose = poseFactory.of(pollenx, polleny, Math.toDegrees(targetAngleRad));

                    // Start the path ONCE and lock out repeat triggers
                    follower.follow(Paths.line(robotPose, pollenPose).constant(pollenPose));
                    follower.update();
                    searching = false;
                    targetAcquired = true;
                }

                List<LLResultTypes.DetectorResult> detections = result.getDetectorResults();
                for (LLResultTypes.DetectorResult detection : detections) {
                    String className = detection.getClassName();
                    double confidence = detection.getConfidence();
                    double detX = detection.getTargetXDegrees();
                    double detY = detection.getTargetYDegrees();
                    telemetry.addData("Detected", "%s (%.2f) at X: %.1f, Y: %.1f", className, confidence, detX, detY);
                }
            } else if (searching && !targetAcquired) {
                telemetry.addData("Vision", "No targets detected");
            }

            if (!searching && !follower.isBusy()) {
                searching = true;
            }

            telemetry.update();
        }
    }

    public Path path1() {
        return Paths.curve(start, path1Control1, path1Control2, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.line(path1, point2).constant(point2);
    }
}
