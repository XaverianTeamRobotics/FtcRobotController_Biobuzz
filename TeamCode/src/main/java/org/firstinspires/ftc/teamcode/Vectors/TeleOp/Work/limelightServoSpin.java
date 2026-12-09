package org.firstinspires.ftc.teamcode.Vectors.TeleOp.Work;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.Vectors.TeleOp.Full.BlueAllianceTeleOp4;

import java.util.List;

@TeleOp(name = "limelightServoSpin", group = "Sensors")
public class limelightServoSpin extends LinearOpMode {
    private Servo colorServo;
    private CRServo turretServo;
    private Limelight3A limelight;
    private DcMotor flywheel;     // motor4

    private static final double TURRET_GEAR_RATIO = 5.0;
    private static final double BASE_TURRET_GAIN  = 0.015;
    private static final double TURRET_P_GAIN     = BASE_TURRET_GAIN * TURRET_GEAR_RATIO;
    private static final double AIM_Y_OFFSET      = 4.0; // Hive offset adjustment

    private static final double LAUNCHER_SIZE_LARGE = 1.0;
    private static final double LAUNCHER_SIZE_SMALL = 0.0;
    private static final double LAUNCHER_SIZE_REST  = 0.5;


    @Override
    public void runOpMode() {
        limelight      = hardwareMap.get(Limelight3A.class, "limelight");
        colorServo     = hardwareMap.get(Servo.class, "colorServo");
        turretServo    = hardwareMap.get(CRServo.class, "servo0");
        flywheel       = hardwareMap.get(DcMotor.class, "motor4");

        colorServo.setPosition(LAUNCHER_SIZE_REST);
        limelight.pipelineSwitch(1);
        limelight.start();

        waitForStart();
        while (opModeIsActive()) {

            if (gamepad2.a) {
                updateTargetingAndFlywheelContinuous();
            } else {
                turretServo.setPower(gamepad2.right_stick_x);
                if (gamepad2.b) {
                    flywheel.setPower(0.85);
                } else {
                    flywheel.setPower(0.0);
                }
            }

            while (gamepad1.left_bumper) {
                colorServo.setPosition(LAUNCHER_SIZE_SMALL);
            }
            while (gamepad1.right_bumper) {
                colorServo.setPosition(LAUNCHER_SIZE_LARGE);
            }
            while (gamepad1.circle){
                colorServo.setPosition(LAUNCHER_SIZE_REST);
            }

            telemetry.addData("Flywheel Power", "%.2f %%", flywheel.getPower() * 100.0);
            telemetry.update();
        }

        limelight.stop();
    }

    private void updateTargetingAndFlywheelContinuous() {
        LLResult result = limelight.getLatestResult();

        if (result != null && result.isValid()) {
            List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();

            if (fiducials != null && !fiducials.isEmpty()) {
                for (LLResultTypes.FiducialResult fiducial : fiducials) {
                    Pose3D targetPose = fiducial.getRobotPoseTargetSpace();

                    if (targetPose != null) {
                        double targetYaw   = targetPose.getOrientation().getYaw(AngleUnit.DEGREES);
                        double targetPitch = targetPose.getOrientation().getPitch(AngleUnit.DEGREES);
                        double targetRoll  = targetPose.getOrientation().getRoll(AngleUnit.DEGREES);

                        if (Math.abs(targetPitch) > 45.0 || Math.abs(targetRoll) > 135.0 || Math.abs(targetYaw) > 90.0) {
                            continue;
                        }

                        double relY = targetPose.getPosition().y + AIM_Y_OFFSET;

                        double servoPower = Math.max(-1.0, Math.min(1.0, targetYaw * TURRET_P_GAIN));
                        turretServo.setPower(servoPower);

                        double targetFlywheelPower = calculateFlywheelPowerContinuous(relY);
                        flywheel.setPower(targetFlywheelPower);
                        return;
                    }
                }
            }
        }
        turretServo.setPower(0.0);
    }

    private double calculateFlywheelPowerContinuous(double distanceYInches) {
        double minDistance = 20.0;
        double maxDistance = 120.0;
        double minPower = 0.50;
        double maxPower = 0.98;

        double clampedY = Math.max(minDistance, Math.min(maxDistance, distanceYInches));
        return minPower + ((clampedY - minDistance) / (maxDistance - minDistance)) * (maxPower - minPower);
    }

    private BlueAllianceTeleOp4.DetectedColor getDetectedColor(int r, int g, int b, double distanceCm) {
        if (distanceCm > 5.0) return BlueAllianceTeleOp4.DetectedColor.NONE;
        if (r > 1.2 * b && g > 1.2 * b && r > 50 && g > 50) return BlueAllianceTeleOp4.DetectedColor.YELLOW;
        if (r > g && r > b) return BlueAllianceTeleOp4.DetectedColor.RED;
        if (b > r && b > g) return BlueAllianceTeleOp4.DetectedColor.BLUE;
        return BlueAllianceTeleOp4.DetectedColor.NONE;
    }
}