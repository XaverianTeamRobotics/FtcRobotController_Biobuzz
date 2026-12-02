package org.firstinspires.ftc.teamcode.Vectors.RubberBandyBot;

import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "RubberBandyBot TeleOp 1", group = "RubberBandyBot")
public class TeleOp1 extends LinearOpMode {

    // Declare OpMode members.
    private ElapsedTime runtime = new ElapsedTime();
    private DcMotor leftDrive;
    private DcMotor rightDrive;
    private DcMotor motorCatapult;

    private CRServo rollerI;
    private CRServo rollerF;

    //private Servo stick;

    double leftPower;
    double rightPower;

    /*
     * These values control the speed of the intake rollers.
     * Adjust as needed.
     */
    double in = 1.0;
    double out = -1.0;

    /*
     *The following sets up the three styles of drive type
     */
    private enum DriveStyle {
        SPLIT_ARCADE,
        ARCADE,
        TANK
    }
    private DriveStyle drive = DriveStyle.SPLIT_ARCADE;//Select drive mode

    /*
     * These constants control the catapult's fire speed.
     * Adjust as needed.
     */
    private static final double WIND = 0.65;

    /*
     * These costants control the position of the stick flower mechanism.
     */
    //private static final double STICKOUT = 0.65;
    //private static final double STICKIN = 0.46;


    @Override
    public void runOpMode() {
        telemetry.addData("Status", "Initialized");
        telemetry.update();

        leftDrive = hardwareMap.dcMotor.get("leftDrive");
        rightDrive = hardwareMap.dcMotor.get("rightDrive");
        motorCatapult = hardwareMap.dcMotor.get("catapult");
        rollerI = hardwareMap.crservo.get("intake");
        rollerF = hardwareMap.crservo.get("flower");
        //stick = hardwareMap.servo.get("stick");

        leftDrive.setDirection(DcMotorSimple.Direction.FORWARD);
        rightDrive.setDirection(DcMotorSimple.Direction.REVERSE);
        motorCatapult.setDirection(DcMotorSimple.Direction.REVERSE);
        rollerI.setDirection(DcMotorSimple.Direction.REVERSE);
        rollerF.setDirection(DcMotorSimple.Direction.FORWARD);

        //stick.setPosition(STICKIN);

        waitForStart();
        runtime.reset();

        while (opModeIsActive()) {

            //Drive Control
            double y = gamepad1.left_stick_y; // pushing stick forward gives negative value
            double x = -gamepad1.left_stick_x;
            double rx = -gamepad1.right_stick_x;

            double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);


            if (drive == DriveStyle.SPLIT_ARCADE) { // split arcade drive
                leftPower = (y + rx) / denominator;
                rightPower = (y - rx) / denominator;
            } else if (drive == DriveStyle.ARCADE) { // arcade drive
                leftPower = (y + x) / denominator;
                rightPower = (y - x) / denominator;
            } else if (drive == DriveStyle.TANK) { // tank drive
                leftPower = gamepad1.left_stick_y;
                rightPower = gamepad1.right_stick_y;
            }

            // Send calculated power to wheels
            leftDrive.setPower(leftPower);
            rightDrive.setPower(rightPower);

            // Flower Stick control
            /*if (gamepad1.a) {
                stick.setPosition(STICKIN);
            } else if (gamepad1.x) {
                stick.setPosition(STICKOUT);
            }
*/
            //Intake control
            if (gamepad1.left_bumper) {
                rollerI.setPower(in);
                rollerF.setPower(in);
            }else if (gamepad1.right_bumper) {
                rollerI.setPower(out);
                rollerF.setPower(out);
            } else {
                rollerI.setPower(0);
                rollerF.setPower(0);
            }

            if (gamepad1.right_trigger > 0) {
                motorCatapult.setPower(WIND);
            } else {
                motorCatapult.setPower(0);
            }

            telemetry.addData("Status", "Run Time: " + runtime.toString());

            // Telemetry data for drive type
            if (drive == DriveStyle.SPLIT_ARCADE) {
                telemetry.addData("Style","SplitArcade");
            } else if (drive == DriveStyle.ARCADE) {
                telemetry.addData("Style","Arcade");
            } else if (drive == DriveStyle.TANK) {
                telemetry.addData("Style","Tank");
            }

            // Telemetry data for catapult status
            if (motorCatapult.getPower() == WIND) {
                telemetry.addData("Catapult Status","Wind");
            } else {
                telemetry.addData("Catapult Status","Off");
            }

            //telemetry.addData("Stick Position", stick.getPosition());
            telemetry.update();
        }
    }
}