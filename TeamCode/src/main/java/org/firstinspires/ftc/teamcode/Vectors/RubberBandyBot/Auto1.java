package org.firstinspires.ftc.teamcode.Vectors.RubberBandyBot;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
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

@Autonomous(name="RubberBandyBot Auto 1", group="RubberBandyBot")
//@Disabled

public class Auto1 extends LinearOpMode {

    // The code below is used to set the parameters for the drive method.
    static final double COUNTS_PER_MOTOR_REV = 537.6; // eg: NeveRest 19.2:1
    static final double DRIVE_GEAR_REDUCTION = 1.0;   // No External Gearing
    static final double WHEEL_DIAMETER_INCHES = 3.0;  // For figuring circumference
    static final double COUNTS_PER_INCH = (COUNTS_PER_MOTOR_REV * DRIVE_GEAR_REDUCTION) /
            (WHEEL_DIAMETER_INCHES * 3.1415);
    static final double DRIVE_SPEED = 0.5; // # Between 0.1 and 1.0; larger is faster
    static final double TURN_SPEED = 0.5; // # Between 0.1 and 1.0; larger is faster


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

    int delay = 0;

    /*
     * These constants control the catapult's wind speed.
     * Adjust as needed.
     */
    private static final double WIND = 0.65;

    /*
     * These constants control the intake's roller speeds.
     * Adjust as needed.
     */
    private static final double INTAKE = 1.0;
    private static final double OUTTAKE = -1.0;

    @Override
    public void runOpMode() {
        telemetry.addData("Status", "Initialized");
        telemetry.update();

        /* Initialize the hardware variables. Note that the strings used here as parameters
         * to 'get' must correspond to the names assigned during the robot configuration
         * step (using the FTC Robot Controller app on the phone).
         */
        leftDrive = hardwareMap.dcMotor.get("leftDrive");
        rightDrive = hardwareMap.dcMotor.get("rightDrive");
        motorCatapult = hardwareMap.dcMotor.get("catapult");
        rollerI = hardwareMap.crservo.get("intake");
        rollerF = hardwareMap.crservo.get("flower");
        //stick = hardwareMap.servo.get("stick");

        /* Most robots need the motor on one side to be reversed to drive forward
         * If the robot is driving opposite directions than expected change
         * "REVERSE" to "FORWARD" or vice-versa. This also applies to the catapult.
         */
        leftDrive.setDirection(DcMotorSimple.Direction.REVERSE);
        rightDrive.setDirection(DcMotorSimple.Direction.FORWARD);
        motorCatapult.setDirection(DcMotorSimple.Direction.REVERSE);
        rollerI.setDirection(DcMotorSimple.Direction.REVERSE);
        rollerF.setDirection(DcMotorSimple.Direction.FORWARD);

        leftDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        leftDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        /*
         * The code below creates a delay for the start of Auto. This can be useful
         * for coordinating the tipping of the goal with an alliance partner.
         * After initializing the auto mode, use the dpad up/down buttons to increase
         * or decrease the time (in seconds) before the action starts.
         */
        while (!isStarted() && !isStopRequested()){
            telemetry.addData("Press","DPadUp or DPadDown");
            if(gamepad1.dpadUpWasPressed()){
                delay = (delay + 1000);
            } else if (gamepad1.dpadDownWasPressed()){
                if ((delay == 1000)||(delay <1000)){
                    delay = 0;
                } else{
                    delay = (delay - 1000);
                }
            }
            telemetry.addData("Delay (Seconds)", (delay/1000));
            telemetry.update();
        }

        // Wait for the game to start (driver presses PLAY)
        waitForStart();
        runtime.reset();

        // run until the end of the match (driver presses STOP)
        while (opModeIsActive()) {
            sleep(delay);
            launch();
            launch();
            launch();
            launch();
            launch();
            encoderDrive(DRIVE_SPEED, 18, 18, 5.0);   //Drive Forward

            // Show the elapsed game time and wheel information
            telemetry.addData("Status", "Run Time: " + runtime.toString());
            telemetry.addData("Left Encoder", leftDrive.getCurrentPosition());
            telemetry.addData("Right Encoder", rightDrive.getCurrentPosition());
            telemetry.update();
            break;
        }
    }

    // Method to perform a relative move, based on encoder counts.
    public void encoderDrive(double speed, double leftInches, double rightInches, double timeoutS) {
        int newLeftTarget;
        int newRightTarget;

        if (opModeIsActive()) {
            newLeftTarget = leftDrive.getCurrentPosition() + (int) (leftInches * COUNTS_PER_INCH);
            newRightTarget = rightDrive.getCurrentPosition() + (int) (rightInches * COUNTS_PER_INCH);
            leftDrive.setTargetPosition(newLeftTarget);
            rightDrive.setTargetPosition(newRightTarget);

            leftDrive.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            rightDrive.setMode(DcMotor.RunMode.RUN_TO_POSITION);

            runtime.reset();
            leftDrive.setPower(Math.abs(speed));
            rightDrive.setPower(Math.abs(speed));

            while (opModeIsActive() &&
                    (runtime.seconds() < timeoutS) &&
                    (leftDrive.isBusy() && rightDrive.isBusy())) {

                telemetry.addData("Running to", " %7d :%7d", newLeftTarget, newRightTarget);
                telemetry.addData("Currently at", " at %7d :%7d",
                        leftDrive.getCurrentPosition(), rightDrive.getCurrentPosition());
                telemetry.update();
            }

            leftDrive.setPower(0);
            rightDrive.setPower(0);

            leftDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            rightDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

            sleep(250); // Pause after each move
        }
    }

    // Method to activate the launching mechanism one time.
    public void launch() {

        if (opModeIsActive()) {
            motorCatapult.setPower(WIND);
            sleep(1000);
            motorCatapult.setPower(0);
            sleep(500);
        }
    }


}