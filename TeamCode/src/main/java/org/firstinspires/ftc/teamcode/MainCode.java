/* Copyright (c) 2025 FIRST. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted (subject to the limitations in the disclaimer below) provided that
 * the following conditions are met:
 *
 * Redistributions of source code must retain the above copyright notice, this list
 * of conditions and the following disclaimer.
 *
 * Redistributions in binary form must reproduce the above copyright notice, this
 * list of conditions and the following disclaimer in the documentation and/or
 * other materials provided with the distribution.
 *
 * Neither the name of FIRST nor the names of its contributors may be used to endorse or
 * promote products derived from this software without specific prior written permission.
 *
 * NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY'S PATENT RIGHTS ARE GRANTED BY THIS
 * LICENSE. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */
package org.firstinspires.ftc.teamcode;

import android.util.Log;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.drivers.GoBildaPinpointDriver;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;

import java.util.List;

/*
 * This OpMode illustrates how to program your robot to drive field relative.  This means
 * that the robot drives the direction you push the joystick regardless of the current orientation
 * of the robot.
 *
 * This OpMode assumes that you have four mecanum wheels each on its own motor named:
 *   front_left_motor, front_right_motor, back_left_motor, back_right_motor
 *
 *   and that the left motors are flipped such that when they turn clockwise the wheel moves backwards
 *
 * Use Android Studio to Copy this Class, and Paste it into your team's code folder with a new name.
 * Remove or comment out the @Disabled line to add this OpMode to the Driver Station OpMode list
 *
 */
@TeleOp(name = "Main TeleOp", group = "Robot")

public class MainCode extends OpMode {
    // This declares the four motors needed
    DcMotorEx frontLeftDrive;
    DcMotorEx frontRightDrive;
    DcMotorEx backLeftDrive;
    DcMotorEx backRightDrive;

    DcMotorEx flyWheel1;
    DcMotorEx flyWheel2;

    DcMotor intake;

    //servo declaration
    Servo pusher1;
    Servo angler1;
    Servo angler2;

    public double yOffset = 150; // mm
    public double xOffset = -30; // mmx

    public static int velocity;
    public static double tolerance;

    public Pose2D positions;

    GoBildaPinpointDriver pinpointDriver;

    public DistanceUnit distUnit = DistanceUnit.INCH;
    public AngleUnit headingUnit = AngleUnit.DEGREES;

    private static final double SERVO1_POS_A = 0.0;
    private static final double SERVO1_POS_B = -0.5;
    private static final double SERVO2_POS_A = 1.0;
    private static final double SERVO2_POS_B = 0.5;

    // This declares the IMU needed to get the current direction the robot is facing
    IMU imu;

    double maxPower = 1.0;
    double maxSpeed = 4000;  // make this slower for outreaches

    // Adjust these numbers to suit your robot.
    final double DESIRED_DISTANCE = 12.0; //  this is how close the camera should get to the target (inches)

    //  Set the GAIN constants to control the relationship between the measured position error, and how much power is
    //  applied to the drive motors to correct the error.
    //  Drive = Error * Gain    Make these values smaller for smoother control, or larger for a more aggressive response.
    final double SPEED_GAIN  =  0.02  ;   //  Forward Speed Control "Gain". e.g. Ramp up to 50% power at a 25 inch error.   (0.50 / 25.0)
    final double STRAFE_GAIN =  0.015 ;   //  Strafe Speed Control "Gain".  e.g. Ramp up to 37% power at a 25 degree Yaw error.   (0.375 / 25.0)
    final double TURN_GAIN   =  0.01  ;   //  Turn Control "Gain".  e.g. Ramp up to 25% power at a 25 degree error. (0.25 / 25.0)

    final double MAX_AUTO_SPEED = 0.5;   //  Clip the approach speed to this max value (adjust for your robot)
    final double MAX_AUTO_STRAFE= 0.5;   //  Clip the strafing speed to this max value (adjust for your robot)
    final double MAX_AUTO_TURN  = 0.3;

    double targetHeading = 0.0;
    boolean holdingHeading = false;

    boolean targetFound     = false;    // Set to true when an AprilTag target is detected
    double  drive           = 0;        // Desired forward power/speed (-1 to +1)
    double  strafe          = 0;        // Desired strafe power/speed (-1 to +1)
    double  turn            = 0;        // Desired turning power/speed (-1 to +1)

    boolean wheelsOn = false;
    boolean intakeOn = false;

    boolean pointToTag = false;

    ElapsedTime wheelWait = new ElapsedTime(0);
    ElapsedTime stuckBall = new ElapsedTime(0);
    ElapsedTime intakeTime = new ElapsedTime(0);

    boolean stuck = false;

    private static final boolean USE_WEBCAM = true;  // Set true to use a webcam, or false for a phone camera
    private static final int DESIRED_TAG_ID = -1;     // Choose the tag you want to approach or set to -1 for ANY tag.
    private VisionPortal visionPortal;               // Used to manage the video source.
    private AprilTagProcessor aprilTag;              // Used for managing the AprilTag detection process.
    private AprilTagDetection desiredTag = null;

    double angler1Pos = 0.25;
    double angler2Pos = 0.45;

    double distance = 0;

    double flyWheelMaxSpeed = 1800;
    double flyWheelPower = 0.4;
    double intakePower = 1.0;

    @Override
    public void init() {
        frontLeftDrive = hardwareMap.get(DcMotorEx.class, "frontLeft");
        frontRightDrive = hardwareMap.get(DcMotorEx.class, "frontRight");
        backLeftDrive = hardwareMap.get(DcMotorEx.class, "backLeft");
        backRightDrive = hardwareMap.get(DcMotorEx.class, "backRight");

        pinpointDriver = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpointDriver.setOffsets(xOffset, yOffset);
        Pose2D initialPos = new Pose2D(DistanceUnit.INCH, 0, 0, AngleUnit.DEGREES, 0);

        pinpointDriver.setPosition(initialPos);
        pinpointDriver.initialize();
        positions = pinpointDriver.getPosition();
        flyWheel1 = hardwareMap.get(DcMotorEx.class, "flywheel1");
        flyWheel2 = hardwareMap.get(DcMotorEx.class, "flywheel2");

        intake = hardwareMap.get(DcMotor.class, "intake");

        // We set the left motors in reverse which is needed for drive trains where the left
        // motors are opposite to the right ones.
        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);

        flyWheel2.setDirection(DcMotor.Direction.REVERSE);

        intake.setDirection(DcMotorSimple.Direction.REVERSE);

        // This uses RUN_USING_ENCODER to be more accurate.   If you don't have the encoder
        // wires, you should remove these
        frontLeftDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        frontRightDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backLeftDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backRightDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        frontLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        flyWheel1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        flyWheel2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        imu = hardwareMap.get(IMU.class, "imu");
        // This needs to be changed to match the orientation on your robot
        RevHubOrientationOnRobot.LogoFacingDirection logoDirection =
                RevHubOrientationOnRobot.LogoFacingDirection.UP;
        RevHubOrientationOnRobot.UsbFacingDirection usbDirection =
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;

        RevHubOrientationOnRobot orientationOnRobot = new
                RevHubOrientationOnRobot(logoDirection, usbDirection);
        imu.initialize(new IMU.Parameters(orientationOnRobot));

        // Servos
        pusher1 = hardwareMap.get(Servo.class, "pusher1");

        angler1 = hardwareMap.get(Servo.class, "angler1");
        angler2 = hardwareMap.get(Servo.class, "angler2");

        // Start positions
        pusher1.setPosition(0.65);
        angler1.setPosition(angler1Pos);
        angler2.setPosition(angler2Pos);

        flyWheel1.setVelocity(0.0);
        flyWheel2.setVelocity(0.0);

        intake.setPower(0.0);

        telemetry.addData("PID Coefficients", flyWheel1.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER));

        //adjust PID coefficients for flywheel motors to make it spin up faster
        PIDFCoefficients adjustedPID = new PIDFCoefficients(7.5, 1.0, 0.5, 0.000186);
        flyWheel1.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, adjustedPID);
        flyWheel2.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, adjustedPID);

        initAprilTag();

        if (USE_WEBCAM)
            setManualExposure(6, 250);
        }

    @Override
    public void loop() {
        //intake on/off
        if (gamepad1.bWasPressed()) {
            intakeOn = !intakeOn;
            if (intakeOn) {
                intakeTime.reset();
            }
        }

        //spit balls out if stuck
        if (gamepad1.y && !stuck) {
            intake.setPower(-intakePower);
        } else if (stuck) {
            intake.setPower(-1.0);
        } else if (intakeOn) {
            if (wheelsOn && intakeTime.milliseconds() >= 1500) {
                intake.setPower(0.0);
                intakeOn = false;
            } else {
                intake.setPower(intakePower);
            }
        } else {
            intake.setPower(0.0);
        }
        if (!stuck) {
            stuckBall.reset();
        } else {
            intake.setPower(-1.0);
        }
        if (gamepad1.xWasPressed() && !stuck) {
            stuck = true;
        }
        if (stuckBall.milliseconds() > 10 && stuckBall.milliseconds() <= 75) {
            intake.setPower(-1.0);
        }
        if (stuckBall.milliseconds() > 75 && stuckBall.milliseconds() <= 225) {
            intake.setPower(1.0);
        }
        if (stuckBall.milliseconds() > 225) {
            stuck = false;
        }


        //flywheel on/off
        if (gamepad1.aWasPressed()) {
            wheelsOn = !wheelsOn;
        }
        if (wheelsOn) {
            flyWheel1.setVelocity(flyWheelMaxSpeed * flyWheelPower);
            flyWheel2.setVelocity(flyWheelMaxSpeed * flyWheelPower);
        } else {
            flyWheel1.setVelocity(0.0);
            flyWheel2.setVelocity(0.0);
        }

        //shooting code
        if (gamepad1.rightBumperWasPressed()
                && flyWheel1.getVelocity() >= flyWheelPower*flyWheelMaxSpeed*0.95
                && flyWheel2.getVelocity() >= flyWheelPower*flyWheelMaxSpeed*0.95
                && Math.abs(flyWheel1.getVelocity() - flyWheel2.getVelocity()) <= 20) {
            wheelWait.reset();
            Log.d("Shot at wheel speed", flyWheel1.getVelocity() + " " + flyWheel2.getVelocity());
        }

        if (wheelWait.milliseconds() >= 0 && wheelWait.milliseconds() < 500) {
            pusher1.setPosition(1.0);
        } else {
            pusher1.setPosition(0.65);
        }

        //flywheel power adjust
        if (gamepad1.dpadDownWasPressed()) {
            if (flyWheelPower <= 0.05) {
                flyWheelPower = 0.0;
            } else {
                flyWheelPower -= 0.1;
            }
        }
        if (gamepad1.dpadUpWasPressed()) {
            if (flyWheelPower >= 0.95) {
                flyWheelPower = 1.0;
            } else {
                flyWheelPower += 0.1;
            }
        }

        //adjust intake power
        if (gamepad1.dpadLeftWasPressed()) {
            if (intakePower <= 0.05) {
                intakePower = 0.0;
            } else {
                intakePower -= 0.1;
            }
        }
        if (gamepad1.dpadRightWasPressed()) {
            if (intakePower >= 0.95) {
                intakePower = 1.0;
            } else {
                intakePower += 0.1;
            }
        }

        //April Tags
        targetFound = false;
        desiredTag  = null;

        // Step through the list of detected tags and look for a matching tag
        List<AprilTagDetection> currentDetections = aprilTag.getDetections();
        for (AprilTagDetection detection : currentDetections) {
            //check tag validity
            if (detection.metadata != null) {
                //  Check to see if we want to track towards this tag.
                if ((DESIRED_TAG_ID < 0) || (detection.id == DESIRED_TAG_ID)) {
                    //found tag needed
                    targetFound = true;
                    desiredTag = detection;
                    break;
                }
            }
        }

        //tell the driver what tags are seen
        if (targetFound) {
            telemetry.addData("Tag found", desiredTag.metadata.name,desiredTag.id, "Press Left-Bumper to Drive to Target\n");
            telemetry.addData("Found", "ID %d (%s)", desiredTag.id, desiredTag.metadata.name);
        } else {
            telemetry.addData("No tags","Move around to find sum");
        }


        //AUTOAIM CODE
        //start angling to found tag
//        if (gamepad1.leftBumperWasPressed()) {
//            pointToTag = true;
//        }

        //stop turning when its good
        if (desiredTag != null && targetFound) {
            if (Math.abs(Range.clip(desiredTag.ftcPose.bearing * TURN_GAIN, -MAX_AUTO_TURN, MAX_AUTO_TURN)) <= 0.1) {
                pointToTag = false;
            }
        }

        if (pointToTag && !targetFound) {
            drive(0, 0, 0.1);
        }

        //If Left Bumper is being pressed, AND we have found the desired tag, turn to target automatically.
        if (pointToTag && targetFound) {

            // Determine heading, range and Yaw (tag image rotation) error so we can use them to control the robot automatically.
            double  rangeError      = (desiredTag.ftcPose.range - DESIRED_DISTANCE);
            double  headingError    = desiredTag.ftcPose.bearing;
            double  yawError        = desiredTag.ftcPose.yaw;

            // Use the speed and turn "gains" to calculate how we want the robot to move.
            drive  = Range.clip(rangeError * SPEED_GAIN, -MAX_AUTO_SPEED, MAX_AUTO_SPEED);
            turn   = Range.clip(headingError * TURN_GAIN, -MAX_AUTO_TURN, MAX_AUTO_TURN) ;
            strafe = Range.clip(-yawError * STRAFE_GAIN, -MAX_AUTO_STRAFE, MAX_AUTO_STRAFE);

            telemetry.addData("aiming...","Drive %5.2f, Strafe %5.2f, Turn %5.2f ", drive, strafe, turn);
            if (desiredTag != null) {
                angleToHoop(turn, strafe); //only pass in turn since we only want rotation and angle to hoop
            }

        }

        //send power to motors at desired direction and speed
        if (!pointToTag) {
            drive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
        }

        pinpointDriver.update();
        positions = pinpointDriver.getPosition();
        //debug
        telemetry.addData("Flywheel power", Math.round(flyWheelPower * 100) + "%");
        telemetry.addData("Intake power", Math.round(intakePower * 100) + "%");
        telemetry.addData("Flywheel speed", Math.round(flyWheel1.getVelocity()) + " " + Math.round(flyWheel2.getVelocity()));
        telemetry.addData("Required launch speed" , flyWheelPower*flyWheelMaxSpeed*0.90);
        telemetry.addData("Position", Math.round(positions.getX(distUnit)) + " " + Math.round(positions.getY(distUnit)) + " " + Math.round(positions.getHeading(headingUnit)));
        telemetry.addData("Intake timer", intakeTime.milliseconds());
        telemetry.update();
    }

    private void extracted() {
        stuckBall.reset();
    }

    // This routine drives the robot field relative
    private void driveFieldRelative(double forward, double right, double rotate) {
        // First, convert direction being asked to drive to polar coordinates
        double theta = Math.atan2(forward, right);
        double r = Math.hypot(right, forward);

        // Second, rotate angle by the angle the robot is pointing
        theta = AngleUnit.normalizeRadians(theta -
                imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS));

        // Third, convert back to cartesian
        double newForward = r * Math.sin(theta);
        double newRight = r * Math.cos(theta);

        // Finally, call the drive method with robot relative forward and right amounts
        drive(newForward, newRight, rotate);
    }

    // Thanks to FTC16072 for sharing this code!!
    public void drive(double forward, double right, double rotate) {
        // This calculates the power needed for each wheel based on the amount of forward,
        // strafe right, and rotate
        double frontLeftPower = forward + right + rotate;
        double frontRightPower = forward - right - rotate;
        double backRightPower = forward + right - rotate;
        double backLeftPower = forward - right + rotate;

        maxPower = Math.max(maxPower, Math.abs(frontLeftPower));
        maxPower = Math.max(maxPower, Math.abs(frontRightPower));
        maxPower = Math.max(maxPower, Math.abs(backRightPower));
        maxPower = Math.max(maxPower, Math.abs(backLeftPower));

        frontLeftDrive.setVelocity(maxSpeed * (frontLeftPower / maxPower));
        frontRightDrive.setVelocity(maxSpeed * (frontRightPower / maxPower));
        backLeftDrive.setVelocity(maxSpeed * (backLeftPower / maxPower));
        backRightDrive.setVelocity(maxSpeed * (backRightPower / maxPower));
    }

    public void angleToHoop(double turn, double strafe) {
        // turn is the correction value from headingError * TURN_GAIN

        // Clip so it doesn't spin too fast
        turn = Range.clip(turn, -MAX_AUTO_TURN, MAX_AUTO_TURN);

        // Apply only rotation (ignore forward/strafe)
        double frontLeftPower  = -turn;
        double backLeftPower   = -turn;
        double frontRightPower =  turn;
        double backRightPower  =  turn;

        frontLeftDrive.setPower(frontLeftPower);
        backLeftDrive.setPower(backLeftPower);
        frontRightDrive.setPower(frontRightPower);
        backRightDrive.setPower(backRightPower);
    }


    private void initAprilTag() {
        // Create the AprilTag processor by using a builder.
        aprilTag = new AprilTagProcessor.Builder().build();

        // Adjust Image Decimation to trade-off detection-range for detection-rate.
        // e.g. Some typical detection data using a Logitech C920 WebCam
        // Decimation = 1 ..  Detect 2" Tag from 10 feet away at 10 Frames per second
        // Decimation = 2 ..  Detect 2" Tag from 6  feet away at 22 Frames per second
        // Decimation = 3 ..  Detect 2" Tag from 4  feet away at 30 Frames Per Second
        // Decimation = 3 ..  Detect 5" Tag from 10 feet away at 30 Frames Per Second
        // Note: Decimation can be changed on-the-fly to adapt during a match.
        aprilTag.setDecimation(5);

        // Create the vision portal by using a builder.
        if (USE_WEBCAM) {
            visionPortal = new VisionPortal.Builder()
                    .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                    .addProcessor(aprilTag)
                    .build();
        } else {
            visionPortal = new VisionPortal.Builder()
                    .setCamera(BuiltinCameraDirection.BACK)
                    .addProcessor(aprilTag)
                    .build();
        }
    }

    /*
     Manually set the camera gain and exposure.
     This can only be called AFTER calling initAprilTag(), and only works for Webcams;
    */
    private void setManualExposure(int exposureMS, int gain) {
        // Wait for the camera to be open, then use the controls

        if (visionPortal == null) {
            return;
        }

        // Make sure camera is streaming before we try to set the exposure controls
        if (visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING) {
            telemetry.addData("Camera", "Waiting");
            telemetry.update();
            telemetry.addData("Camera", "Ready");
            telemetry.update();
        }
    }
}