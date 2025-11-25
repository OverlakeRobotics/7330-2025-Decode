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
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.drivers.GoBildaPinpointDriver;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

@TeleOp(name = "Blue TeleOp", group = "Robot")

public class BlueTeleOp extends OpMode {
    // This declares the four motors needed
    DcMotorEx frontLeftDrive;
    DcMotorEx frontRightDrive;
    DcMotorEx backLeftDrive;
    DcMotorEx backRightDrive;

    DcMotorEx flyWheel;

    DcMotor intake;

    //servo declaration
    Servo pusher1;
    public double yOffset = -152.0; // mm
    public double xOffset = 25.0;

    public static int velocity;

    public Pose2D positions;

    GoBildaPinpointDriver pinpointDriver;

    public DistanceUnit distUnit = DistanceUnit.INCH;
    public AngleUnit headingUnit = AngleUnit.DEGREES;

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
    final double TURN_GAIN   =  0.006  ;   //  Turn Control "Gain".  e.g. Ramp up to 25% power at a 25 degree error. (0.25 / 25.0)

    final double MAX_AUTO_SPEED = 0.5;   //  Clip the approach speed to this max value (adjust for your robot)
    final double MAX_AUTO_STRAFE= 0.5;   //  Clip the strafing speed to this max value (adjust for your robot)
    final double MAX_AUTO_TURN  = 0.3;

    boolean wheelsOn = false;
    boolean intakeOn = false;
    boolean intakeReverse = false;

    boolean autoaim = false;

    boolean burstActive = false;
    int shotCount = 0;

    ElapsedTime wheelWait = new ElapsedTime(0);
    ElapsedTime stuckBall = new ElapsedTime(0);
    ElapsedTime intakeTime = new ElapsedTime(0);
    ElapsedTime shotTimer = new ElapsedTime();

    boolean stuck = false;

    double flyWheelMaxSpeed = 2300;
    double flyWheelPower = 0.5;
    double intakePower = 1.0;

    @Override
    public void init() {
        frontLeftDrive = hardwareMap.get(DcMotorEx.class, "frontLeft");
        frontRightDrive = hardwareMap.get(DcMotorEx.class, "frontRight");
        backLeftDrive = hardwareMap.get(DcMotorEx.class, "backLeft");
        backRightDrive = hardwareMap.get(DcMotorEx.class, "backRight");

        pinpointDriver = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpointDriver.setOffsets(xOffset, yOffset);
        Pose2D initialPos = new Pose2D(DistanceUnit.INCH, -64, -64, AngleUnit.DEGREES, 0);

        pinpointDriver.setPosition(initialPos);
        pinpointDriver.initialize();
        positions = pinpointDriver.getPosition();
        flyWheel = hardwareMap.get(DcMotorEx.class, "flyWheel");

        intake = hardwareMap.get(DcMotor.class, "intake");

        // We set the left motors in reverse which is needed for drive trains where the left
        // motors are opposite to the right ones.
        frontRightDrive.setDirection(DcMotor.Direction.REVERSE);
        backRightDrive.setDirection(DcMotor.Direction.REVERSE);

        flyWheel.setDirection(DcMotor.Direction.REVERSE);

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

        flyWheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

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

        // Start positions
        pusher1.setPosition(0.75);

        flyWheel.setVelocity(0.0);

        intake.setPower(0.0);

        //adjust PID coefficients for flywheel motors to make it spin up faster
        PIDFCoefficients adjustedPID = new PIDFCoefficients(500, 1.5, 5.0, 0.0);
        flyWheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, adjustedPID);

    }

    @Override
    public void loop() {

        pinpointDriver.update();
        positions = pinpointDriver.getPosition();

        //intake code
        if (!burstActive) {
            if (gamepad1.bWasPressed()) {
                intakeOn = !intakeOn;
                intakeReverse = false;
            }

            if (gamepad1.y) {
                intakeOn = false;
                intakeReverse = true;
            } else {
                intakeReverse = false;
            }
        }


        if (intakeReverse) {
            intake.setPower(-intakePower);
        } else if (intakeOn) {
            intake.setPower(intakePower);
        } else {
            intake.setPower(0.0);
        }


        //3 cycle balls
        double targetVelocity = flyWheelPower * flyWheelMaxSpeed;
        double velocity = flyWheel.getVelocity();
        boolean flywheelReady = velocity >= targetVelocity && velocity <= targetVelocity * 1.02;

        if (flywheelReady && burstActive) {
            runBurstCycle();
        }

        if (gamepad1.xWasPressed()) {
            telemetry.addData("pressed", "starting cycle");
            if (!burstActive) {
                burstActive = true;
                wheelsOn = true;
                shotCount = 0;
                shotTimer.reset();
                flyWheel.setVelocity(flyWheelMaxSpeed * flyWheelPower);
            } else {
                burstActive = false;
                shotCount = 0;
                intakeOn = false;
                intakeReverse = false;
                pusher1.setPosition(0.75);
            }
        }


        //flywheel on/off
        if (!burstActive) {
            if (gamepad1.aWasPressed()) {
                wheelsOn = !wheelsOn;
            }
            if (wheelsOn) {
                flyWheel.setVelocity(flyWheelMaxSpeed * flyWheelPower);
            } else {
                flyWheel.setVelocity(0.0);
            }
        }

        //manual shooting code
        if (!burstActive) {
            if (gamepad1.rightBumperWasPressed()
                    && flyWheel.getVelocity() >= flyWheelPower * flyWheelMaxSpeed
                    && flyWheel.getVelocity() <= flyWheelPower * flyWheelMaxSpeed * 1.05
            ) {
                wheelWait.reset();
            }

            if (wheelWait.milliseconds() >= 0 && wheelWait.milliseconds() < 500) {
                pusher1.setPosition(0.35);
            } else {
                pusher1.setPosition(0.75);
            }
        }

        if (gamepad1.right_trigger > 0.1 && flyWheel.getVelocity() <= 100) {
            flyWheel.setVelocity(-0.2 * flyWheelMaxSpeed);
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

        //AUTOAIM CODE
        //start angling to found tag
        if (gamepad1.leftBumperWasPressed()) {
            autoaim = true;
        }

        double rotate;
        if (autoaim) {
            rotate = angleToHoop();
        } else {
            rotate = gamepad1.right_stick_x;
        }

        drive(-gamepad1.left_stick_y, gamepad1.left_stick_x, -1 * rotate);

        //debug
        telemetry.addData("Flywheel power", Math.round(flyWheelPower * 100) + "%");
        telemetry.addData("Intake power", Math.round(intakePower * 100) + "%");
        telemetry.addData("Flywheel speed", " " + Math.round(flyWheel.getVelocity()));
        telemetry.addData("Required launch speed" , flyWheelPower*flyWheelMaxSpeed);
        telemetry.addData("Position", Math.round(positions.getX(distUnit)) + " " + Math.round(positions.getY(distUnit)) + " " + Math.round(positions.getHeading(headingUnit)));
        telemetry.addData("Cycling", burstActive);
        telemetry.addData("Shots taken in cycle", shotCount);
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

        maxPower = 1.0;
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

    private double angleToHoop() {
        Pose2D position = pinpointDriver.getPosition();

        double robotX = position.getX(DistanceUnit.INCH);
        double robotY = position.getY(DistanceUnit.INCH);
        double curAngle = position.getHeading(AngleUnit.DEGREES);

        double dx = 72 - robotX;
        double dy = 72 - robotY;

        double desiredAngle = Math.toDegrees(Math.atan2(dy, dx)) - 90;
        double headingError = AngleUnit.normalizeDegrees(desiredAngle - curAngle);

        double turnCmd = headingError * TURN_GAIN;
        turnCmd = Range.clip(turnCmd, -MAX_AUTO_TURN, MAX_AUTO_TURN);

        if (Math.abs(headingError) < 1.5) {
            turnCmd = 0.0;
            autoaim = false;
        }

        telemetry.addData("AngleToHoop", String.format("%.1f°", desiredAngle));
        telemetry.addData("HeadingError", String.format("%.1f°", headingError));
        telemetry.addData("TurnCmd", String.format("%.2f", turnCmd));

        return turnCmd;
    }

    private double calculatePower() {
        Pose2D position = pinpointDriver.getPosition();

        double robotX = position.getX(DistanceUnit.INCH);
        double robotY = position.getY(DistanceUnit.INCH);

        double dx = 72 - robotX;
        double dy = 72 - robotY;

        double distance = Math.sqrt(dx*dx + dy*dy);

        telemetry.addData("Distance", Math.round(distance));

        double powerNeeded = -0.001074*distance*distance + 0.7438*distance - 21.5;
        return powerNeeded;
    }

    private void runBurstCycle() {
        double t = shotTimer.milliseconds();

        if (shotCount == 0) {
            if (t <= 500) {
                intakeOn = false;
                intakeReverse = false;
                pusher1.setPosition(0.30);
            } else if (t > 500 && t <= 1000) {
                pusher1.setPosition(0.75);
            } else if (t > 1000 && t <= 1500) {
                pusher1.setPosition(0.75);
                intakeOn = true;
                intakeReverse = false;
            } else {
                shotCount++;
                intakeOn = false;
                intakeReverse = false;
                shotTimer.reset();
                return;
            }
        } else if (shotCount == 1) {
            if (t <= 500) {
                pusher1.setPosition(0.30);
                if (t > 350) {
                    intakeReverse = true;
                    intakeOn = false;
                }
            } else if (t > 500 && t <= 1000) {
                intakeReverse = false;
                pusher1.setPosition(0.75);
            } else {
                shotCount++;
                intakeOn = false;
                intakeReverse = false;
                shotTimer.reset();
                return;
            }
        } else if (shotCount == 2) {
            if (t <= 800) {
                intakeOn = true;
                intakeReverse = false;
            } else if (t > 800 && t <= 1300) {
                intakeOn = false;
                pusher1.setPosition(0.30);
            } else if (t > 1300 && t <= 1800) {
                pusher1.setPosition(0.75);
            } else {
                shotCount++;
                intakeOn = false;
                intakeReverse = false;
                shotTimer.reset();
                return;
            }
        }

        if (shotCount >= 3) {
            burstActive = false;
            intakeOn = false;
            intakeReverse = false;
            pusher1.setPosition(0.75);
        }
    }
}