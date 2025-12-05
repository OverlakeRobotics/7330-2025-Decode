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
import com.qualcomm.hardware.rev.RevBlinkinLedDriver;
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
    public double yOffset = 152.0; // mm
    public double xOffset = -25.0;

    public static int velocity;

    public Pose2D positions;

    GoBildaPinpointDriver pinpointDriver;

    public DistanceUnit distUnit = DistanceUnit.INCH;
    public AngleUnit headingUnit = AngleUnit.DEGREES;

    // This declares the IMU needed to get the current direction the robot is facing
    IMU imu;

    VisionPortal visionPortal;
    WebcamName webcam;

    double maxPower = 1.0;
    double maxSpeed = 4000;  // make this slower for outreaches

    // Adjust these numbers to suit your robot.
    final double DESIRED_DISTANCE = 12.0; //  this is how close the camera should get to the target (inches)

    //  Set the GAIN constants to control the relationship between the measured position error, and how much power is
    //  applied to the drive motors to correct the error.
    //  Drive = Error * Gain    Make these values smaller for smoother control, or larger for a more aggressive response.
    final double SPEED_GAIN = 0.02;   //  Forward Speed Control "Gain". e.g. Ramp up to 50% power at a 25 inch error.   (0.50 / 25.0)
    final double STRAFE_GAIN = 0.015;   //  Strafe Speed Control "Gain".  e.g. Ramp up to 37% power at a 25 degree Yaw error.   (0.375 / 25.0)
    final double TURN_GAIN = 0.006;   //  Turn Control "Gain".  e.g. Ramp up to 25% power at a 25 degree error. (0.25 / 25.0)

    final double MAX_AUTO_SPEED = 0.5;   //  Clip the approach speed to this max value (adjust for your robot)
    final double MAX_AUTO_STRAFE = 0.5;   //  Clip the strafing speed to this max value (adjust for your robot)
    final double MAX_AUTO_TURN = 0.3;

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

    private RevBlinkinLedDriver ledDriver;
    private RevBlinkinLedDriver.BlinkinPattern curPattern;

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
        Pose2D initialPos = new Pose2D(DistanceUnit.INCH, 64, 64, AngleUnit.DEGREES, 0);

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

        webcam = hardwareMap.get(WebcamName.class, "webcam");
        visionPortal = new VisionPortal.Builder()
                .setCamera(webcam)
                .build();

        // Servos
        pusher1 = hardwareMap.get(Servo.class, "pusher1");

        // Start positions
        pusher1.setPosition(0.75);

        flyWheel.setVelocity(0.0);

        intake.setPower(0.0);

        //adjust PID coefficients for flywheel motors to make it spin up faster
        PIDFCoefficients adjustedPID = new PIDFCoefficients(500, 1.5, 5.0, 0.0);
        flyWheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, adjustedPID);

        //LED driver init
        ledDriver = hardwareMap.get(RevBlinkinLedDriver.class, "led");
        curPattern = RevBlinkinLedDriver.BlinkinPattern.BLUE;
        ledDriver.setPattern(curPattern);
    }

    @Override
    public void loop() {

        pinpointDriver.update();
        positions = pinpointDriver.getPosition();

        flyWheelPower = computeShooterPowerAuto();

        curPattern = interpolateLED();
        ledDriver.setPattern(curPattern);


        //intake code
        if (!burstActive) {
            if (gamepad1.bWasPressed()) {
                intakeOn = !intakeOn;
                intakeReverse = false;
                if (intakeOn) {
                    intakeTime.reset();
                }
            }

            if (gamepad1.y) {
                intakeOn = false;
                intakeReverse = true;
            } else {
                intakeReverse = false;
            }
        }

        if (wheelsOn) {
            if (intakeTime.milliseconds() >= 1500) {
                intakeOn = false;
                intakeTime.reset();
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
                if (wheelsOn) {
                    intakeOn = false;
                }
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
//        if (gamepad1.dpadDownWasPressed()) {
//            if (flyWheelPower <= 0.05) {
//                flyWheelPower = 0.0;
//            } else {
//                flyWheelPower -= 0.1;
//            }
//        }
//        if (gamepad1.dpadUpWasPressed()) {
//            if (flyWheelPower >= 0.95) {
//                flyWheelPower = 1.0;
//            } else {
//                flyWheelPower += 0.1;
//            }
//        }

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
        telemetry.addData("Position", Math.round(positions.getX(distUnit)) + " " + Math.round(positions.getY(distUnit)) + " " + Math.round(positions.getHeading(headingUnit)));
        telemetry.addData("Flywheel power", flyWheelPower);
        telemetry.addData("Intake power", intakePower);
        telemetry.addData("Speed", flyWheel.getVelocity());
        telemetry.addData("Shots", shotCount);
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

    private void runBurstCycle() {
        double t = shotTimer.milliseconds();

        if (shotCount >= 3) {
            burstActive = false;
            pusher1.setPosition(0.75);
            intakeOn = false;
            intakeReverse = false;
        } else {
            if (t <= 500) {
                pusher1.setPosition(0.30);
            } else if (t <= 1000) {
                pusher1.setPosition(0.75);
            } else if (t <= 1500) {
                intakeOn = true;
                pusher1.setPosition(0.75);
            } else {
                shotCount++;
                intakeOn = false;
                intakeReverse = false;
                shotTimer.reset();
                return;
            }
        }
    }

    private double computeShooterPowerAuto() {
        Pose2D pos = pinpointDriver.getPosition();

        double x = pos.getX(DistanceUnit.INCH);
        double y = pos.getY(DistanceUnit.INCH);

        // RED hoop location – adjust if this is wrong
        double hoopX = -64;
        double hoopY = -64;

        double dx = hoopX - x;
        double dy = hoopY - y;

        double distanceInches = Math.hypot(dx, dy);
        double distanceFeet = distanceInches / 12.0;

        double a = -0.0019047619;
        double b = 0.0676190476;
        double c = 0.1628571429;

        double power = a * distanceFeet * distanceFeet + b * distanceFeet + c;

        telemetry.addData("Shooter distance (ft)", distanceFeet);
        telemetry.addData("Shooter auto power", power);

        return Range.clip(power, 0.0, 1.0);
    }


    private double angleToHoop() {

        Pose2D pos = pinpointDriver.getPosition();

        double x = pos.getX(DistanceUnit.INCH);
        double y = pos.getY(DistanceUnit.INCH);
        double heading = pos.getHeading(AngleUnit.DEGREES);

        double hoopX = -63;
        double hoopY = -63;

        double dx = hoopX - x;
        double dy = hoopY - y;

        double frontAngle = Math.toDegrees(Math.atan2(dy, dx));

        double desired = AngleUnit.normalizeDegrees(frontAngle - 90);

        // raw error
        double error = AngleUnit.normalizeDegrees(heading - desired);

        // SHIFT error so aligned = 180° → controller sees aligned = 0°
        telemetry.addData("Desired", desired);
        telemetry.addData("Error", error);

        // stop if aligned
        if (Math.abs(error) < 1.0) {
            autoaim = false;
            return 0;
        }

        //normal
        double normalized = Range.clip(Math.abs(error) / 90.0, 0.0, 1.0);
        double gain = Math.pow(normalized, 1.2);

        double kP = 0.04;
        double kD = 0.0018;
        double headingRate = imu.getRobotAngularVelocity(AngleUnit.DEGREES).zRotationRate;

        double output = gain * (error * kP - headingRate * kD);

        if (Math.abs(error) < 12 && Math.abs(output) < 0.18) {
            output = 0.18 * Math.signum(output);
        }

        output = Range.clip(output, -0.75, 0.75);

        return output;
    }

    public RevBlinkinLedDriver.BlinkinPattern interpolateLED() {
        if (flyWheel.getVelocity() == 0) {
            return RevBlinkinLedDriver.BlinkinPattern.BLUE;
        } else if (flyWheel.getVelocity() <= flyWheelPower * flyWheelMaxSpeed * 0.15) {
            return RevBlinkinLedDriver.BlinkinPattern.RED;
        } else if (flyWheel.getVelocity() <= flyWheelPower * flyWheelMaxSpeed * 0.35) {
            return RevBlinkinLedDriver.BlinkinPattern.RED_ORANGE;
        } else if (flyWheel.getVelocity() <= flyWheelPower * flyWheelMaxSpeed * 0.5) {
            return RevBlinkinLedDriver.BlinkinPattern.ORANGE;
        } else if (flyWheel.getVelocity() <= flyWheelPower * flyWheelMaxSpeed * 0.75) {
            return RevBlinkinLedDriver.BlinkinPattern.YELLOW;
        } else if (flyWheel.getVelocity() <= flyWheelPower * flyWheelMaxSpeed * 0.95) {
            return RevBlinkinLedDriver.BlinkinPattern.LAWN_GREEN;
        } else if (flyWheel.getVelocity() >= flyWheelPower * flyWheelMaxSpeed) {
            return RevBlinkinLedDriver.BlinkinPattern.GREEN;
        } else {
            return RevBlinkinLedDriver.BlinkinPattern.GREEN;
        }
    }

}