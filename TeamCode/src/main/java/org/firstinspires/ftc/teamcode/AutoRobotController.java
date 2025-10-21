package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

public class AutoRobotController {
    // Drive Motors
    private DcMotor frontLeftDrive;
    private DcMotor frontRightDrive;
    private DcMotor backLeftDrive;
    private DcMotor backRightDrive;

    // Other Motors
    private DcMotor flyWheel1;
    private DcMotor flyWheel2;
    private DcMotor intake;

    // Servos
    private Servo pusher1;
    private Servo angler1;
    private Servo angler2;

    // IMU for heading control
    private IMU imu;

    // Drive parameters
    private double maxSpeed = 1.0;
    private double targetHeading = 0.0;

    // Constants for autonomous turning
    private static final double TURN_SPEED = 0.3;
    private static final double HEADING_THRESHOLD = 2.0; // degrees
    private final double MAX_AUTO_TURN  = 0.3;

    public void init(HardwareMap hardwareMap) {
        // Initialize drive motors
        frontLeftDrive = hardwareMap.get(DcMotor.class, "frontLeft");
        frontRightDrive = hardwareMap.get(DcMotor.class, "frontRight");
        backLeftDrive = hardwareMap.get(DcMotor.class, "backLeft");
        backRightDrive = hardwareMap.get(DcMotor.class, "backRight");

        // Initialize other motors
        flyWheel1 = hardwareMap.get(DcMotor.class, "flywheel1");
        flyWheel2 = hardwareMap.get(DcMotor.class, "flywheel2");
        intake = hardwareMap.get(DcMotor.class, "intake");

        // Initialize servos
        pusher1 = hardwareMap.get(Servo.class, "pusher1");
        angler1 = hardwareMap.get(Servo.class, "angler1");
        angler2 = hardwareMap.get(Servo.class, "angler2");

        // Set motor directions (left motors reversed for mecanum drive)
        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotor.Direction.FORWARD);
        backRightDrive.setDirection(DcMotor.Direction.FORWARD);

        flyWheel1.setDirection(DcMotor.Direction.FORWARD);
        flyWheel2.setDirection(DcMotor.Direction.REVERSE);
        intake.setDirection(DcMotorSimple.Direction.REVERSE);

        // Set zero power behavior to brake
        frontLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // After you've set directions / zero power behaviors
        frontLeftDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        frontRightDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        backLeftDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        backRightDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        // Set motor modes
        frontLeftDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        frontRightDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backLeftDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backRightDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

//        flyWheel1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
//        flyWheel2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Initialize IMU
        imu = hardwareMap.get(IMU.class, "imu");
        RevHubOrientationOnRobot.LogoFacingDirection logoDirection =
                RevHubOrientationOnRobot.LogoFacingDirection.UP;
        RevHubOrientationOnRobot.UsbFacingDirection usbDirection =
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;

        RevHubOrientationOnRobot orientationOnRobot = new
                RevHubOrientationOnRobot(logoDirection, usbDirection);
        imu.initialize(new IMU.Parameters(orientationOnRobot));

        // Reset IMU heading
        imu.resetYaw();

        // Stop all motors initially
        stopAllMotors();
    }

    public void drive(double forward, double strafe, double rotate, double power) {
        // This calculates the power needed for each wheel based on the amount of forward,
        // strafe right, and rotate
        double frontLeftPower = forward + strafe + rotate;
        double frontRightPower = forward - strafe - rotate;
        double backLeftPower = forward - strafe + rotate;
        double backRightPower = forward + strafe - rotate;

        double maxPower = 1;
        maxPower = Math.max(maxPower, Math.abs(frontLeftPower));
        maxPower = Math.max(maxPower, Math.abs(frontRightPower));
        maxPower = Math.max(maxPower, Math.abs(backRightPower));
        maxPower = Math.max(maxPower, Math.abs(backLeftPower));

        frontLeftDrive.setPower(power * (frontLeftPower / maxPower));
        frontRightDrive.setPower(power * (frontRightPower / maxPower));
        backLeftDrive.setPower(power * (backLeftPower / maxPower));
        backRightDrive.setPower(power * (backRightPower / maxPower));
    }

    public void driveFieldRelative(double forward, double strafe, double rotate, double power) {
        // First, convert direction being asked to drive to polar coordinates
        double theta = Math.atan2(forward, strafe);
        double r = Math.hypot(strafe, forward);

        // Second, rotate angle by the angle the robot is pointing
        theta = AngleUnit.normalizeRadians(theta -
                imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS));

        // Third, convert back to cartesian
        double newForward = r * Math.sin(theta);
        double newStrafe = r * Math.cos(theta);

        // Finally, call the drive method with robot relative forward and right amounts
        drive(newForward, newStrafe, rotate, power);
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

    // Helper to set all motor powers the same
    private void setAllMotorPowers(double p) {
        backLeftDrive.setPower(p);
        backRightDrive.setPower(p);
        frontLeftDrive.setPower(p);
        frontRightDrive.setPower(p);
    }

    public boolean turnToHeading(double targetDegrees, double power, Telemetry telemetry) {
        YawPitchRollAngles orientation = imu.getRobotYawPitchRollAngles();
        double currentHeading = orientation.getYaw(AngleUnit.DEGREES);

        // Calculate the error
        double headingError = targetDegrees - currentHeading;

        // Normalize the error to be between -180 and 180 degrees
        while (headingError > 180) headingError -= 360;
        while (headingError < -180) headingError += 360;

        // Check if we're close enough to the target
        if (Math.abs(headingError) < HEADING_THRESHOLD) {
            stopDriveMotors();
            return true;
        }

        // Calculate turn power (proportional control)
        double turnPower = Range.clip(headingError * 0.02, -TURN_SPEED, TURN_SPEED);

        // Apply turn power to motors
        drive(0, 0, turnPower, power);

        // Update telemetry
        if (telemetry != null) {
            telemetry.addData("Current Heading", "%.1f°", currentHeading);
            telemetry.addData("Target Heading", "%.1f°", targetDegrees);
            telemetry.addData("Heading Error", "%.1f°", headingError);
            telemetry.addData("Turn Power", "%.2f", turnPower);
        }

        return false;
    }

    public void resetTargetHeading() {
        targetHeading = 0.0;
    }

    public void stopDriveMotors() {
        frontLeftDrive.setPower(0);
        frontRightDrive.setPower(0);
        backLeftDrive.setPower(0);
        backRightDrive.setPower(0);
    }

    public void stopAllMotors() {
        stopDriveMotors();
        flyWheel1.setPower(0);
        flyWheel2.setPower(0);
        intake.setPower(0);
    }


    public double getCurrentHeading() {
        YawPitchRollAngles orientation = imu.getRobotYawPitchRollAngles();
        return orientation.getYaw(AngleUnit.DEGREES);
    }

    public void resetHeading() {
        imu.resetYaw();
        targetHeading = 0.0;
    }

    public void setMaxSpeed(double speed) {
        maxSpeed = Range.clip(speed, 0.0, 1.0);
    }

    public double getMaxSpeed() {
        return maxSpeed;
    }

    public void setIntakePower(double power) {
        intake.setPower(power);
    }

    public void setFlywheelPower(double power) {
        flyWheel1.setPower(power);
        flyWheel2.setPower(power);
    }

    public void setPusherPosition(double position) {
        pusher1.setPosition(position);
    }

    public void setAnglerPositions(double position1, double position2) {
        angler1.setPosition(position1);
        angler2.setPosition(position2);
    }
}
