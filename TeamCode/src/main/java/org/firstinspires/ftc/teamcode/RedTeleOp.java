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
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;


@TeleOp(name = "Red TeleOp", group = "Robot")
public class RedTeleOp extends OpMode {

    DcMotorEx frontLeftDrive, frontRightDrive, backLeftDrive, backRightDrive;
    DcMotorEx flyWheel;
    DcMotor intake;
    Servo pusher1;

    GoBildaPinpointDriver pinpointDriver;
    public DistanceUnit distUnit = DistanceUnit.INCH;
    public AngleUnit headingUnit = AngleUnit.DEGREES;
    IMU imu;

    VisionPortal visionPortal;
    WebcamName webcam;

    public Pose2D positions;

    public double yOffset = 152.0;
    public double xOffset = -25.0;

    double maxSpeed = 4000;
    double flyWheelMaxSpeed = 2300;
    double flyWheelPower = 0.5;
    double intakePower = 1.0;

    boolean wheelsOn = false;
    boolean intakeOn = false;
    boolean intakeReverse = false;

    boolean autoaim = false;

    boolean burstActive = false;
    int shotCount = 0;

    ElapsedTime wheelWait = new ElapsedTime();
    ElapsedTime intakeTime = new ElapsedTime(0);
    ElapsedTime shotTimer = new ElapsedTime();

    @Override
    public void init() {

        // drivetrain
        frontLeftDrive = hardwareMap.get(DcMotorEx.class, "frontLeft");
        frontRightDrive = hardwareMap.get(DcMotorEx.class, "frontRight");
        backLeftDrive = hardwareMap.get(DcMotorEx.class, "backLeft");
        backRightDrive = hardwareMap.get(DcMotorEx.class, "backRight");

        frontRightDrive.setDirection(DcMotor.Direction.REVERSE);
        backRightDrive.setDirection(DcMotor.Direction.REVERSE);

        frontLeftDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        frontRightDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backLeftDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backRightDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        frontLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // intake & flywheel
        flyWheel = hardwareMap.get(DcMotorEx.class, "flyWheel");
        intake = hardwareMap.get(DcMotor.class, "intake");

        flyWheel.setDirection(DcMotor.Direction.REVERSE);
        intake.setDirection(DcMotorSimple.Direction.REVERSE);

        flyWheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        PIDFCoefficients adjustedPID = new PIDFCoefficients(500, 1.5, 5.0, 0.0);
        flyWheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, adjustedPID);

        // pinpoint
        pinpointDriver = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpointDriver.setOffsets(xOffset, yOffset);

        // RED start position
        Pose2D initialPos = new Pose2D(DistanceUnit.INCH, 64, -64, AngleUnit.DEGREES, 0);
        pinpointDriver.setPosition(initialPos);
        pinpointDriver.initialize();
        positions = pinpointDriver.getPosition();

        // IMU
        imu = hardwareMap.get(IMU.class, "imu");
        RevHubOrientationOnRobot orientationOnRobot = new
                RevHubOrientationOnRobot(RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD);

        imu.initialize(new IMU.Parameters(orientationOnRobot));

        webcam = hardwareMap.get(WebcamName.class, "webcam");
        visionPortal = new VisionPortal.Builder()
                .setCamera(webcam)
                .build();

        // servo
        pusher1 = hardwareMap.get(Servo.class, "pusher1");
        pusher1.setPosition(0.75);

        flyWheel.setVelocity(0);
        intake.setPower(0);
    }

    @Override
    public void loop() {

        pinpointDriver.update();
        positions = pinpointDriver.getPosition();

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

        if (intakeReverse) intake.setPower(-intakePower);
        else if (intakeOn) intake.setPower(intakePower);
        else intake.setPower(0.0);


        if (gamepad1.xWasPressed()) {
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

        if (burstActive) runBurstCycle();


        if (!burstActive && gamepad1.aWasPressed()) {
            wheelsOn = !wheelsOn;
            if (wheelsOn) {
                intakeOn = false;
            }
        }

        if (wheelsOn) flyWheel.setVelocity(flyWheelMaxSpeed * flyWheelPower);
        else flyWheel.setVelocity(0);


        if (!burstActive) {
            if (gamepad1.rightBumperWasPressed()
                    && flyWheel.getVelocity() >= flyWheelPower * flyWheelMaxSpeed
                    && flyWheel.getVelocity() <= flyWheelPower * flyWheelMaxSpeed * 1.05) {
                wheelWait.reset();
            }

            if (wheelWait.milliseconds() < 500) {
                pusher1.setPosition(0.35);
            } else {
                pusher1.setPosition(0.75);
            }
        }

        if (gamepad1.right_trigger > 0.1 && flyWheel.getVelocity() <= 100) {
            flyWheel.setVelocity(-0.2 * flyWheelMaxSpeed);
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
        if (gamepad1.leftBumperWasPressed()) {
            autoaim = true;
        }

        double rotate;
        if (autoaim) {
            rotate = angleToHoop();
        } else {
            rotate = gamepad1.right_stick_x;
        }

        drive(-gamepad1.left_stick_y, gamepad1.left_stick_x, -rotate);

        //debug
        telemetry.addData("Position", Math.round(positions.getX(distUnit)) + " " + Math.round(positions.getY(distUnit)) + " " + Math.round(positions.getHeading(headingUnit)));
        telemetry.addData("Flywheel power", flyWheelPower);
        telemetry.addData("Intake power", intakePower);
        telemetry.addData("Speed", flyWheel.getVelocity());
        telemetry.addData("Shots", shotCount);
        telemetry.update();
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

    public void drive(double forward, double right, double rotate) {
        double fl = forward + right + rotate;
        double fr = forward - right - rotate;
        double br = forward + right - rotate;
        double bl = forward - right + rotate;

        double max = Math.max(Math.max(Math.abs(fl), Math.abs(fr)), Math.max(Math.abs(br), Math.abs(bl)));
        if (max < 1) max = 1;

        frontLeftDrive.setVelocity(maxSpeed * (fl / max));
        frontRightDrive.setVelocity(maxSpeed * (fr / max));
        backRightDrive.setVelocity(maxSpeed * (br / max));
        backLeftDrive.setVelocity(maxSpeed * (bl / max));
    }

    private double angleToHoop() {

        Pose2D pos = pinpointDriver.getPosition();

        double x = pos.getX(DistanceUnit.INCH);
        double y = pos.getY(DistanceUnit.INCH);
        double heading = pos.getHeading(AngleUnit.DEGREES);

        double hoopX = -65.6;
        double hoopY = 65.6;

        double dx = hoopX - x;
        double dy = hoopY - y;

        double frontAngle = Math.toDegrees(Math.atan2(dy, dx));

        double desired = AngleUnit.normalizeDegrees(frontAngle + 90);

        double error = (AngleUnit.normalizeDegrees(desired - heading));

        telemetry.addData("Desired Angle and Error", desired + " " + error);

        if (Math.abs(error) - 180 < 1) {
            autoaim = false;
            return 0;
        }

        double normalized = Range.clip((Math.abs(error)-180)/ 90.0, 0.0, 1.0);
        double gain = normalized * normalized * normalized;

        double kP = 0.02;
        double kD = 0.0025;

        double headingRate = imu.getRobotAngularVelocity(AngleUnit.DEGREES).zRotationRate;

        double output = gain * (error * kP - headingRate * kD);

        output = Range.clip(output, -0.75, 0.75);

        return output;
    }
}
