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

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.drivers.GoBildaPinpointDriver;

@TeleOp(name = "Blue TeleOp", group = "Robot")
public class BlueTeleOp extends OpMode {
    //drivetrain
    DcMotorEx frontLeftDrive;
    DcMotorEx frontRightDrive;
    DcMotorEx backLeftDrive;
    DcMotorEx backRightDrive;
    double maxSpeed = 4000;

    //shooter components
    DcMotorEx flyWheel;
    Servo pusher1;

    double flyWheelMaxSpeed = 2300;
    double flyWheelPower = 0.5;
    boolean wheelsOn = false;
    ElapsedTime wheelWait = new ElapsedTime(0);

    //intake
    DcMotor intake;
    double intakePower = 1.0;
    boolean intakeOn = false;
    boolean intakeReverse = false;
    ElapsedTime intakeTime = new ElapsedTime(0);

    //odometry
    GoBildaPinpointDriver pinpointDriver;
    public Pose2D positions;
    public double yOffset = 152.0; // mm
    public double xOffset = -25.0;

    public DistanceUnit distUnit = DistanceUnit.INCH;
    public AngleUnit headingUnit = AngleUnit.DEGREES;

    public ElapsedTime pinpointReset = new ElapsedTime(0);

    //imu to get robot direction and for field-relative drive if needed in the future
    IMU imu;

    //automations
    boolean autoaim = false;
    double autoaimOffset = 1.5;
    double hoopX = -65;
    double hoopY = -65;
    boolean burstActive = false;
    int shotCount = 0;
    ElapsedTime shotTimer = new ElapsedTime();

    //LEDs
    private RevBlinkinLedDriver ledDriver;
    private RevBlinkinLedDriver.BlinkinPattern curPattern;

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

        //flywheel
        flyWheel = hardwareMap.get(DcMotorEx.class, "flyWheel");
        flyWheel.setDirection(DcMotor.Direction.REVERSE);
        flyWheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        PIDFCoefficients adjustedPID = new PIDFCoefficients(500, 1.5, 5.0, 0.0);
        flyWheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, adjustedPID);

        flyWheel.setVelocity(0);

        //intake
        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setDirection(DcMotorSimple.Direction.REVERSE);

        intake.setPower(0);

        //servo
        pusher1 = hardwareMap.get(Servo.class, "pusher1");
        pusher1.setPosition(0.75);

        //pinpoint odometry
        pinpointDriver = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpointReset.reset();
        pinpointDriver.resetPosAndIMU();
        while (pinpointReset.milliseconds() <= 250) {

        }
        pinpointDriver.setOffsets(xOffset, yOffset);
        //RED start position
        Pose2D initialPos = new Pose2D(DistanceUnit.INCH, -62, -10, AngleUnit.DEGREES, 0);
        pinpointDriver.setPosition(initialPos);
        pinpointDriver.initialize();
        positions = pinpointDriver.getPosition();

        // IMU
        imu = hardwareMap.get(IMU.class, "imu");
        RevHubOrientationOnRobot orientationOnRobot = new
                RevHubOrientationOnRobot(RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD);

        imu.initialize(new IMU.Parameters(orientationOnRobot));

        //LED driver init
        ledDriver = hardwareMap.get(RevBlinkinLedDriver.class, "led");
        curPattern = RevBlinkinLedDriver.BlinkinPattern.BLUE;
        ledDriver.setPattern(curPattern);
    }

    @Override
    public void loop() {
        //update pinpoint
        pinpointDriver.update();
        positions = pinpointDriver.getPosition();

        //autocompute flywheel power using odometry
        flyWheelPower = computeShooterPowerAuto();

        //update LED pattern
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

        //DEBUG AUTOAIM OFFSET TEST
//        if (gamepad1.dpadDownWasPressed()) {
//            autoaimOffset -= 0.25;
//        }
//        if (gamepad1.dpadUpWasPressed()) {
//            autoaimOffset += 0.25;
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
            rotate = gamepad1.right_stick_x * 0.7;
        }

        drive(-gamepad1.left_stick_y, gamepad1.left_stick_x, -1 * rotate);

        //debug
        telemetry.addData("Position", Math.round(positions.getX(distUnit)) + " " + Math.round(positions.getY(distUnit)) + " " + Math.round(positions.getHeading(headingUnit)));
        telemetry.addData("Flywheel power", flyWheelPower);
        telemetry.addData("Intake power", intakePower);
        telemetry.addData("Speed", flyWheel.getVelocity());
        telemetry.addData("Autoaim Offset", autoaimOffset);
        telemetry.update();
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

        double dx = hoopX - x;
        double dy = hoopY - y;

        double distanceInches = Math.hypot(dx, dy);
        double distanceFeet = distanceInches / 12.0;

        double A = 0.1966848;
        double B = 0.0211523;

        double power = A * Math.sqrt(distanceFeet) + B;

        telemetry.addData("Shooter distance (ft)", distanceFeet);
        telemetry.addData("Shooter auto power", power);

        return Range.clip(power, 0.0, 1.0);
    }


    private double angleToHoop() {
        Pose2D pos = pinpointDriver.getPosition();
        double x = pos.getX(DistanceUnit.INCH);
        double y = pos.getY(DistanceUnit.INCH);
        double heading = pos.getHeading(headingUnit);

        double dx = hoopX - x;
        double dy = hoopY - y;

        //heading difference to hoop
        double frontAngle = Math.toDegrees(Math.atan2(dy, dx));

        //desired angle
        double desired = AngleUnit.normalizeDegrees(frontAngle - 90 - autoaimOffset);

        //current heading difference
        double error = AngleUnit.normalizeDegrees(heading - desired);

        telemetry.addData("Desired", desired);
        telemetry.addData("Error", error);

        if (Math.abs(error) < 0.25) {
            autoaim = false;
            return 0;
        }

        //interpolate speed as getting closer to desired heading
        double normalized = Range.clip(Math.abs(error) / 90.0, 0.0, 1.0);
        double gain = Math.pow(normalized, 0.3333);

        double kP = 0.04;
        double kD = 0.0038;
        double headingRate = imu.getRobotAngularVelocity(headingUnit).zRotationRate;

        double output = gain * (error * kP - headingRate * kD);

        if (Math.abs(error) < 12 && Math.abs(error) > 2.5 && Math.abs(output) < 0.30) {
            output = 0.12 * Math.signum(output);
        }

        output = Range.clip(output, -0.8, 0.8);

        telemetry.addData("output", output);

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