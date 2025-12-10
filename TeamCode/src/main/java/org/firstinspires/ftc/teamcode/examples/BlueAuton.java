package org.firstinspires.ftc.teamcode.examples;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.components.GoBildaPinpointOdometry;
import org.firstinspires.ftc.teamcode.drivers.GoBildaPinpointDriver;
import org.firstinspires.ftc.teamcode.system.BasicHolonomicDrivetrain;
import org.firstinspires.ftc.teamcode.system.OdometryHolonomicDrivetrain;

import java.util.Arrays;

@Config
@Autonomous(name = "BlueAuton", group = "Autonomous")
public class BlueAuton extends OpMode {
    public double yOffset = 152.0; // mm
    public double xOffset = -25.0;

    public static int velocity;
    public static double tolerance;

    private OdometryHolonomicDrivetrain driveTrain;
    public Pose2D[] positions;
    public PathServer.Tag[] tags;
    private int lastTagIndex = 0;
    private final ElapsedTime runtime = new ElapsedTime();
    private double lastTime = 0;
    private double pauseTimeLeft = 0;
    private int pausedIndex = -1;

    boolean shooting = false;
    boolean intakeOn = false;

    boolean intakeReverse = false;

    boolean shuffle = false;

    DcMotorEx flywheel;

    double flyWheelMaxSpeed = 2300;
    double flyWheelPower = 0.50;

    DcMotor intake;
    double intakePower = 1.0;

    Servo pusher1;

    int shotCount = 0;
    boolean burstActive = false;
    ElapsedTime shotTimer = new ElapsedTime();
    ElapsedTime shuffleTimer = new ElapsedTime();

    GoBildaPinpointDriver pinpointDriver;

    double hoopX = 65;
    double hoopY = 65;

    @Override
    public void init() {
        pinpointDriver = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpointDriver.setOffsets(xOffset, yOffset);
        driveTrain = new OdometryHolonomicDrivetrain(
                hardwareMap.get(DcMotorEx.class, "backLeft"),
                hardwareMap.get(DcMotorEx.class, "backRight"),
                hardwareMap.get(DcMotorEx.class, "frontLeft"),
                hardwareMap.get(DcMotorEx.class, "frontRight"),
                new GoBildaPinpointOdometry(pinpointDriver)
        );

        flywheel = hardwareMap.get(DcMotorEx.class, "flyWheel");

        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        flywheel.setDirection(DcMotor.Direction.REVERSE);

        PIDFCoefficients adjustedPID = new PIDFCoefficients(500, 1.5, 5.0, 0.0);
        flywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, adjustedPID);

        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        intake.setPower(0.0);

        pusher1 = hardwareMap.get(Servo.class, "pusher1");
        pusher1.setPosition(0.75);

        PathServer.startServer();
    }

    @Override
    public void init_loop() {
        driveTrain.updatePosition();
        PathServer.setRobotPose(driveTrain.getPosition());
    }

    @Override
    public void start() {
        velocity = (int) (PathServer.getVelocity() * BasicHolonomicDrivetrain.FORWARD_COUNTS_PER_INCH);
        tolerance = PathServer.getTolerance();
        driveTrain.setTolerance(tolerance);
        positions = PathServer.getPath();
        driveTrain.setPosition(PathServer.getStartPose());
        tags = PathServer.getTags();
        Arrays.sort(tags);
        driveTrain.setPositionDrive(positions, velocity);
        flywheel.setVelocity(flyWheelMaxSpeed * flyWheelPower);
    }


    @Override
    public void loop() {
        driveTrain.updatePosition();
        PathServer.setRobotPose(driveTrain.getPosition());
        if (intakeOn) {
            intake.setPower(1.0);
        } else {
            if (intakeReverse) {
                intake.setPower(-1.0);
            } else {
                intake.setPower(0.0);
            }
        }
        flyWheelPower = computeShooterPowerAuto();

        driveTrain.setVelocity((int) (80 * BasicHolonomicDrivetrain.FORWARD_COUNTS_PER_INCH));
        if (pauseTimeLeft <= 0) {
            driveTrain.drive();
            int nextPointIndex = driveTrain.getNextPointIndex();
            pusher1.setPosition(0.75);
            while (lastTagIndex < tags.length && tags[lastTagIndex].index <= nextPointIndex) {
                PathServer.Tag currTag = tags[lastTagIndex];
                switch (currTag.name) {
                    case "velocity":
                        driveTrain.setVelocity((int) (currTag.value * BasicHolonomicDrivetrain.FORWARD_COUNTS_PER_INCH));
                        break;
                    case "pause":
                        pauseTimeLeft += currTag.value;
                        pausedIndex = nextPointIndex;
                        driveTrain.setPositionDrive(positions[nextPointIndex - 1], velocity);
                        break;
                    case "shooterVelocity":
                        shooting = true;
                        flyWheelPower = computeShooterPowerAuto();
                        flywheel.setVelocity(flyWheelMaxSpeed * flyWheelPower);
                        break;
                    case "intake":
                        intakeOn = !intakeOn;
                        break;
                    case "shuffle":
                        shuffle = true;
                        break;

                }
                lastTagIndex++;
            }
        } else {

            double targetVelocity = flyWheelPower * flyWheelMaxSpeed;
            double velocity = flywheel.getVelocity();
            boolean flywheelReady = velocity >= targetVelocity && velocity <= targetVelocity * 1.02;

            if (shooting && flywheelReady && !burstActive) {
                burstActive = true;
                shotCount = 0;
                shotTimer.reset();
            }

            if (burstActive && flywheelReady) {
                runBurstCycle();
            }

            if (pauseTimeLeft <= 0.1) {
                intakeOn = false;
            }

            telemetry.addData("Shots taken", shotCount);
            telemetry.addData("distance + power", flyWheelPower);
            telemetry.addData("curSpeed + required", Math.round(velocity) + " " + targetVelocity);
            telemetry.addData("Shooter Ready", flywheelReady);
            telemetry.update();

            if (!burstActive && !shooting) {
                pusher1.setPosition(0.75);
            }

            driveTrain.setPositionDrive(positions[pausedIndex - 1], velocity);

            pauseTimeLeft -= runtime.seconds() - lastTime;
            if (pauseTimeLeft <= 0) {
                pauseTimeLeft = 0;
                driveTrain.setPositionDrive(positions, velocity, pausedIndex);
            }
        }
        lastTime = runtime.seconds();
    }

    @Override
    public void stop() {
        PathServer.stopServer();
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
        double B = 0.0311523;

        double power = A * Math.sqrt(distanceFeet) + B;

        telemetry.addData("position", Math.round(x) + ", " + Math.round(y));
        telemetry.addData("Shooter distance (ft)", distanceFeet);
        telemetry.addData("Shooter auto power", power);

        return Range.clip(power, 0.0, 1.0);
    }

    private void runBurstCycle() {
        double t = shotTimer.milliseconds();

        if (shotCount >= 3) {
            burstActive = false;
            pusher1.setPosition(0.75);
            intakeOn = false;
            intakeReverse = false;
        } else {
            int finalTime = 1500;
            if (shotCount == 2) finalTime = 1700;
            if (t <= 500) {
                pusher1.setPosition(0.30);
            } else if (t <= 1000) {
                pusher1.setPosition(0.75);
            } else if (t <= finalTime) {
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
}
