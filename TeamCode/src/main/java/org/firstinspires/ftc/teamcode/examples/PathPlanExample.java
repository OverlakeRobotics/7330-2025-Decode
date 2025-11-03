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

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.components.GoBildaPinpointOdometry;
import org.firstinspires.ftc.teamcode.drivers.GoBildaPinpointDriver;
import org.firstinspires.ftc.teamcode.system.BasicHolonomicDrivetrain;
import org.firstinspires.ftc.teamcode.system.OdometryHolonomicDrivetrain;

import java.util.Arrays;

import org.json.JSONArray;
import org.json.JSONObject;
import org.json.JSONException;
import java.nio.file.Files;
import java.nio.file.Paths;

@Config
@Autonomous(name = "Path Planning Example", group = "Autonomous")
public class PathPlanExample extends OpMode {
    public double yOffset = 152.0; // mm
    public double xOffset = -25.0; // mm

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
    boolean shootWait = false;

    DcMotorEx flyWheel1;
    DcMotorEx flyWheel2;

    double flyWheelMaxSpeed = 1800;
    double flyWheelPower = 0.4;

    DcMotor intake;
    boolean intakeOn = false;
    double intakePower = 1.0;

    Servo pusher1;

    ElapsedTime pusherTimer = new ElapsedTime();

    @Override
    public void init() {
        GoBildaPinpointDriver pinpointDriver = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpointDriver.setOffsets(xOffset, yOffset);
        driveTrain = new OdometryHolonomicDrivetrain(
                hardwareMap.get(DcMotorEx.class, "backLeft"),
                hardwareMap.get(DcMotorEx.class, "backRight"),
                hardwareMap.get(DcMotorEx.class, "frontLeft"),
                hardwareMap.get(DcMotorEx.class, "frontRight"),
                new GoBildaPinpointOdometry(pinpointDriver)
        );

        flyWheel1 = hardwareMap.get(DcMotorEx.class, "flywheel1");
        flyWheel2 = hardwareMap.get(DcMotorEx.class, "flywheel2");

        flyWheel2.setDirection(DcMotor.Direction.REVERSE);
        flyWheel1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        flyWheel2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        flyWheel1.setVelocity(0.0);
        flyWheel2.setVelocity(0.0);

        PIDFCoefficients adjustedPID = new PIDFCoefficients(10.0, 3.0, 5.0, 0.0);
        flyWheel1.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, adjustedPID);

        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        intake.setPower(0.0);

        pusher1 = hardwareMap.get(Servo.class, "pusher1");
        pusher1.setPosition(0.65);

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
        flyWheel1.setVelocity(flyWheelMaxSpeed * flyWheelPower);
        flyWheel2.setVelocity(flyWheelMaxSpeed * flyWheelPower);
    }


    @Override
    public void loop() {
        driveTrain.updatePosition();
        PathServer.setRobotPose(driveTrain.getPosition());
        flyWheel1.setVelocity(flyWheelMaxSpeed * flyWheelPower);
        flyWheel2.setVelocity(flyWheelMaxSpeed * flyWheelPower);
        if (pauseTimeLeft <= 0) {
            driveTrain.drive();
            int nextPointIndex = driveTrain.getNextPointIndex();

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
                    case "shoot":
                        shooting = true;
                        pauseTimeLeft += currTag.value;
                        pausedIndex = nextPointIndex;
                        driveTrain.setPositionDrive(positions[nextPointIndex - 1], velocity);
                        break;
                    case "stopShoot":
                        shooting = false;
                        pauseTimeLeft += currTag.value;
                        pausedIndex = nextPointIndex;
                        driveTrain.setPositionDrive(positions[nextPointIndex - 1], velocity);
                        break;
                    case "intake":
                        intakeOn = true;
                        intake.setPower(intakePower);
                        pauseTimeLeft += currTag.value;
                        pausedIndex = nextPointIndex;
                        driveTrain.setPositionDrive(positions[nextPointIndex - 1], velocity);
                        break;
                    case "intakeOff":
                        intakeOn = false;
                        intake.setPower(0.0);
                        pauseTimeLeft += currTag.value;
                        pausedIndex = nextPointIndex;
                        driveTrain.setPositionDrive(positions[nextPointIndex - 1], velocity);
                        break;

                }
                lastTagIndex++;
            }
        } else {

            if (!shooting) {
                pusherTimer.reset();
            }

            if (pusherTimer.milliseconds() < 75 && pusherTimer.milliseconds() > 15) {
                intake.setPower(-intakePower);
            }

            if (pusherTimer.milliseconds() >= 75 && pusherTimer.milliseconds() < 2500) {
                intake.setPower(intakePower);
            }

            if (pusherTimer.milliseconds() >= 2500 && pusherTimer.milliseconds() < 3000) {
                intake.setPower(0.0);
                pusher1.setPosition(1.0);
            } else {
                pusher1.setPosition(0.65);
            }

            if (pusherTimer.milliseconds() >= 3000) {
                intake.setPower(0.0);
                pusherTimer.reset();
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
}
