package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

// AprilTag / VisionPortal
import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

@TeleOp(name = "USE THIS Main Code", group = "Robot")
public class MainCode extends OpMode {
    // Drive motors
    DcMotor frontLeftDrive;
    DcMotor frontRightDrive;
    DcMotor backLeftDrive;
    DcMotor backRightDrive;

    // Other motors
    DcMotor flyWheel1;
    DcMotor flyWheel2;
    DcMotor intake;

    // Servos
    Servo pusher1;
    Servo pusher2;

    private static final double SERVO1_POS_A = 0.0;
    private static final double SERVO1_POS_B = 0.5;
    private static final double SERVO2_POS_A = 1.0;
    private static final double SERVO2_POS_B = 0.5;

    // IMU
    IMU imu;

    // AprilTag / Vision
    private static final boolean USE_WEBCAM = true;
    private AprilTagProcessor aprilTag;
    private VisionPortal visionPortal;
    private int motifID = -1;
    private boolean isMotif(int id) {
        return id == 21 || id == 22 || id == 23;
    }
    private String motifName(int id) {
        switch (id) {
            case 21: return "GPP";
            case 22: return "PGP";
            case 23: return "PPG";
            default: return "NONE";
        }
    }

    private final Position cameraPosition = new Position(DistanceUnit.INCH, 0, 0, 0, 0);
    private final YawPitchRollAngles cameraOrientation =
            new YawPitchRollAngles(AngleUnit.DEGREES, 0, -90, 0, 0);

    // State
    double maxPower = 1.0;
    double maxSpeed = 1.0;

    boolean wheelsOn = true;
    boolean intakeOn = true;

    ElapsedTime wheelWait = new ElapsedTime(0);

    private boolean prevA = false, prevY = false, prevX = false, prevLB = false;

    @Override
    public void init() {
        // Motors
        frontLeftDrive = hardwareMap.get(DcMotor.class, "front_left_drive");
        frontRightDrive = hardwareMap.get(DcMotor.class, "front_right_drive");
        backLeftDrive = hardwareMap.get(DcMotor.class, "back_left_drive");
        backRightDrive = hardwareMap.get(DcMotor.class, "back_right_drive");

        flyWheel1 = hardwareMap.get(DcMotor.class, "flywheel1");
        flyWheel2 = hardwareMap.get(DcMotor.class, "flywheel2");
        intake   = hardwareMap.get(DcMotor.class, "intake");

        // Directions
        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        flyWheel2.setDirection(DcMotor.Direction.REVERSE);
        intake.setDirection(DcMotorSimple.Direction.REVERSE);

        frontLeftDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        frontRightDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backLeftDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backRightDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        flyWheel1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flyWheel2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Brakes
        frontLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // IMU
        imu = hardwareMap.get(IMU.class, "imu");
        RevHubOrientationOnRobot orientationOnRobot = new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
        );
        imu.initialize(new IMU.Parameters(orientationOnRobot));

        // Servos
        pusher1 = hardwareMap.get(Servo.class, "pusher1");
        pusher2 = hardwareMap.get(Servo.class, "pusher2");

        // Start positions
        pusher1.setPosition(0.0);
        pusher2.setPosition(0.3);

        // start motors
        flyWheel1.setPower(1.0);
        flyWheel2.setPower(1.0);
        intake.setPower(1.0);

        // AprilTag
        initAprilTag();
    }

    @Override
    public void loop() {
        // Edge detection
        boolean aPressed  = gamepad1.a && !prevA;
        boolean yPressed  = gamepad1.y && !prevY;
        boolean xPressed  = gamepad1.x && !prevX;
        boolean lbPressed = gamepad1.left_bumper && !prevLB;

        // Toggles
        if (aPressed) wheelsOn = !wheelsOn;
        if (yPressed) intakeOn = !intakeOn;
        if (xPressed) wheelWait.reset();
        if (lbPressed) maxPower = (maxPower == 0.5) ? 1.0 : 0.5;

        // Flywheels/intake power based on toggles
        flyWheel1.setPower(wheelsOn ? 1.0 : 0.0);
        flyWheel2.setPower(wheelsOn ? 1.0 : 0.0);
        intake.setPower(intakeOn ? 1.0 : 0.0);

        // Timed servo actions
        double t = wheelWait.milliseconds();
        pusher1.setPosition((t >= 0 && t < 500) ? 0.45 : 0.0);
        pusher2.setPosition((t >= 175 && t < 500) ? 0.05 : 0.3);

        // Drive (robot-centric here; use driveFieldRelative if desired)
        drive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x * 0.4);

        // AprilTag telemetry
        getAprilTag();
        telemetry.update();

        // Update previous button states
        prevA = gamepad1.a;
        prevY = gamepad1.y;
        prevX = gamepad1.x;
        prevLB = gamepad1.left_bumper;
    }

    // Field-relative helper (unused by default)
    private void driveFieldRelative(double forward, double right, double rotate) {
        double theta = Math.atan2(forward, right);
        double r = Math.hypot(right, forward);

        theta = AngleUnit.normalizeRadians(theta -
                imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS));

        double newForward = r * Math.sin(theta);
        double newRight = r * Math.cos(theta);

        drive(newForward, newRight, rotate);
    }

    // Mecanum mixer
    public void drive(double forward, double right, double rotate) {
        double frontLeftPower  = forward + right + rotate;
        double frontRightPower = forward - right - rotate;
        double backRightPower  = forward + right - rotate;
        double backLeftPower   = forward - right + rotate;

        double scale = Math.max(1.0, Math.max(Math.abs(frontLeftPower),
                Math.max(Math.abs(frontRightPower),
                        Math.max(Math.abs(backRightPower), Math.abs(backLeftPower)))));

        frontLeftDrive.setPower (maxSpeed * (frontLeftPower  / scale));
        frontRightDrive.setPower(maxSpeed * (frontRightPower / scale));
        backLeftDrive.setPower  (maxSpeed * (backLeftPower   / scale));
        backRightDrive.setPower (maxSpeed * (backRightPower  / scale));
    }

    // ---- APRILTAG SETUP & TELEMETRY (now INSIDE the class) ----

    private void initAprilTag() {
        aprilTag = new AprilTagProcessor.Builder()
                .setCameraPose(cameraPosition, cameraOrientation)
                .build();

        VisionPortal.Builder builder = new VisionPortal.Builder();
        if (USE_WEBCAM) {
            builder.setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"));
        } else {
            builder.setCamera(BuiltinCameraDirection.BACK);
        }
        builder.addProcessor(aprilTag);
        visionPortal = builder.build();
    }

    private void getAprilTag() {
        if (aprilTag == null) return;

        List<AprilTagDetection> currentDetections = aprilTag.getDetections();
        telemetry.addData("# AprilTags Detected", currentDetections.size());

        for (AprilTagDetection detection : currentDetections) {
            if (detection.metadata != null && detection.robotPose != null && !isMotif(detection.id)) {
                telemetry.addLine(String.format("ID %d: %s", detection.id, detection.metadata.name));
                telemetry.addLine(String.format("XYZ (in): %.1f, %.1f, %.1f",
                        detection.robotPose.getPosition().x,
                        detection.robotPose.getPosition().y,
                        detection.robotPose.getPosition().z));
                telemetry.addLine(String.format("Yaw/Pitch/Roll (deg): %.1f, %.1f, %.1f",
                        detection.robotPose.getOrientation().getYaw(AngleUnit.DEGREES),
                        detection.robotPose.getOrientation().getPitch(AngleUnit.DEGREES),
                        detection.robotPose.getOrientation().getRoll(AngleUnit.DEGREES)));
            } else {
                telemetry.addLine(String.format("ID %d: (no metadata/pose)", detection.id));
            }

            if (motifID == -1 && isMotif(detection.id)) {
                switch (detection.id) {
                    case 21: motifID = 21; break;
                    case 22: motifID = 22; break;
                    case 23: motifID = 23; break;
                }
            }
        }
        telemetry.addLine("Motif ID: " + motifID + " (" + motifName(motifID) + ")");
    }

    @Override
    public void stop() {
        if (visionPortal != null) {
            visionPortal.close();
            visionPortal = null;
        }
    }
}
