package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

@Disabled
@Autonomous(name="Auto", group="Robot")
public class Auto extends LinearOpMode {
    private final AutoRobotController robot = new AutoRobotController();
    private final AprilTag april = new AprilTag("Webcam 1");

    @Override
    public void runOpMode() {
        // Initialize hardware and subsystems here
        robot.init(hardwareMap);
        april.init(hardwareMap);

        // Set initial servo positions
        robot.setAnglerPositions(0.25, 0.45);
        robot.setPusherPosition(0.5);

        waitForStart();
        if (!opModeIsActive()) return;

        robot.driveFieldRelative(5, 0, 0, 0.5);

        sleep(500);
    }

}

