package org.firstinspires.ftc.teamcode;

// AprilTag / VisionPortal
import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.List;

public class AprilTag {
    // AprilTag / Vision
    private final boolean useWebcam;
    private final String webcamName;
    private AprilTagProcessor aprilTag;
    private VisionPortal visionPortal;

    // Motif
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

    public AprilTag(boolean useWebcam, String webcamName) {
        this.useWebcam = useWebcam;
        this.webcamName = webcamName;
    }

    public void init(HardwareMap hardwareMap) {
        aprilTag = new AprilTagProcessor.Builder()
                .setCameraPose(cameraPosition, cameraOrientation)
                .build();

        VisionPortal.Builder builder = new VisionPortal.Builder();
        if (useWebcam) {
            builder.setCamera(hardwareMap.get(WebcamName.class, webcamName));
        } else {
            builder.setCamera(BuiltinCameraDirection.BACK);
        }
        builder.addProcessor(aprilTag);
        visionPortal = builder.build();
    }

    public void updateTelemetry(Telemetry telemetry) {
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
                motifID = detection.id;
            }
        }
        telemetry.addLine("Motif ID: " + motifID + " (" + motifName(motifID) + ")");
    }

    public int getMotifID() { return motifID; }

    public void close() {
        if (visionPortal != null) {
            visionPortal.close();
            visionPortal = null;
        }
    }
}
