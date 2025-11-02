package org.firstinspires.ftc.teamcode;
import org.firstinspires.ftc.robotcore.external.navigation.*;

public class RedAutonData {
    public static final Pose2D[] path = new Pose2D[] {
            new Pose2D(DistanceUnit.INCH, 36.00, -57.00, AngleUnit.DEGREES, 0.00),
            new Pose2D(DistanceUnit.INCH, 33.00, -33.00, AngleUnit.DEGREES, -45.00),
            new Pose2D(DistanceUnit.INCH, 6.00, -27.00, AngleUnit.DEGREES, 90.00),
            new Pose2D(DistanceUnit.INCH, 6.00, -57.00, AngleUnit.DEGREES, 90.00),
            new Pose2D(DistanceUnit.INCH, 33.00, -33.00, AngleUnit.DEGREES, -45.00),
            new Pose2D(DistanceUnit.INCH, -12.00, -24.00, AngleUnit.DEGREES, 90.00)
    };

    public static class Tag implements Comparable<Tag> {
        public final String name;
        public final double value;
        public final int index;

        public Tag(String name, double value, int index) {
            this.name = name;
            this.value = value;
            this.index = index;
        }

        @Override
        public int compareTo(Tag other) { return this.index - other.index; }
    }

    public static final Tag[] tags = new Tag[] {
            new Tag("shoot", 9.000, 1),
            new Tag("stopShoot", 1.000, 2),
            new Tag("intake", 0.100, 2),
            new Tag("velocity", 5.000, 2),
            new Tag("intakeOff", 1.000, 4),
            new Tag("velocity", 100.000, 3),
            new Tag("shoot", 10.000, 4),
            new Tag("stopShoot", 1.000, 5),
            new Tag("velocity", 100.000, 5),
            new Tag("velocity", 100.000, 0)
    };

    public static final double VELOCITY_IN_S = 100.00;
    public static final double MAX_ACCEL_IN_S2 = 40.00;
    public static final double TOLERANCE_IN = 5.00;
}
