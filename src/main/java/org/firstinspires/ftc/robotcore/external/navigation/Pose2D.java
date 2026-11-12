package org.firstinspires.ftc.robotcore.external.navigation;

public class Pose2D {
    private final DistanceUnit distanceUnit;
    private final double x;
    private final double y;
    private final AngleUnit angleUnit;
    private final double heading;

    public Pose2D(DistanceUnit distanceUnit, double x, double y, AngleUnit angleUnit, double heading) {
        this.distanceUnit = distanceUnit;
        this.x = x;
        this.y = y;
        this.angleUnit = angleUnit;
        this.heading = heading;
    }

    public double getX(DistanceUnit unit) {
        if (unit == distanceUnit) return x;
        if (unit == DistanceUnit.INCH && distanceUnit == DistanceUnit.MM) return x / 25.4;
        if (unit == DistanceUnit.MM && distanceUnit == DistanceUnit.INCH) return x * 25.4;
        return x;
    }

    public double getY(DistanceUnit unit) {
        if (unit == distanceUnit) return y;
        if (unit == DistanceUnit.INCH && distanceUnit == DistanceUnit.MM) return y / 25.4;
        if (unit == DistanceUnit.MM && distanceUnit == DistanceUnit.INCH) return y * 25.4;
        return y;
    }

    public double getHeading(AngleUnit unit) {
        if (unit == angleUnit) return heading;
        if (unit == AngleUnit.DEGREES && angleUnit == AngleUnit.RADIANS) return Math.toDegrees(heading);
        if (unit == AngleUnit.RADIANS && angleUnit == AngleUnit.DEGREES) return Math.toRadians(heading);
        return heading;
    }

    public double getX() { return x; }
    public double getY() { return y; }
    public double getHeading() { return heading; }
    public DistanceUnit getDistanceUnit() { return distanceUnit; }
    public AngleUnit getAngleUnit() { return angleUnit; }

    @Override
    public String toString() {
        return String.format("Pose2D(x=%.2f %s, y=%.2f %s, heading=%.2f %s)", x, distanceUnit, y, distanceUnit, heading, angleUnit);
    }
}
