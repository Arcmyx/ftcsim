package org.firstinspires.ftc.robotcore.external.navigation;

/**
 * Minimal stand-in for the SDK Pose3D. Detector pipelines never produce a botpose,
 * so the sim returns an all-zero pose. Position/orientation accessors are NOT implemented.
 */
public class Pose3D {
    public final double x, y, z, yaw, pitch, roll;

    public Pose3D() { this(0, 0, 0, 0, 0, 0); }

    public Pose3D(double x, double y, double z, double yaw, double pitch, double roll) {
        this.x = x; this.y = y; this.z = z; this.yaw = yaw; this.pitch = pitch; this.roll = roll;
    }

    @Override public String toString() {
        return String.format("Pose3D(x=%.3f y=%.3f z=%.3f yaw=%.1f pitch=%.1f roll=%.1f)", x, y, z, yaw, pitch, roll);
    }
}
