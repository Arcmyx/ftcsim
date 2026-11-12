package org.firstinspires.ftc.robotcore.external.navigation;

/** Minimal stand-in for the SDK Quaternion. */
public class Quaternion {
    public final float w, x, y, z;
    public Quaternion() { this(1f, 0f, 0f, 0f); }
    public Quaternion(float w, float x, float y, float z) { this.w = w; this.x = x; this.y = y; this.z = z; }
}
