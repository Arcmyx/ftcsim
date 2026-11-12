package org.ftcsim.sim;

/** Immutable robot pose. heading in radians, CCW from field +x. */
public final class Pose {
    public final double x, y, heading;

    public Pose(double x, double y, double heading) { this.x = x; this.y = y; this.heading = heading; }
}
