package org.ftcsim.sim;

/** Immutable ball on the floor. Field coordinates: origin at field center, inches, +x right, +y up (top view). */
public final class Ball {
    public final int id;
    public final BallType type;
    public final double x, y, radius;

    public Ball(int id, BallType type, double x, double y, double radius) {
        this.id = id; this.type = type; this.x = x; this.y = y; this.radius = radius;
    }
}
