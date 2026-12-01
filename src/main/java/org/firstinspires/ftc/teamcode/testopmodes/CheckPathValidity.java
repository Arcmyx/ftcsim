package org.firstinspires.ftc.teamcode.testopmodes;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.autonomous.tuning.Constants;

@Autonomous(name = "CheckPathValidity")
class Point {
    public double x;
    public double y;
    public Point(double x, double y) {
        this.x = x;
        this.y = y;
    }
}
class Line {
    public Point start;
    public Point end;
    public Line(Point start, Point end) {
        this.start = start;
        this.end = end;
    }
}
class Rectangle {
    private double x;
    private double y; // Pedro coordinate system
    private double width;
    private double height;
    public Rectangle(double xU, double yU, double widthU, double heightU) {
        x = xU;
        y = yU;
        width = widthU;
        height = heightU;
    }
    public boolean isPointInRectangle(Point point) {
        return (x <= point.x && point.x <= x + width) && (y <= point.y && point.y <= y + height);
    }
}
public class CheckPathValidity extends LinearOpMode {
    public static final double ROBOT_WIDTH = 14.5;
    public static final double ROBOT_LENGTH = 18.75;
    public static final double MAX_ROBOT_SIZE = Math.sqrt((Math.pow(ROBOT_WIDTH, 2) + Math.pow(ROBOT_LENGTH, 2))); // Represents the biggest our robot can be along either the x or the y-axis
    public static final double HIVE_HEIGHT = 38.898; // From official field CAD
    public static final Line HIVE_LEFT_LINE = new Line(new Point(48, (72 - HIVE_HEIGHT / 2)), new Point(48, (72 + HIVE_HEIGHT / 2)));
    public static final Line HIVE_RIGHT_LINE = new Line(new Point(96, (72 - HIVE_HEIGHT / 2)), new Point(96, (72 + HIVE_HEIGHT / 2)));
    public static boolean isColliding(Point robotPos, double headingRadians,
                                      double length, double trackWidth, Line line) {
        // World -> robot-local: translate robot center to origin, then un-rotate.
        double c = Math.cos(-headingRadians);
        double s = Math.sin(-headingRadians);

        double ax = line.start.x - robotPos.x, ay = line.start.y - robotPos.y;
        double bx = line.end.x - robotPos.x,   by = line.end.y - robotPos.y;

        double x1 = ax * c - ay * s;
        double y1 = ax * s + ay * c;
        double x2 = bx * c - by * s;
        double y2 = bx * s + by * c;

        // Robot box in local space: +x is forward, so length runs along x.
        double hx = length / 2.0;
        double hy = trackWidth / 2.0;

        // Liang-Barsky clip of the segment against [-hx, hx] x [-hy, hy]
        double dx = x2 - x1, dy = y2 - y1;
        double t0 = 0.0, t1 = 1.0;
        double[] p = {-dx, dx, -dy, dy};
        double[] q = {x1 + hx, hx - x1, y1 + hy, hy - y1};

        for (int i = 0; i < 4; i++) {
            if (p[i] == 0) {
                if (q[i] < 0) return false;   // parallel to this edge and outside it
            } else {
                double t = q[i] / p[i];
                if (p[i] < 0) {
                    if (t > t1) return false;
                    if (t > t0) t0 = t;
                } else {
                    if (t < t0) return false;
                    if (t < t1) t1 = t;
                }
            }
        }
        return true;
    }
    public static boolean isPathValid(Path path) {
        for(double i = 0; i < 200; i++) {
            Point p = new Point(0,0);
            p.x = path.get(i / 200).x();
            p.y = path.get(i / 200).y();
            double heading = path.get(i / 200).heading();
            boolean collidingLeft = isColliding(p, heading, ROBOT_LENGTH, ROBOT_WIDTH, HIVE_LEFT_LINE);
            boolean collidingRight = isColliding(p, heading, ROBOT_LENGTH, ROBOT_WIDTH, HIVE_RIGHT_LINE);
            if(collidingLeft || collidingRight) {
                return false;
            }
        }
        return true;
    }
    @Override
    public void runOpMode() {
        Follower follower = Constants.create(hardwareMap);
        Pose start = new Pose(72, 24, Math.PI / 2);
        Pose trueStart = new Pose(12, 12, Math.PI / 2);
        Pose end = new Pose(132, 132, Math.PI / 2);
        Pose end2 = new Pose(132, 100, Math.PI / 2);
        Pose c1 = new Pose(132, 12, 0);
        Pose c2 = new Pose(12, 132, 0);
        follower.setPose(start);
        Path path = Paths.line(start, trueStart).constant(start);
        telemetry.addData("Status", "ready");
        telemetry.update();
        waitForStart();
        follower.follow(path);
        int coolCounter = 0;
        Path movingPath = Paths.curve(trueStart, c1, c2, end).tangent();
        Path badPath1 = Paths.curve(trueStart, new Pose(50, 100, 0), end).tangent();
        Path badPath2 = Paths.curve(trueStart, new Pose(100, 50, 0), end).tangent();
        // Path movingPath = Paths.line(trueStart, end2).tangent();
        boolean valid = isPathValid(badPath1);


        System.out.println(valid);
        while (opModeIsActive()) {
            follower.update();
            Pose currentPose = follower.pose();
            double pos = (double) (Math.min(coolCounter, 1000) - 400) / 600;
            Point p = new Point(0,0);
            if(coolCounter > 400) {
                follower.follow(movingPath);
                p.x = movingPath.get(pos).x();
                p.y = movingPath.get(pos).y();
            }
            coolCounter++;
            telemetry.addData("x: ", p.x);
            telemetry.addData("y: ", p.y);
            telemetry.addData("valid: ", valid);
            telemetry.addData("max bot size: ", MAX_ROBOT_SIZE);
            telemetry.addData("cool: ", coolCounter);
            telemetry.addData("mode", follower.mode());
            telemetry.addData("pose", "%.1f, %.1f, %.0f deg", currentPose.x(), currentPose.y(), Math.toDegrees(currentPose.heading()));
            telemetry.addData("busy", follower.isBusy());
            telemetry.update();
        }
    }
}