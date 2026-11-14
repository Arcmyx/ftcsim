package org.firstinspires.ftc.teamcode.testopmodes;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.autonomous.tuning.Constants;
import org.w3c.dom.css.Rect;

@Autonomous(name = "CheckPathValidity")
class Point {
    public double x;
    public double y;
    public Point(double xU, double yU) {
        x = xU;
        y = yU;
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
    @Override
    public void runOpMode() {
        Follower follower = Constants.create(hardwareMap);
        Pose start = new Pose(72, 24, Math.PI / 2);
        Pose trueStart = new Pose(12, 12, Math.PI / 2);
        Pose end = new Pose(132, 132, Math.PI / 2);
        Pose c1 = new Pose(132, 0, 0);
        Pose c2 = new Pose(0, 132, 0);
        follower.setPose(start);
        Path path = Paths.line(start, trueStart).constant(start);
        telemetry.addData("Status", "ready");
        telemetry.update();
        waitForStart();
        follower.follow(path);
        int coolCounter = 0;
        Path movingPath = Paths.curve(trueStart, c1, c2, end).tangent();
        boolean valid = true;
        final double ROBOT_WIDTH = 14.5;
        final double ROBOT_LENGTH = 18.75;
        final double MAX_ROBOT_SIZE = Math.sqrt((Math.pow(ROBOT_WIDTH, 2) + Math.pow(ROBOT_LENGTH, 2))); // Represents the biggest our robot can be along either the x or the y-axis
        final double HIVE_HEIGHT = 38.898; // From official field CAD
        final Rectangle HIVE_LEFT = new Rectangle((48 - MAX_ROBOT_SIZE / 2), ((72 - HIVE_HEIGHT / 2) - MAX_ROBOT_SIZE / 2), MAX_ROBOT_SIZE, (HIVE_HEIGHT + MAX_ROBOT_SIZE));
        final Rectangle HIVE_RIGHT = new Rectangle((96 - MAX_ROBOT_SIZE / 2), ((72 - HIVE_HEIGHT / 2) - MAX_ROBOT_SIZE / 2), MAX_ROBOT_SIZE, (HIVE_HEIGHT + MAX_ROBOT_SIZE));
        final Point pTEAP = new Point(35, 72); // the Point to end all Points!
        valid = !(HIVE_LEFT.isPointInRectangle(pTEAP) && HIVE_RIGHT.isPointInRectangle(pTEAP));
        while (opModeIsActive()) {
            follower.update();
            Pose currentPose = follower.pose();
            if(coolCounter > 400) {
                follower.follow(movingPath);
            }
            coolCounter++;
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