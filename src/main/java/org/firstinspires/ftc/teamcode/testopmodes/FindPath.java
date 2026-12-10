package org.firstinspires.ftc.teamcode.testopmodes;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.autonomous.tuning.Constants;

class Tile {
    public int tileX;
    public int tileY;
    public Tile(int tileX, int tileY) {
        this.tileX = tileX;
        this.tileY = tileY;
    }
    public int getTileIndex() {
        return tileX + tileY * 6;
    }
    public static Tile getTile(double ptX, double ptY) {
        int x = Math.min((int)(ptX / 24), 5);
        int y = Math.min((int)(ptY / 24), 5);
        return new Tile(x, y);
    }
}
@Autonomous(name = "FindPath")
public class FindPath extends LinearOpMode {
        @Override
    public void runOpMode() {
        Follower follower = Constants.create(hardwareMap);
        Pose preStart = new Pose(72, 24, Math.PI / 2);
        Pose start = new Pose(48, 24, Math.PI / 2);
        Pose end = new Pose(48, 120, Math.PI / 2);
        Pose c1 = new Pose(132, 12, 0);
        Pose c2 = new Pose(12, 132, 0);
        follower.setPose(preStart);
        Path path = Paths.line(preStart, start).constant(start);
        telemetry.addData("Status", "ready");
        telemetry.update();
        waitForStart();
        follower.follow(path);
        int coolCounter = 0;
        Path movingPath = Paths.curve(start, c1, c2, end).tangent();
        Path badPath1 = Paths.curve(start, new Pose(50, 100, 0), end).tangent();
        Path badPath2 = Paths.curve(start, new Pose(100, 50, 0), end).tangent();
        // Path movingPath = Paths.line(trueStart, end2).tangent();
        Path initial = Paths.line(start, end).tangent();
        movingPath = new FindPathWithLimelight().findValidPath(start, end);
        /*if(CheckPathValidity.isPathValid(initial)) {
            System.out.println("Travelling to initial linear path!");
            movingPath = initial;
        } else {
            Tile botTile = Tile.getTile(start.x(), start.y());
            Tile targetTile = Tile.getTile(end.x(), end.y());
            System.out.println((targetTile.tileX - botTile.tileX) + ", " + (targetTile.tileY - botTile.tileY));
            // try x-y
            System.out.println((targetTile.tileX * 24 + 12));
            System.out.println((botTile.tileY * 24 + 12));
            Pose inter = new Pose((targetTile.tileX * 24 + 12), (botTile.tileY * 24 + 12), 0);
            Path xy = Paths.curve(start, inter, inter, inter, inter, end).tangent();
            if(CheckPathValidity.isPathValid(xy)) {
                movingPath = xy;
            } else {
                // try y-x
                Pose inter2 = new Pose((botTile.tileX * 24 + 12), (targetTile.tileY * 24 + 12), 0);
                Path yx = Paths.curve(start, inter2, inter2, inter2, inter2, end).tangent();
                if(CheckPathValidity.isPathValid(yx)) {
                    movingPath = yx;
                } else {
                    // movingPath = Paths.line(start, preStart).constant(Math.PI/2);
                    Pose inter3 = new Pose((botTile.tileX * 24 + 12), (botTile.tileY - 1) * 24 + 12, 0);
                    Pose inter4 = new Pose((targetTile.tileX * 24 + 12), (botTile.tileY - 1) * 24 + 12, 0);
                    Path below = Paths.curve(start, inter3, inter3, inter3, inter3, inter4, inter4, inter4, inter4, end).tangent();
                    if(CheckPathValidity.isPathValid(below)) {
                        movingPath = below;
                    } else {
                        Pose inter5 = new Pose((botTile.tileX * 24 + 12), (botTile.tileY + 1) * 24 + 12, 0);
                        Pose inter6 = new Pose((targetTile.tileX * 24 + 12), (botTile.tileY + 1) * 24 + 12, 0);
                        Path above = Paths.curve(start, inter5, inter5, inter5, inter5, inter6, inter6, inter6, inter6, end).tangent();
                        if(CheckPathValidity.isPathValid(above)) {
                            movingPath = above;
                        } else {

                        }
                    }
                }
            }
        }*/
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
            telemetry.addData("cool: ", coolCounter);
            telemetry.addData("mode", follower.mode());
            telemetry.addData("pose", "%.1f, %.1f, %.0f deg", currentPose.x(), currentPose.y(), Math.toDegrees(currentPose.heading()));
            telemetry.addData("busy", follower.isBusy());
            telemetry.update();
        }
    }
}