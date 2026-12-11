package org.firstinspires.ftc.teamcode.testopmodes;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.autonomous.tuning.Constants;
import org.ftcsim.hardware.BallCounter;
@Autonomous(name = "FindPathBallCount")
public class FindPathBallCount extends LinearOpMode {
        @Override
    public void runOpMode() {
        Follower follower = Constants.create(hardwareMap);
        Pose preStart = new Pose(72, 24, Math.PI / 2);
        Pose start = new Pose(24, 12, Math.PI / 2);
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
        Pose launchPose = new Pose(60, 24);
        movingPath = new FindPathWithLimelight().findValidPath(start, end);
        Path searchPath = Paths.curve(start, new Pose(0, 141.5, 0), new Pose(48, 141.5, 0), start).tangent();
        BallCounter counter = hardwareMap.get(BallCounter.class, "ballCounter");
        int count;
        enum State {
            IDLE,
            BALLCHASE,
            SHOOTPATH,
            SHOOTING
        }
        State status = State.IDLE;
        while (opModeIsActive()) {
            follower.update();
            Pose currentPose = follower.pose();
            if (status != State.IDLE && status != State.SHOOTING && !follower.isBusy()) {
                status = State.IDLE;
            }
            int shootStart = 0;
            double pos = (double) (Math.min(coolCounter, 1000) - 400) / 600;
            Point p = new Point(0,0);
            count = counter.getBallCount();
            if (coolCounter > 400) {
                p.x = movingPath.get(pos).x();
                p.y = movingPath.get(pos).y();
                if (status == State.IDLE) {
                    if (count < 4) {
                        follower.follow(searchPath);
                        status = State.BALLCHASE;
                    } else {
                        double dist = Math.hypot(currentPose.x() - launchPose.x(), currentPose.y() - launchPose.y());
                        if (dist < 1.0) {
                            status = State.SHOOTING;
                            shootStart = coolCounter;
                        } else {
                            Path shootingPath = new FindPathWithLimelight().findValidPath(currentPose, launchPose).constant(Math.PI / 2);
                            follower.follow(shootingPath);
                            status = State.SHOOTPATH;
                        }
                    }
                }
                if (status == State.SHOOTING) {
                    if (count == 0) {
                        status = State.IDLE;
                    } else if ((coolCounter - shootStart) % 40 == 0) {
                        counter.launchOne();
                        System.out.println("Kapow! We score!");
                    }
                }
            }
            coolCounter++;


            telemetry.addData("x: ", p.x);
            telemetry.addData("y: ", p.y);
            telemetry.addData("balls: ", count);
            telemetry.addData("State: ", status.toString());
            telemetry.addData("cool: ", coolCounter);
            telemetry.addData("mode", follower.mode());
            telemetry.addData("pose", "%.1f, %.1f, %.0f deg", currentPose.x(), currentPose.y(), Math.toDegrees(currentPose.heading()));
            telemetry.addData("busy", follower.isBusy());
            telemetry.update();
        }
    }
}