package org.firstinspires.ftc.teamcode.testopmodes;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.autonomous.tuning.Constants;
import org.ftcsim.hardware.BallCounter;

import java.util.Arrays;
import java.util.HashSet;
import java.util.Set;

@Autonomous(name = "FindPathBallCount")
public class FindPathBallCount extends LinearOpMode {
    private static Set<Integer> setOf(Integer... ids) {
        return new HashSet<>(Arrays.asList(ids));
    }
    private Limelight3A limelight;
    public static final String LIMELIGHT_NAME = "limelight";
    public static int PIPELINE_INDEX = 0;
    public static double[] SHOOT_WEIGHT = {0.0, 0.5, 1.0, 2.0};
    @Override
    public void runOpMode() {
        limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
        limelight.pipelineSwitch(PIPELINE_INDEX);
        limelight.setPollRateHz(100);
        limelight.start();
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
        Path movingPath;
        Pose launchPose = new Pose(60, 24);
        movingPath = new FindPathWithLimelight().findValidPath(start, end);
        BallCounter counter = hardwareMap.get(BallCounter.class, "ballCounter");

        int count;
        enum State {
            IDLE,
            BALLCHASE,
            SHOOTPATH,
            SHOOTING,
            PARKPATH
        }
        State status = State.IDLE;
        FindPathWithLimelight finder = new FindPathWithLimelight(limelight, telemetry);
        double searchTurned = 0;
        double lastHeading = follower.pose().heading();
        ElapsedTime runtime = new ElapsedTime();
        runtime.reset();
        boolean endgame = false;
        int shootStart = 0;
        while (opModeIsActive()) {
            follower.update();
            Pose currentPose = follower.pose();
            if (status == State.SHOOTPATH && !follower.isBusy()) {
                status = State.IDLE;
            }

            double turnStep = Math.IEEEremainder(currentPose.heading() - lastHeading, 2 * Math.PI);
            lastHeading = currentPose.heading();
            if (status != State.BALLCHASE || follower.isBusy()) searchTurned = 0;
            else searchTurned += turnStep;


            double pos = (double) (Math.min(coolCounter, 1000) - 400) / 600;
            Point p = new Point(0,0);
            count = counter.getBallCount();
            Pose parkPose = new Pose(0, 0, 0);
            if (coolCounter > 400) {
                p.x = movingPath.get(pos).x();
                p.y = movingPath.get(pos).y();
                if (!endgame && runtime.seconds() >= 25) {
                    endgame = true;
                    if (status != State.SHOOTING) status = State.IDLE;
                }
                if (endgame && count == 0 && status != State.PARKPATH) {
                    status = State.PARKPATH;
                    follower.follow(finder.findValidPath(currentPose, parkPose).constant(parkPose));
                }
                if (status == State.IDLE) {
                    if (count == 0) {
                        status = State.BALLCHASE;
                    } else {
                        double dist = Math.hypot(currentPose.x() - launchPose.x(), currentPose.y() - launchPose.y());
                        if (dist < 1.0) {
                            status = State.SHOOTING;
                            shootStart = coolCounter;
                        } else {
                            Path shootingPath = finder.findValidPath(currentPose, launchPose).constant(Math.PI / 2);
                            follower.follow(shootingPath);
                            status = State.SHOOTPATH;
                        }
                    }
                }
                if (status == State.BALLCHASE) {
                    if (count >= 4) {
                        status = State.IDLE;
                    } else {
                        Path chasePath = finder.chase(follower, currentPose);
                        if (chasePath == null && !finder.isLooking()
                                && Math.abs(searchTurned) >= 2 * Math.PI) {
                            System.out.println("Full turn, nothing to chase: finishing up");
                            status = State.IDLE;
                            endgame = true;
                        }
                        if(chasePath != null)  {
                            System.out.println("Chase path length: " + chasePath.curve.length());
                            Path possibleShootingPath = finder.findValidPath(currentPose, launchPose).constant(Math.PI / 2);
                            if(possibleShootingPath != null) {
                                System.out.println("Shoot path length: " + possibleShootingPath.curve.length()); // chasePath should be defined so it only runs when we have to make a decision
                                if (possibleShootingPath.curve.length() < chasePath.curve.length() * SHOOT_WEIGHT[count]) {
                                    System.out.println("Shooting instead of chasing, holding " + count);
                                    status = State.SHOOTPATH;
                                    follower.follow(possibleShootingPath);
                                }
                            }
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