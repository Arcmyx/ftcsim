package org.firstinspires.ftc.teamcode.testopmodes;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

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
    private static final int CLASS_YELLOW = 0;
    private static final int CLASS_RED = 1;
    private static final int CLASS_BLUE = 2;

    private Set<Integer> allowedClasses =
            new HashSet<>(Arrays.asList(CLASS_RED, CLASS_BLUE, CLASS_YELLOW));
    @Override
    public void runOpMode() {
        limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
        limelight.pipelineSwitch(PIPELINE_INDEX);
        limelight.setPollRateHz(100);
        limelight.start();
        allowedClasses = setOf(CLASS_YELLOW, CLASS_RED, CLASS_BLUE);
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
            if (status == State.SHOOTPATH && !follower.isBusy()) {
                status = State.IDLE;
            }
            int shootStart = 0;
            double pos = (double) (Math.min(coolCounter, 1000) - 400) / 600;
            Point p = new Point(0,0);
            count = counter.getBallCount();
            FindPathWithLimelight finder = new FindPathWithLimelight(limelight, telemetry);
            if (coolCounter > 400) {
                p.x = movingPath.get(pos).x();
                p.y = movingPath.get(pos).y();
                if (status == State.IDLE) {
                    if (count < 4) {
                        //follower.follow(searchPath);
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
                if (status == State.BALLCHASE) {
                    if (count >= 4) {
                        status = State.IDLE;
                    } else {
                        finder.chase(follower, currentPose);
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