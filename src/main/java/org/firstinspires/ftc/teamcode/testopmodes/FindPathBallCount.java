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

@Autonomous(name = "FindPathBallCount")
public class FindPathBallCount extends LinearOpMode {
    public static final String LIMELIGHT_NAME = "limelight";
    public static int PIPELINE_INDEX = 0;
    public static double[] SHOOT_WEIGHT = {0.0, 0.5, 1.0, 2.0};
    public enum Alliance {
        BLUE,
        RED
    }
    public static Alliance ourAlliance = Alliance.RED;
    public static boolean isOnTheirSide(Path path) {
        if(path == null) return true;
        for(int i = 0; i < 50; i++) {
            Pose current = path.get((double) i / 50);
            if(current.x() > 66 && ourAlliance == Alliance.RED || current.x() < 78 && ourAlliance == Alliance.BLUE) return true;
        }
        return false;
    }
    @Override
    public void runOpMode() {
        Limelight3A limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
        limelight.pipelineSwitch(PIPELINE_INDEX);
        limelight.setPollRateHz(100);
        limelight.start();
        Follower follower = Constants.create(hardwareMap);
        Pose preStart = new Pose(72, 24, Math.PI / 2);
        Pose start = new Pose(24, 12, Math.PI / 2);
        follower.setPose(preStart);
        Path path = Paths.line(preStart, start).constant(start);
        telemetry.addData("Status", "ready");
        telemetry.update();

        while (opModeInInit()) {
            if (gamepad1.b) {
                ourAlliance = Alliance.BLUE;
            } else if (gamepad1.x) {
                ourAlliance = Alliance.RED;
            } else if (gamepad1.a) {
                break;
            }
            // Display current selections on the Driver Station
            telemetry.addData("Alliance", ourAlliance == Alliance.RED ? "RED (Press B to switch)" : "BLUE (Press X to switch)");
            telemetry.update();
        }
        System.out.println("Press start!");
        waitForStart();
        follower.follow(path);
        int coolCounter = 0;

        BallCounter counter = hardwareMap.get(BallCounter.class, "ballCounter");

        int count;
        enum State {
            IDLE,
            BALLCHASE,
            SHOOTPATH,
            SHOOTING,
            PARKPATH
        }
        enum TipSide {
            TOP,
            BOTTOM
        }
        TipSide thisSide = TipSide.TOP;
        State status = State.IDLE;
        FindPathWithLimelight finder = new FindPathWithLimelight(limelight, telemetry);
        double searchTurned = 0;
        double lastHeading = follower.pose().heading();
        ElapsedTime runtime = new ElapsedTime();
        runtime.reset();
        boolean endgame = false;
        int shootStart = 0;
        Pose parkPose;
        Pose launchPose;
        if(ourAlliance == Alliance.BLUE) {
            parkPose = new Pose(136.75, 36, Math.PI); // x = 144 - half our bot length
            launchPose = new Pose(84, 126);
        } else {
            parkPose = new Pose(7.25, 108, 0); // x = half our bot length
            launchPose = new Pose(60, 126);
        }
        boolean forcePark = false;
        boolean shouldForcePark = false;
        boolean shouldParkNormal = false;
        Path cachedParkPath = null;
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
            count = counter.getBallCount();

            if (coolCounter > 400) {
                if (!endgame && runtime.seconds() >= 25) {
                    endgame = true;
                    Path parkCandidate = finder.findValidPath(currentPose, parkPose);
                    Path shootCandidate = finder.findValidPath(currentPose, launchPose);
                    if (parkCandidate != null && shootCandidate != null
                            && parkCandidate.curve.length() < shootCandidate.curve.length()) {
                        forcePark = true;
                        cachedParkPath = parkCandidate;
                    }
                    if (status != State.SHOOTING && !forcePark) {
                        status = State.IDLE;
                    }
                }
                shouldForcePark = endgame && forcePark;
                shouldParkNormal = endgame && !forcePark && count == 0;
                if ((shouldForcePark || shouldParkNormal) && status != State.PARKPATH) {

                    Path pathToPark = (cachedParkPath != null)
                            ? cachedParkPath
                            : finder.findValidPath(currentPose, parkPose);
                    cachedParkPath = null;
                    if (pathToPark != null) {
                        status = State.PARKPATH;
                        follower.follow(pathToPark.constant(parkPose));
                    }
                }
                if (!shouldForcePark && status == State.IDLE) {
                    if (count == 0) {
                        status = State.BALLCHASE;
                    } else {
                        double dist = Math.hypot(currentPose.x() - launchPose.x(), currentPose.y() - launchPose.y());
                        if (dist < 1.0) {
                            status = State.SHOOTING;
                            shootStart = coolCounter;
                        } else {
                            Path shootingPath = finder.findValidPath(currentPose, launchPose);

                            if(shootingPath != null) {
                                if(thisSide == TipSide.TOP) shootingPath = shootingPath.constant(-Math.PI / 2);
                                else shootingPath = shootingPath.constant(Math.PI / 2);
                                boolean isInvalidShootingPath = isOnTheirSide(shootingPath);
                                System.out.println(isInvalidShootingPath ? "                                                           ILLEGAL SHOOT PATH MAN" : "legal :)");
                                if(!isInvalidShootingPath) {
                                    follower.follow(shootingPath);
                                    status = State.SHOOTPATH;
                                }
                            }
                        }
                    }
                }
                if (!shouldForcePark && status == State.BALLCHASE) {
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

                        if (chasePath != null) {
                            boolean isInvalidChasePath = isOnTheirSide(chasePath);
                            System.out.println(isInvalidChasePath
                                    ? "                                                           ILLEGAL CHASE PATH MAN"
                                    : "legal chase :)");

                            Path possibleShootingPath = finder.findValidPath(currentPose, launchPose);
                            if (possibleShootingPath != null) {
                                if (thisSide == TipSide.TOP) possibleShootingPath = possibleShootingPath.constant(-Math.PI / 2);
                                else possibleShootingPath = possibleShootingPath.constant(Math.PI / 2);

                                boolean isInvalidShootingPath = isOnTheirSide(possibleShootingPath);
                                System.out.println(isInvalidShootingPath
                                        ? "                                                           ILLEGAL POSSIBLE SHOOT PATH MAN"
                                        : "legal possible shoot :)");

                                if (!isInvalidShootingPath
                                        && possibleShootingPath.curve.length() < chasePath.curve.length() * SHOOT_WEIGHT[count]) {
                                    System.out.println("Shooting instead of chasing, holding " + count);
                                    status = State.SHOOTPATH;
                                    follower.follow(possibleShootingPath);
                                }
                            }
                        }
                    }
                }
                if (!shouldForcePark && status == State.SHOOTING) {
                    if (count == 0) {
                        status = State.IDLE;
                    } else if ((coolCounter - shootStart) % 40 == 0) {
                        counter.launchOne();
                        System.out.println("Kapow! We score!");
                    }
                }
            }
            coolCounter++;
            telemetry.addData("balls: ", count);
            telemetry.addData("Auto time: ", ((int)runtime.seconds() / 60) + ":" + String.format("%02d", ((int)runtime.seconds() % 60)) + "." + String.format("%03d", ((int)runtime.milliseconds() % 1000)));
            telemetry.addData("State: ", status.toString());
            telemetry.addData("cool: ", coolCounter);
            telemetry.addData("mode", follower.mode());
            telemetry.addData("pose", "%.1f, %.1f, %.0f deg", currentPose.x(), currentPose.y(), Math.toDegrees(currentPose.heading()));
            telemetry.addData("busy", follower.isBusy());
            telemetry.update();
        }
    }
}