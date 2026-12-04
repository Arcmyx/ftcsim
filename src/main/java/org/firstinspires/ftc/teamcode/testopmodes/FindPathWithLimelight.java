package org.firstinspires.ftc.teamcode.testopmodes;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.autonomous.tuning.Constants;

import java.util.Arrays;
import java.util.HashSet;
import java.util.List;
import java.util.NoSuchElementException;
import java.util.Set;

import java.io.FileWriter;
import java.io.PrintWriter;
import java.io.IOException;

@Autonomous(name = "FindPath")
public class FindPathWithLimelight extends LinearOpMode {
    private static Set<Integer> setOf(Integer... ids) {
        return new HashSet<>(Arrays.asList(ids));
    }
    // NOTE: THESE INSTANCE VARS COPIED FROM HiveVision.java!!!
    private static final String LIMELIGHT_NAME = "limelight";
    public static int PIPELINE_INDEX = 0;

    private static final int CLASS_YELLOW = 0;
    private static final int CLASS_RED = 1;
    private static final int CLASS_BLUE = 2;

    private Set<Integer> allowedClasses =
            new HashSet<>(Arrays.asList(CLASS_RED, CLASS_BLUE, CLASS_YELLOW));

    public static double MIN_CONF = 0.30;
    private static final long MAX_STALENESS_MS = 500; // Changed from microseconds because us was the incorrect unit & tuned value

    public static double LOCK_GATE_DEG = 12.0;
    public static long LOCK_LOST_MS = 300;
    public static double CHASE_FWD_POWER = -0.40; // Be ready to change this if the robot flies backwards!
    public static double TURN_KP = -0.015; // TODO tune PID
    public static double MIN_TURN = 0.08;
    public static double MAX_TURN = 0.60;
    public static double SEARCH_TURN = 0.30;

    private static final double TA_DISTANCE_K = 55.0 * Math.sqrt(0.280); // TODO use limelight dashboard to tune the screen area-to-distance constant ratio (55cm away is 0.28 percent cover)

    // public static double PICKUP_TA = 0.0; // Probably unnecessary
    // TODO If these are part of robot, talk to Dirk about changing these values to ours
    public static double COAST_MAX_DIST = 26.0;
    public static double COAST_POWER = 0.25;
    public static long COAST_MS = 450;
    public static long TARGET_LOSS_GRACE_MS = 250; // Prevents flickering when target is lost briefly
    public static long PICKUP_DWELL_MS = 600;
    public static double INTAKE_POWER = 1.0;

    private static final String MOTOR_LF = "fl";
    private static final String MOTOR_RF = "fr";
    private static final String MOTOR_LB = "bl";
    private static final String MOTOR_RB = "br";
    private static final String INTAKE = "intake";
    private static final double LIMELIGHT_HEIGHT = 9.0;
    private static final double POLLEN_RADIUS = 1.4;
    private static final double NECTAR_RADIUS = 1.8;

    private enum State {
        SEARCHING,
        CHASING,
        COASTING,
        PICKUP
    }

    private Limelight3A limelight;
    private GoBildaPinpointDriver pinpoint;

    private State state = State.SEARCHING;

    private final ElapsedTime lastSeenTimer = new ElapsedTime();
    private final ElapsedTime pickupTimer = new ElapsedTime();
    private final ElapsedTime lockAge = new ElapsedTime();

    private double lastSeenDist = Double.MAX_VALUE;
    private Double lockTx = null;
    private Double lockTy = null;

    private boolean rightBumperPrev = false;
    private boolean autoChaseActive = false;
    private void clearLock() {
        lockTx = null;
        lockTy = null;
    }
    private void dropStaleLock() {
        if (lockTx != null && lockAge.milliseconds() > LOCK_LOST_MS) {
            clearLock();
        }
    }
    private LLResultTypes.DetectorResult findTarget() {
        LLResult result = limelight.getLatestResult();

        if (result == null || result.getStaleness() > MAX_STALENESS_MS) {
            dropStaleLock();
            return null;
        }

        List<LLResultTypes.DetectorResult> detections = result.getDetectorResults();
        if (detections == null || detections.isEmpty()) {
            dropStaleLock();
            return null;
        }

        LLResultTypes.DetectorResult closest = null;
        LLResultTypes.DetectorResult lockMatch = null;
        double bestLockJump = Double.MAX_VALUE;

        for (LLResultTypes.DetectorResult detection : detections) {
            if (!allowedClasses.contains(detection.getClassId())) continue;
            if (detection.getConfidence() < MIN_CONF) continue;

            if (closest == null || detection.getTargetArea() > closest.getTargetArea()) {
                closest = detection;
            }

            if (lockTx != null) {
                double jump = Math.hypot(detection.getTargetXDegrees() - lockTx, detection.getTargetYDegrees() - lockTy);
                if (jump < bestLockJump) {
                    bestLockJump = jump;
                    lockMatch = detection;
                }
            }
        }

        if (closest == null) {
            dropStaleLock();
            return null;
        }

        LLResultTypes.DetectorResult chosen = (lockMatch != null && bestLockJump <= LOCK_GATE_DEG) ? lockMatch : closest;

        lockTx = chosen.getTargetXDegrees();
        lockTy = chosen.getTargetYDegrees();
        lockAge.reset();

        return chosen;
    }
    // Calibrated from TA_Distance_Constant_Calibration (Pollen, 3D distance in inches)
    private static final double POLLEN_TA_K = 36.44;
    // Scale Nectar K by diameter ratio (1.8 / 1.4 = 1.286) until calibrated on-field:
    private static final double NECTAR_TA_K = POLLEN_TA_K * (1.8 / 1.4);

    public Pose findResult(Pose current) {
        LLResult result = limelight.getLatestResult();
        if (result == null || result.getStaleness() > MAX_STALENESS_MS) return null;

        List<LLResultTypes.DetectorResult> balls =
                new java.util.ArrayList<>(result.getDetectorResults());
        balls.sort((a, b) -> Double.compare(b.getTargetArea(), a.getTargetArea()));

        for (LLResultTypes.DetectorResult ball : balls) {
            if (!allowedClasses.contains(ball.getClassId())) continue;
            if (ball.getConfidence() < MIN_CONF) continue;

            double dist = getTyDist(ball);
            if (dist == Double.MAX_VALUE) continue;

            double tx = Math.toRadians(ball.getTargetXDegrees());
            double bearing = tx - Math.asin(CAM_FORWARD * Math.sin(tx) / dist);
            double angle = current.heading() - bearing;
            Pose spot = new Pose(current.x() + dist * Math.cos(angle),
                    current.y() + dist * Math.sin(angle), 0);
            try {
                Path path = findValidPath(current, spot);

                Point end = new Point(spot.x(), spot.y());
                double heading = path.get(1.0).heading();
                double margin = 3;   // inches of extra clearance on each side
                double len = CheckPathValidity.ROBOT_LENGTH + 2 * margin;
                double wid = CheckPathValidity.ROBOT_WIDTH + 2 * margin;
                if (CheckPathValidity.isColliding(end, heading, len, wid, CheckPathValidity.HIVE_LEFT_LINE)
                        || CheckPathValidity.isColliding(end, heading, len, wid, CheckPathValidity.HIVE_RIGHT_LINE)) {
                    continue;   // too close to a hive, try the next ball
                }
                return spot;
            } catch (NoSuchElementException e) {
                // unreachable, try the next ball
            }
        }
        return null;
    }
    /*
    public Pose findResult(Pose current) {
        HiveVision vision = new HiveVision();
        LLResultTypes.DetectorResult target = findTarget();
        Pose targetPose = null;
        if (target != null) {
            double tx = target.getTargetXDegrees();
            // double ty = target.getTargetYDegrees(); // Remove after testing since it makes sense that it is not needed for yaw turn
            double ta = target.getTargetArea();
            double estimatedDist = getTyDist(target);
            if (estimatedDist == Double.MAX_VALUE) return null;

            lastSeenTimer.reset();
            lastSeenDist = estimatedDist;

            double turn = Range.clip(tx * TURN_KP, -MAX_TURN, MAX_TURN);
            if (Math.abs(turn) < MIN_TURN) {
                turn = Math.copySign(MIN_TURN, tx);
            }

            double fwd = CHASE_FWD_POWER;

            state = State.CHASING;
            vision.setIntake(INTAKE_POWER);
            // drive(fwd, 0, turn);
            double xDistance = estimatedDist * Math.cos(current.heading() - tx * Math.PI / 180);
            double yDistance = estimatedDist * Math.sin(current.heading() - tx * Math.PI / 180);
            targetPose = new Pose(current.x() + xDistance, current.y() + yDistance, 0);
            telemetry.addData("data", "ed=%+.4f tx=%.4f heading=%.4f", estimatedDist, tx, current.heading());
            telemetry.addData("estimated positions", "x=%+.4f y=%.4f", xDistance, yDistance);
            telemetry.addData("target place estimation", "x=%+.4f y=%.4f", targetPose.x(), targetPose.y());
            telemetry.addData("ball", "tx=%+.1f dist≈%.1f", tx, estimatedDist);

        }
        return targetPose;
    }*/
    public Path findValidPath(Pose start, Pose end) {
        Path movingPath = null;
        Path initial = Paths.line(start, end).tangent();
        if(CheckPathValidity.isPathValid(initial)) {
            System.out.println("trying linear");
            movingPath = initial;
        } else {
            Tile botTile = Tile.getTile(start.x(), start.y());
            Tile targetTile = Tile.getTile(end.x(), end.y());
            System.out.println((targetTile.tileX - botTile.tileX) + ", " + (targetTile.tileY - botTile.tileY));
            // try x-y
            System.out.println("linear failed, trying x-y");
            System.out.println((targetTile.tileX * 24 + 12));
            System.out.println((botTile.tileY * 24 + 12));
            Pose inter = new Pose((targetTile.tileX * 24 + 12), (botTile.tileY * 24 + 12), 0);
            Path xy = Paths.curve(start, inter, inter, inter, inter, end).tangent();
            if(CheckPathValidity.isPathValid(xy)) {
                movingPath = xy;
            } else {
                // try y-x
                System.out.println("x-y failed, trying y-x");
                Pose inter2 = new Pose((botTile.tileX * 24 + 12), (targetTile.tileY * 24 + 12), 0);
                Path yx = Paths.curve(start, inter2, inter2, inter2, inter2, end).tangent();
                if(CheckPathValidity.isPathValid(yx)) {
                    System.out.println("y-x from " + start + " to " + end.x() + ", " + end.y()
                            + " heading at middle " + yx.get(0.5).heading());
                    movingPath = yx;
                } else {
                    System.out.println("y-x failed, trying y drop");
                    // movingPath = Paths.line(start, preStart).constant(Math.PI/2);
                    Pose inter3 = new Pose((botTile.tileX * 24 + 12), (botTile.tileY - 1) * 24 + 12, 0);
                    Pose inter4 = new Pose((targetTile.tileX * 24 + 12), (botTile.tileY - 1) * 24 + 12, 0);
                    Path below = Paths.curve(start, inter3, inter3, inter3, inter3, inter4, inter4, inter4, inter4, end).tangent();
                    if(CheckPathValidity.isPathValid(below)) {
                        movingPath = below;
                    } else {
                        System.out.println("y drop failed, trying y raise");
                        Pose inter5 = new Pose((botTile.tileX * 24 + 12), (botTile.tileY + 1) * 24 + 12, 0);
                        Pose inter6 = new Pose((targetTile.tileX * 24 + 12), (botTile.tileY + 1) * 24 + 12, 0);
                        Path above = Paths.curve(start, inter5, inter5, inter5, inter5, inter6, inter6, inter6, inter6, end).tangent();
                        if(CheckPathValidity.isPathValid(above)) {
                            movingPath = above;
                        } else {
                            // do nothing, how did it fail :(
                            System.out.println("y raise failed, no path found");
                            throw new NoSuchElementException("path not found");
                        }
                    }
                }
            }
        }
        return movingPath;
    }
    /*public double getTyDist(LLResultTypes.DetectorResult result) {
        return (LIMELIGHT_HEIGHT - POLLEN_RADIUS) / Math.tan(Math.toRadians(result.getTargetYDegrees()));
        // return (LIMELIGHT_HEIGHT - POLLEN_RADIUS) / Math.tan(Math.toRadians(result.getTargetYDegrees())) / Math.cos(Math.toRadians(result.getTargetXDegrees()));
    }*/
    /*
    public double getTyDist(LLResultTypes.DetectorResult target) {
        double tyDeg = target.getTargetYDegrees();
        double txDeg = target.getTargetXDegrees();

        if (tyDeg >= 0) return Double.MAX_VALUE;

        double tyRad = Math.toRadians(-tyDeg);
        double txRad = Math.toRadians(txDeg);

        // 1. Raw trigonometric ground distance
        double rawDist = (LIMELIGHT_HEIGHT - POLLEN_RADIUS) / Math.tan(tyRad) / Math.cos(txRad);

        // 2. Base quadratic correction factor for mid-to-far range
        double correctionFactor = 1.35 - (0.006 * rawDist) + (0.000035 * rawDist * rawDist);

        // 3. Close-range linear correction for sub-30 inches
        if (rawDist < 23.49) {
            // Adds incremental linear scaling as distance drops from 30 down toward 22 inches
            double closeRangeBoost = 0.023 * (23.49 - rawDist);
            correctionFactor -= closeRangeBoost;
        }

        return rawDist * correctionFactor;
    }*/
    public double getTyDist(LLResultTypes.DetectorResult target) {
        double ty = target.getTargetYDegrees();
        if (ty >= 0) return Double.MAX_VALUE;
        double txRad = Math.toRadians(target.getTargetXDegrees());

        if (ty >= CLOSE_TY) {
            double depth = 7.6 / Math.tan(Math.toRadians(-ty));
            return Math.hypot(depth + CAM_FORWARD, depth * Math.tan(txRad));
        }

        for (int i = 1; i < CLOSE.length; i++) {
            if (ty >= CLOSE[i][0]) {
                double[] a = CLOSE[i - 1], b = CLOSE[i];
                return a[1] + (ty - a[0]) / (b[0] - a[0]) * (b[1] - a[1]);
            }
        }
        return CLOSE[CLOSE.length - 1][1];
    }
    private static final double CAM_FORWARD = 7.0;
    private static final double CLOSE_TY = -17.83;

    // {ty, distance from robot center}, TY descending
    private static final double[][] CLOSE = {
            {-17.83, 30.60}, {-18.27, 29.10}, {-18.76, 27.66}, {-19.33, 26.17},
            {-19.97, 24.72}, {-20.73, 23.25}
    };
    @Override
    public void runOpMode() {
        limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
        limelight.pipelineSwitch(PIPELINE_INDEX);
        limelight.setPollRateHz(100);
        limelight.start();
        allowedClasses = setOf(CLASS_YELLOW, CLASS_RED, CLASS_BLUE);

        Follower follower = Constants.create(hardwareMap);
        Pose preStart = new Pose(72, 24, Math.PI / 2);
        Pose start = new Pose(0, 0, Math.PI / 6);
        Pose end = new Pose(24, 61, 0);
        Pose c1 = new Pose(132, 12, 0);
        Pose c2 = new Pose(12, 132, 0);
        follower.setPose(preStart);
        Path path = Paths.line(preStart, start).constant(start);
        /*
        PrintWriter csvWriter = null;
        try {
            csvWriter = new PrintWriter(new FileWriter("CalibrationInfo.csv", false));
            csvWriter.println("CoolCounter,RobotX,RobotY,TX,TY,MeasuredTyDist,MeasuredTaDist");
            csvWriter.flush();
        } catch (IOException e) {
            e.printStackTrace();
        }*/
        PrintWriter lerpWriter = null;
        try {
            lerpWriter = new PrintWriter(new FileWriter("InterpolationInfo.csv", false));
            lerpWriter.println("CoolCounter,RobotX,RobotY,TY");
            lerpWriter.flush();
        } catch (IOException e) {
            e.printStackTrace();
        }
        boolean looking = false;
        Pose lookPose = null;
        ElapsedTime ignore = new ElapsedTime();
        telemetry.addData("Status", "ready");
        telemetry.update();
        waitForStart();
        ElapsedTime still = new ElapsedTime();
        follower.follow(path);
        int coolCounter = 0;
        Path movingPath = Paths.curve(start, c1, c2, end).tangent();
        Path badPath1 = Paths.curve(start, new Pose(50, 100, 0), end).tangent();
        Path badPath2 = Paths.curve(start, new Pose(100, 50, 0), end).tangent();
        // Path movingPath = Paths.line(trueStart, end2).tangent();
        movingPath = findValidPath(start, end);
        movingPath = Paths.line(start, end).linear(start, end);
        boolean currentButtonStateA = false;
        boolean previousButtonStateA = false;
        boolean wasPressedA = false;
        Pose targetPose = null;
        Pose lastPose = follower.pose();
        while (opModeIsActive()) {
            currentButtonStateA = gamepad1.a;
            follower.update();
            Pose currentPose = follower.pose();
            wasPressedA = currentButtonStateA && !previousButtonStateA;
            double pos = (double) (Math.min(coolCounter, 1000) - 400) / 600;
            Point p = new Point(0,0);
            if(coolCounter > 400) {
                double turned = Math.IEEEremainder(currentPose.heading() - lastPose.heading(), 2 * Math.PI);
                double moved = Math.hypot(currentPose.x() - lastPose.x(), currentPose.y() - lastPose.y());
                if (follower.isBusy() || Math.abs(turned) > 0.005 || moved > 0.1) still.reset();
                lastPose = currentPose;
                telemetry.addData("ignorems", ignore.milliseconds());
                if (!follower.isBusy()) {
                    if (looking) {
                        follower.hold(lookPose);                 // stopped, waiting for a fresh frame
                        if (still.milliseconds() > 500) {
                            Pose found = findResult(currentPose);
                            if (found != null) {
                                movingPath = findValidPath(currentPose, found);
                                follower.follow(movingPath);
                            } else {
                                ignore.reset();                  // nothing legal, keep turning past it
                            }
                            looking = false;
                        }
                    } else if (ignore.milliseconds() > 1500 && findTarget() != null) {
                        looking = true;                          // saw something, stop here
                        lookPose = currentPose;
                    } else {
                        follower.hold(new Pose(currentPose.x(), currentPose.y(), currentPose.heading() + 0.05));
                    }
                }
                //follower.hold(new Pose(currentPose.x(), currentPose.y(), 3 * Math.PI/4 - (Math.PI/2000 * (coolCounter - 400))));
                //follower.hold(new Pose(currentPose.x(), currentPose.y() + 1, Math.PI / 2));
                p.x = movingPath.get(pos).x();
                p.y = movingPath.get(pos).y();
                /*if(target != null) {
                    if(24 < findTarget().getTargetXDegrees() && findTarget().getTargetXDegrees() < 25)   System.out.printf("Right:   area=%.17f, tx=%.16f, dist=%.20f\n", target.getTargetArea(), target.getTargetXDegrees(), new HiveVision().distanceFromTa(target.getTargetArea()));
                    if(-1 < findTarget().getTargetXDegrees() && findTarget().getTargetXDegrees() < 1)    System.out.printf("Center: area=%.17f, tx=%.16f, dist=%.20f\n", target.getTargetArea(), target.getTargetXDegrees(), new HiveVision().distanceFromTa(target.getTargetArea()));
                    if(-25 < findTarget().getTargetXDegrees() && findTarget().getTargetXDegrees() < -24) System.out.printf("Left:  area=%.17f, tx=%.16f, dist=%.20f\n", target.getTargetArea(), target.getTargetXDegrees(), new HiveVision().distanceFromTa(target.getTargetArea()));
                }*/
                /*
                if(target != null && csvWriter != null) {
                    telemetry.addData("tydist", getTyDist(target));
                    telemetry.addData("gdist", distanceFromDetection(target));
                    csvWriter.printf("%d,%.15f,%.15f,%.15f,%.15f,%.15f,%.15f\n",
                            coolCounter,
                            currentPose.x(),
                            currentPose.y(),
                            target.getTargetXDegrees(),
                            target.getTargetYDegrees(),
                            getTyDist(target),
                            distanceFromDetection(target)
                    );
                    csvWriter.flush();
                }*/
                /*
                if (target != null && lerpWriter != null) {
                    lerpWriter.printf("%d,%.15f,%.15f,%.15f\n",
                            coolCounter,
                            currentPose.x(),
                            currentPose.y(),
                            target.getTargetYDegrees()
                    );
                    lerpWriter.flush();

                }*/
                /*if(target != null) {
                    telemetry.addData("error", getTyDist(target) / Math.hypot(84 - currentPose.x(), 144 - currentPose.y()));
                }*/
            }

            coolCounter++;
            previousButtonStateA = currentButtonStateA;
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