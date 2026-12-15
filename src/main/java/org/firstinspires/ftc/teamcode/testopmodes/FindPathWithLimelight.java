package org.firstinspires.ftc.teamcode.testopmodes;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.autonomous.tuning.Constants;

import java.util.Arrays;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
class Tile {
    public int tileX;
    public int tileY;
    public Tile(int tileX, int tileY) {
        this.tileX = tileX;
        this.tileY = tileY;
    }
    public static Tile getTile(double ptX, double ptY) {
        int x = Math.min((int)(ptX / 24), 5);
        int y = Math.min((int)(ptY / 24), 5);
        return new Tile(x, y);
    }
}
@Autonomous(name = "FindPathNew")
public class FindPathWithLimelight extends LinearOpMode {


    private static Set<Integer> setOf(Integer... ids) {
        return new HashSet<>(Arrays.asList(ids));
    }
    // NOTE: THESE INSTANCE VARS COPIED FROM HiveVision.java!!!
    public static final String LIMELIGHT_NAME = "limelight";
    public static int PIPELINE_INDEX = 0;

    private static final int CLASS_YELLOW = 0;
    private static final int CLASS_RED = 1;
    private static final int CLASS_BLUE = 2;

    private Set<Integer> allowedClasses =
            new HashSet<>(Arrays.asList(CLASS_YELLOW));

    public static double MIN_CONF = 0.05;
    private static final long MAX_STALENESS_MS = 500; // Changed from microseconds because us was the incorrect unit & tuned value

    public static double LOCK_GATE_DEG = 12.0;
    public static long LOCK_LOST_MS = 300;

    private Limelight3A limelight;
    private final ElapsedTime lockAge = new ElapsedTime();

    private Double lockTx = null;
    private Double lockTy = null;

    private Pose lookPose = null;
    private Pose lastPose = null;
    private boolean looking = false;
    private final ElapsedTime ignore = new ElapsedTime();
    public void resetIgnoreTimer() { ignore.reset(); }
    private final ElapsedTime still = new ElapsedTime();
    private Path cachedFindResultPath = null;
    public FindPathWithLimelight() {} // For FTC Java
    public FindPathWithLimelight(Limelight3A limelight, org.firstinspires.ftc.robotcore.external.Telemetry telemetry) { // For me
        this.limelight = limelight;
        this.telemetry = telemetry;
        this.ignore.reset();
        this.still.reset();
    }
    private void clearLock() {
        lockTx = null;
        lockTy = null;
    }
    private void dropStaleLock() {
        if (lockTx != null && lockAge.milliseconds() > LOCK_LOST_MS) {
            clearLock();
        }
    }
    private static final double INTAKE_REACH = 4.25; // if these 3 vars are changed in testing, also change it in the sim config
    private static final double ROBOT_WIDTH = 14.5;
    private static final double ROBOT_LENGTH = 14.5;
    public static double CAPTURE_OFFSET_IN = ROBOT_LENGTH / 2;
    public static double NEARBY_RADIUS_IN = 12.0;
    public static final double POLLEN_RADIUS_IN = 1.4;
    public static final double NECTAR_RADIUS_IN = 1.8;

    private static String className(int classId) {
        return switch (classId) {
            case CLASS_YELLOW -> "yellow";
            case CLASS_RED -> "red";
            case CLASS_BLUE -> "blue";
            default -> "class " + classId;
        };
    }
    public static class NearbyBall {
        public final String type;
        public final double x; // inches right of target (+ = right)
        public final double y; // inches beyond target (+ = farther forward)

        public NearbyBall(String type, double x, double y) {
            this.type = type;
            this.x = x;
            this.y = y;
        }
    }
    public static double SAME_BALL_IN = 4.0;  // sightings this close are one ball
    public static long MEMORY_MS = 30000;

    private static class SeenBall {
        double x, y, radius;
        String type;
        long seenAt;
    }
    private final List<SeenBall> invalidMemory = new java.util.ArrayList<>();
    public boolean isLooking() {
        return looking;
    }

    // call only while the robot is stopped, so the pose matches the frame
    private void rememberInvalid(Pose current, List<LLResultTypes.DetectorResult> detections) {
        long now = System.currentTimeMillis();
        invalidMemory.removeIf(b -> now - b.seenAt > MEMORY_MS);

        for (LLResultTypes.DetectorResult d : detections) {
            if (allowedClasses.contains(d.getClassId())) continue;
            if (d.getConfidence() < MIN_CONF) continue;

            double[] reading = getTyDist(d);
            if (reading == null) continue;

            SeenBall seen = new SeenBall();
            double angle = current.heading() - reading[1];
            seen.x = current.x() + reading[0] * Math.cos(angle);
            seen.y = current.y() + reading[0] * Math.sin(angle);
            seen.radius = d.getClassId() == CLASS_YELLOW ? POLLEN_RADIUS_IN : NECTAR_RADIUS_IN;
            seen.type = className(d.getClassId());
            seen.seenAt = now;

            // replace the older sighting of this ball
            invalidMemory.removeIf(b -> b.type.equals(seen.type)
                    && Math.hypot(b.x - seen.x, b.y - seen.y) < SAME_BALL_IN);
            invalidMemory.add(seen);
        }
    }

    private boolean pathHitsInvalid(Path path) {
        for (SeenBall ball : invalidMemory) {
            double halfWidth = ROBOT_WIDTH / 2 + ball.radius;
            double front = ROBOT_LENGTH / 2 + INTAKE_REACH + ball.radius;
            double back = ROBOT_LENGTH / 2 + ball.radius;

            // check the robot's footprint along the path, including the end
            for (int i = 0; i <= 20; i++) {
                Pose p = path.get(i / 20.0);
                double dx = ball.x - p.x();
                double dy = ball.y - p.y();
                double ahead = dx * Math.cos(p.heading()) + dy * Math.sin(p.heading());
                double side = -dx * Math.sin(p.heading()) + dy * Math.cos(p.heading());

                if (Math.abs(side) <= halfWidth && ahead <= front && ahead >= -back) {
                    System.out.printf("Blocked by %s at (%.0f, %.0f)%n", ball.type, ball.x, ball.y);
                    return true;
                }
            }
        }
        return false;
    }
    private void printNearbyBalls(List<LLResultTypes.DetectorResult> detections,
                                  LLResultTypes.DetectorResult target) {
        List<NearbyBall> nearbyBalls = new java.util.ArrayList<>();

        double[] targetReading = getTyDist(target);
        if (targetReading == null) {
            System.out.println("Target " + className(target.getClassId())
                    + ": no distance (ty >= 0)");
            return; // empty list
        }

        double targetFwd = targetReading[0] * Math.cos(targetReading[1]);
        double targetRight = targetReading[0] * Math.sin(targetReading[1]);

        StringBuilder nearby = new StringBuilder();
        int noDistance = 0;

        for (LLResultTypes.DetectorResult ball : detections) {
            if (ball == target) continue;
            if (ball.getConfidence() < MIN_CONF) continue;

            double[] reading = getTyDist(ball);
            if (reading == null) {
                noDistance++;
                continue;
            }

            double x = reading[0] * Math.sin(reading[1]) - targetRight;
            double y = reading[0] * Math.cos(reading[1]) - targetFwd;
            double gap = Math.hypot(x, y);
            if (gap > NEARBY_RADIUS_IN) continue;

            String type = className(ball.getClassId());
            nearbyBalls.add(new NearbyBall(type, x, y));

            nearby.append(String.format(
                    "%n  #%d %s: %.1f in from target (x %+.1f, y %+.1f), %.1f in from robot",
                    nearbyBalls.size(), type, gap, x, y, reading[0]));
        }

        System.out.println(String.format(
                "Target N: %s, %.1f in from robot | %d ball(s) within %.1f in | %d without distance",
                className(target.getClassId()), targetReading[0],
                nearbyBalls.size(), NEARBY_RADIUS_IN, noDistance) + nearby);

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

        printNearbyBalls(detections, chosen);
        return chosen;
    }

    public Pose findResult(Pose current) {
        System.out.println("findResult called");
        LLResult result = limelight.getLatestResult();
        if (result == null || result.getStaleness() > MAX_STALENESS_MS) return null;

        List<LLResultTypes.DetectorResult> balls =
                new java.util.ArrayList<>(result.getDetectorResults());
        balls.sort((a, b) -> Double.compare(b.getTargetArea(), a.getTargetArea()));
        rememberInvalid(current, balls);
        for (LLResultTypes.DetectorResult ball : balls) {
            if (!allowedClasses.contains(ball.getClassId())) continue;
            if (ball.getConfidence() < MIN_CONF) continue;

            double[] reading = getTyDist(ball);
            if (reading == null) continue;

            double dist = reading[0];
            double angle = current.heading() - reading[1];
            Pose target = new Pose(current.x() + dist * Math.cos(angle),
                    current.y() + dist * Math.sin(angle), 0);
            // check various ending angles and see which one works
            double bearing = Math.atan2(target.y() - current.y(), target.x() - current.x());
            Pose end = null;
            Path path = null;
            for (int k = 0; k < 13 && path == null; k++) {
                int step = (k + 1) / 2;
                double offset = Math.toRadians(15) * step * (k % 2 == 1 ? 1 : -1);
                double approach = bearing + offset;
                Pose candEnd = new Pose(target.x() - CAPTURE_OFFSET_IN * Math.cos(approach),
                        target.y() - CAPTURE_OFFSET_IN * Math.sin(approach), 0);
                Path candPath = findValidPath(current, candEnd);
                if (candPath == null) continue;

                // standard intake check
                Pose last = candPath.get(1.0);
                double dx = target.x() - last.x();
                double dy = target.y() - last.y();
                double ahead = dx * Math.cos(last.heading()) + dy * Math.sin(last.heading());
                double side = -dx * Math.sin(last.heading()) + dy * Math.cos(last.heading());
                if (ahead < 0 || Math.abs(side) > ROBOT_WIDTH / 2 - 2.5) {
                    System.out.printf("findResult: intake check failed (approach %.0f deg, arrives %.0f deg, ahead %.1f, side %.1f)%n",
                            Math.toDegrees(approach), Math.toDegrees(last.heading()), ahead, side);
                    continue;
                }
                end = candEnd;
                path = candPath;
            }
            if (path == null) continue;

            for (SeenBall memory : invalidMemory) {
                System.out.println(memory.type + " at " + memory.x + ", " + memory.y);
            }
            if (pathHitsInvalid(path)) {
                System.out.println("findResult: path hit invalid");
                continue;
            }
            System.out.println("ACCEPTED " + end.x() + ", " + end.y());
            cachedFindResultPath = path;
            return end;
        }
        System.out.println("findResult: no usable target");
        return null;
    }
    // In FindPathWithLimelight.java
    private boolean isClearForPark(Path path) {
        return CheckPathValidity.isPathValid(path);
    }

    public Path findParkPath(Pose start, Pose end) {
        Path initial = Paths.line(start, end).tangent();
        if (isClearForPark(initial)) return initial;

        Tile botTile = Tile.getTile(start.x(), start.y());
        Tile targetTile = Tile.getTile(end.x(), end.y());

        Pose inter = new Pose((targetTile.tileX * 24 + 12), (botTile.tileY * 24 + 12), 0);
        Path xy = Paths.curve(start, inter, inter, inter, inter, end).tangent();
        if (isClearForPark(xy)) return xy;

        Pose inter2 = new Pose((botTile.tileX * 24 + 12), (targetTile.tileY * 24 + 12), 0);
        Path yx = Paths.curve(start, inter2, inter2, inter2, inter2, end).tangent();
        if (isClearForPark(yx)) return yx;

        Pose inter3 = new Pose((botTile.tileX * 24 + 12), (botTile.tileY - 1) * 24 + 12, 0);
        Pose inter4 = new Pose((targetTile.tileX * 24 + 12), (botTile.tileY - 1) * 24 + 12, 0);
        Path below = Paths.curve(start, inter3, inter3, inter3, inter3, inter4, inter4, inter4, inter4, end).tangent();
        if (isClearForPark(below)) return below;

        Pose inter5 = new Pose((botTile.tileX * 24 + 12), (botTile.tileY + 1) * 24 + 12, 0);
        Pose inter6 = new Pose((targetTile.tileX * 24 + 12), (botTile.tileY + 1) * 24 + 12, 0);
        Path above = Paths.curve(start, inter5, inter5, inter5, inter5, inter6, inter6, inter6, inter6, end).tangent();
        if (isClearForPark(above)) return above;

        Pose inter7 = new Pose((botTile.tileX - 1) * 24 + 12, (botTile.tileY) * 24 + 12, 0);
        Pose inter8 = new Pose((botTile.tileX - 1) * 24 + 12, (targetTile.tileY) * 24 + 12, 0);
        Path left = Paths.curve(start, inter7, inter7, inter7, inter7, inter8, inter8, inter8, inter8, end).tangent();
        if (isClearForPark(left)) return left;

        Pose inter9 = new Pose((botTile.tileX + 1) * 24 + 12, (botTile.tileY) * 24 + 12, 0);
        Pose inter10 = new Pose((botTile.tileX + 1) * 24 + 12, (targetTile.tileY) * 24 + 12, 0);
        Path right = Paths.curve(start, inter9, inter9, inter9, inter9, inter10, inter10, inter10, inter10, end).tangent();
        if (isClearForPark(right)) return right;

        return null;
    }
    private boolean isClear(Path path) {
        return CheckPathValidity.isPathValid(path) && !pathHitsInvalid(path);
    }
    public Path findValidPath(Pose start, Pose end) {
        // INITIAL PATH
        Path initial = Paths.line(start, end).tangent();
        if (isClear(initial)) {
            System.out.println("trying linear");
            return initial;
        }
        // calculate tile positions
        Tile botTile = Tile.getTile(start.x(), start.y());
        Tile targetTile = Tile.getTile(end.x(), end.y());
        System.out.println((targetTile.tileX - botTile.tileX) + ", " + (targetTile.tileY - botTile.tileY));

        // RUN-RISE
        System.out.println("linear failed, trying x-y");
        System.out.println((targetTile.tileX * 24 + 12));
        System.out.println((botTile.tileY * 24 + 12));
        Pose inter = new Pose((targetTile.tileX * 24 + 12), (botTile.tileY * 24 + 12), 0);
        Path xy = Paths.curve(start, inter, inter, inter, inter, end).tangent();
        if (isClear(xy)) {
            return xy;
        }

        // RISE-RUN
        System.out.println("x-y failed, trying y-x");
        Pose inter2 = new Pose((botTile.tileX * 24 + 12), (targetTile.tileY * 24 + 12), 0);
        Path yx = Paths.curve(start, inter2, inter2, inter2, inter2, end).tangent();
        if (isClear(yx)) {
            System.out.println("y-x from " + start + " to " + end.x() + ", " + end.y()
                    + " heading at middle " + yx.get(0.5).heading());
            return yx;
        }

        // Y DROP 1 TILE
        System.out.println("y-x failed, trying y drop");
        Pose inter3 = new Pose((botTile.tileX * 24 + 12), (botTile.tileY - 1) * 24 + 12, 0);
        Pose inter4 = new Pose((targetTile.tileX * 24 + 12), (botTile.tileY - 1) * 24 + 12, 0);
        Path below = Paths.curve(start, inter3, inter3, inter3, inter3, inter4, inter4, inter4, inter4, end).tangent();
        if (isClear(below)) {
            return below;
        }

        // Y RISE 1 TILE
        System.out.println("y drop failed, trying y raise");
        Pose inter5 = new Pose((botTile.tileX * 24 + 12), (botTile.tileY + 1) * 24 + 12, 0);
        Pose inter6 = new Pose((targetTile.tileX * 24 + 12), (botTile.tileY + 1) * 24 + 12, 0);
        Path above = Paths.curve(start, inter5, inter5, inter5, inter5, inter6, inter6, inter6, inter6, end).tangent();
        if (isClear(above)) {
            return above;
        }

        // X LEFT 1 TILE
        System.out.println("y raise failed, trying x left"); // only if both ball and bot are aligned with the hive
        Pose inter7 = new Pose((botTile.tileX - 1) * 24 + 12, (botTile.tileY) * 24 + 12, 0);
        Pose inter8 = new Pose((botTile.tileX - 1) * 24 + 12, (targetTile.tileY) * 24 + 12, 0);
        Path left = Paths.curve(start, inter7, inter7, inter7, inter7, inter8, inter8, inter8, inter8, end).tangent();
        if (isClear(left)) {
            return left;
        }

        // X RIGHT 1 TILE
        System.out.println("x left failed, trying x right");
        Pose inter9 = new Pose((botTile.tileX + 1) * 24 + 12, (botTile.tileY) * 24 + 12, 0);
        Pose inter10 = new Pose((botTile.tileX + 1) * 24 + 12, (targetTile.tileY) * 24 + 12, 0);
        Path right = Paths.curve(start, inter9, inter9, inter9, inter9, inter10, inter10, inter10, inter10, end).tangent();
        if (isClear(right)) {
            return right;
        }

        // FAILED
        System.out.println("x right failed, no path found");
        return null;
    }
    public Path chase(Follower follower, Pose currentPose) {
        if (lastPose == null) lastPose = currentPose;
        double turned = Math.IEEEremainder(currentPose.heading() - lastPose.heading(), 2 * Math.PI);
        double moved = Math.hypot(currentPose.x() - lastPose.x(), currentPose.y() - lastPose.y());
        if (follower.isBusy() || Math.abs(turned) > 0.005 || moved > 0.1) still.reset();
        lastPose = currentPose;
        Path movingPath = null;
        if (!follower.isBusy()) {
            if (looking) {
                follower.hold(lookPose);                 // stopped, waiting for a fresh frame
                if (still.milliseconds() > 500) {
                    System.out.println("CHASE: settled, calling findResult");
                    Pose found = findResult(currentPose);
                    if (found != null) {
                        movingPath = cachedFindResultPath;
                        if (movingPath != null) {
                            if (FindPathBallCount.isOnTheirSide(movingPath)) {
                                System.out.println("CHASE: path crosses onto their side, ignoring target");
                                movingPath = null;
                                ignore.reset();
                            } else {
                                follower.follow(movingPath);
                            }
                        }
                    } else {
                        ignore.reset();                  // nothing legal, keep turning past it
                    }
                    looking = false;
                }
            } else if (ignore.milliseconds() > 1500 && findTarget() != null) {
                looking = true;                          // saw something, stop here
                System.out.println("CHASE: stopping to look");
                lookPose = currentPose;
            } else {
                follower.hold(new Pose(currentPose.x(), currentPose.y(), currentPose.heading() + 0.15));
            }
        }
        return movingPath;
    }
    private static final double CAM_FORWARD = 6.0;   // inches ahead of center
    private static final double CAM_LEFT = 6.0;      // inches left of center

    // returns {distance from robot center, bearing in radians (+ = right)}, or null
    public double[] getTyDist(LLResultTypes.DetectorResult target) {
        double ty = target.getTargetYDegrees();
        if (ty >= 0) return null;

        double depth = 12.6 / Math.tan(Math.toRadians(-ty));
        double forward = depth + CAM_FORWARD;
        double right = depth * Math.tan(Math.toRadians(target.getTargetXDegrees())) - CAM_LEFT;

        return new double[]{Math.hypot(forward, right), Math.atan2(right, forward)};
    }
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
        follower.setPose(preStart);
        Path path = Paths.line(preStart, start).constant(start);
        telemetry.addData("Status", "ready");
        telemetry.update();
        waitForStart();
        follower.follow(path);
        int coolCounter = 0;
        while (opModeIsActive()) {
            follower.update();
            Pose currentPose = follower.pose();
            Point p = new Point(0,0);
            if(coolCounter > 400) {
                chase(follower, currentPose);
                p.x = follower.pose().x();
                p.y = follower.pose().y();
            }

            coolCounter++;

            telemetry.addData("ignorems", ignore.milliseconds());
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