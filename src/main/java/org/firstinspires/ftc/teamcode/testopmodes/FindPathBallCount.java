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
        private static final double SCAN_RADIUS_IN = 14.0 * Math.tan(Math.toRadians(69.0));
        private static final double FIELD_MARGIN_IN = 10.0;

        private Path findRadialScanPath(FindPathWithLimelight finder, Pose currentPose) {
            // Order: 0, +15, -15, +30, -30, ... up to 180 deg
            for (int k = 0; k <= 24; k++) {
                int step = (k + 1) / 2;
                double sign = (k % 2 == 1) ? 1.0 : -1.0;
                double angle = currentPose.heading() + sign * Math.toRadians(15.0 * step);

                double cx = currentPose.x() + SCAN_RADIUS_IN * Math.cos(angle);
                double cy = currentPose.y() + SCAN_RADIUS_IN * Math.sin(angle);

                if (cx < FIELD_MARGIN_IN || cx > 144.0 - FIELD_MARGIN_IN
                        || cy < FIELD_MARGIN_IN || cy > 144.0 - FIELD_MARGIN_IN) {
                    continue;
                }

                // Face inward or keep current heading on arrival
                Pose candPose = new Pose(cx, cy, angle + Math.PI);
                Path candPath = finder.findValidPath(currentPose, candPose);
                if (candPath != null && !isOnTheirSide(candPath)) {
                    return candPath.constant(candPose);
                }
            }
            return null;
        }
        private static int collapseCount(BallCounter counter) {
            int n = counter.getBallCount();
            if (n <= 0) return 0;
            if (n >= 4) return 4;
            return 2;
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
            final int MAX_SCAN_HOPS = 1; // max radial scan hops per search cycle
            int scanHopsDone = 0;       // how many scan hops have been done so far
            boolean awaitingFinalHopFinish = false;
            boolean finalCollect = false;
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
                count = collapseCount(counter);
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
                                : finder.findParkPath(currentPose, parkPose);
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
                                Path shootingPath = finder.findParkPath(currentPose, launchPose);
                                if (shootingPath != null) {
                                    if (thisSide == TipSide.TOP) shootingPath = shootingPath.constant(-Math.PI / 2);
                                    else shootingPath = shootingPath.constant(Math.PI / 2);
                                    boolean isInvalidShootingPath = isOnTheirSide(shootingPath);
                                    System.out.println(isInvalidShootingPath ? "                                                           ILLEGAL SHOOT PATH MAN" : "legal :)");
                                    //if (!isInvalidShootingPath) {
                                        follower.follow(shootingPath);
                                        status = State.SHOOTPATH;
                                    //}
                                } else if (endgame) {
                                    forcePark = true;
                                }
                            }
                        }
                    }
                    if (!shouldForcePark && status == State.BALLCHASE) {
                        if (awaitingFinalHopFinish && !follower.isBusy()) {
                            awaitingFinalHopFinish = false;   // hop done, now scan normally
                            searchTurned = 0;
                            //finder.resetIgnoreTimer();

                        }
                        if (finalCollect && !follower.isBusy() && !finder.isLooking()) {
                            finalCollect = false;
                            endgame = true;
                            forcePark = (count == 0);   // nothing held -> park; otherwise shoot first
                            status = State.IDLE;
                        } else if (count >= 4) {
                            awaitingFinalHopFinish = false;
                            status = State.IDLE;
                        } else {
                            Path chasePath = finder.chase(follower, currentPose);
                            if (chasePath == null && !finder.isLooking()
                                    && Math.abs(searchTurned) >= 2 * Math.PI) {
                                if (scanHopsDone < MAX_SCAN_HOPS) {
                                    Path scanPath = findRadialScanPath(finder, currentPose);
                                    if (scanPath != null) {
                                        scanHopsDone++;
                                        searchTurned = 0;
                                        finder.resetIgnoreTimer();
                                        awaitingFinalHopFinish = (scanHopsDone >= MAX_SCAN_HOPS);
                                        System.out.println("Nothing in spin -> hopping to scan spot (" + scanHopsDone + "/" + MAX_SCAN_HOPS + ")");
                                        follower.follow(scanPath);
                                    } else {
                                        System.out.println("No valid 15-deg scan path found, finishing up");
                                        endgame = true;
                                        forcePark = true;
                                        status = State.IDLE;
                                    }
                                } else {
                                    System.out.println("Max scan hops reached, finishing up");
                                    endgame = true;
                                    forcePark = true;
                                    status = State.IDLE;
                                }
                            }

                            if (chasePath != null) {
                                if (scanHopsDone >= MAX_SCAN_HOPS) finalCollect = true;
                                boolean isInvalidChasePath = isOnTheirSide(chasePath);
                                System.out.println(isInvalidChasePath
                                        ? "                                                           ILLEGAL CHASE PATH MAN"
                                        : "legal chase :)");

                                Path possibleShootingPath = finder.findParkPath(currentPose, launchPose);
                                if (possibleShootingPath != null) {
                                    if (thisSide == TipSide.TOP) possibleShootingPath = possibleShootingPath.constant(-Math.PI / 2);
                                    else possibleShootingPath = possibleShootingPath.constant(Math.PI / 2);

                                    boolean isInvalidShootingPath = isOnTheirSide(possibleShootingPath);
                                    System.out.println(isInvalidShootingPath
                                            ? "                                                           ILLEGAL POSSIBLE SHOOT PATH MAN"
                                            : "legal possible shoot :)");

                                    if (!isInvalidShootingPath
                                            && possibleShootingPath.curve.length() < chasePath.curve.length() * SHOOT_WEIGHT[count]) {
                                        awaitingFinalHopFinish = false;
                                        finalCollect = false;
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