package org.ftcsim.config;

import java.util.ArrayList;
import java.util.List;
import org.ftcsim.sim.BallType;

/** All tunable sim inputs. Units: inches, degrees, seconds unless stated. Loaded from sim-config.json. */
public class SimConfig {
    public String opMode = "org.firstinspires.ftc.teamcode.testopmodes.HiveVision";
    public int opModeLoopHz = 100;
    public double fieldSizeIn = 144;
    public boolean wallClamping = true;

    public double pollenDiameterIn = 2.8;
    public double nectarDiameterIn = 3.6;
    public ClassInfo pollenClass = new ClassInfo(0, "yellow");
    public ClassInfo nectarRedClass = new ClassInfo(1, "red");
    public ClassInfo nectarBlueClass = new ClassInfo(2, "blue");

    public Balls balls = new Balls();
    public Robot robot = new Robot();
    public Limelight limelight = new Limelight();
    public Pinpoint pinpoint = new Pinpoint();
    public BallCounter ballCounter = new BallCounter();
    public List<String> extraMotors = new ArrayList<>();

    public static class ClassInfo {
        public int id;
        public String name;
        public ClassInfo(int id, String name) { this.id = id; this.name = name; }
    }

    public ClassInfo classFor(BallType t) {
        switch (t) {
            case POLLEN: return pollenClass;
            case NECTAR_RED: return nectarRedClass;
            default: return nectarBlueClass;
        }
    }

    public double diameterFor(BallType t) {
        return t == BallType.POLLEN ? pollenDiameterIn : nectarDiameterIn;
    }

    public static class BallSpec {
        public BallType type;
        public double x, y;
    }

    public static class Balls {
        /** Explicit list; if non-empty it wins over the random scatter. */
        public List<BallSpec> list = new ArrayList<>();
        public long seed = 1;
        public int pollen = 12, nectarRed = 3, nectarBlue = 3;
        public double marginIn = 10;
        public double minSeparationIn = 6;
        public double clearRadiusAroundStartIn = 20;
    }

    public static class Wheel {
        public String motor;
        /** +1 if positive PHYSICAL motor power (after setDirection) rolls the wheel toward the robot front/intake. */
        public int driveSign;
        public Wheel(String motor, int driveSign) { this.motor = motor; this.driveSign = driveSign; }
    }

    public static class Robot {
        public double lengthIn = 16, widthIn = 16, heightIn = 12;
        public double startX = 0, startY = -48, startHeadingDeg = 90;
        public double maxForwardIps = 50, maxStrafeIps = 40, maxTurnDegPerSec = 270;
        public double motorTau = 0.08, brakeTau = 0.03, floatTau = 0.4;
        public double wheelDiameterIn = 4.09, ticksPerRev = 537.7;
        /** Order: fl, fr, bl, br. */
        public Wheel[] wheels = {
                new Wheel("fl", -1), new Wheel("fr", +1), new Wheel("bl", -1), new Wheel("br", +1)
        };
        public String intakeMotor = "intake";
        public double intakeWidthIn = 12, intakeReachIn = 1.5, intakeInsetIn = 1.0;
        public boolean intakeRequiresPower = false;
    }

    public static class Limelight {
        public String name = "limelight";
        public double mountX = 7, mountY = 0, mountZ = 9;
        public double tiltDownDeg = 20, yawDeg = 0, rollDeg = 0;
        public int widthPx = 640, heightPx = 480;
        public double hFovDeg = 54.5, vFovDeg = 42;
        public double fps = 10;
        public double captureLatencyMs = 12, targetingLatencyMs = 6;
        public double crosshairX = 320, crosshairY = 240;
        public double confidence = 1.0;
        public boolean partialDetections = true;
        public String pipelineType = "pipe_detector";
        /** pipelines.get(i) = allowed class ids for pipeline i; null entry or missing index = all classes. */
        public List<int[]> pipelines = new ArrayList<>();
    }

    public static class BallCounter {
        public String name = "ballCounter";
        /** Max balls the robot can hold; further collected balls are consumed but the count stays capped. */
        public int capacity = 4;
    }

    public static class Pinpoint {
        public String name = "pinpoint";
        public double mountX = -4.0, mountY = -4.0;
    }
}
