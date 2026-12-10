package org.ftcsim.config;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Collections;
import java.util.List;
import java.util.Map;
import org.ftcsim.sim.BallType;

/** Reads sim-config.json into a SimConfig. Missing keys keep their defaults. */
public final class ConfigLoader {
    private ConfigLoader() {}

    public static SimConfig load(Path p) throws IOException {
        return fromJson(new String(Files.readAllBytes(p), StandardCharsets.UTF_8));
    }

    @SuppressWarnings("unchecked")
    public static SimConfig fromJson(String text) {
        Object root = Json.parse(text);
        if (!(root instanceof Map)) throw new IllegalArgumentException("config root must be an object");
        Map<String, Object> m = (Map<String, Object>) root;
        SimConfig c = new SimConfig();

        c.opMode = str(m, "opMode", c.opMode);
        c.opModeLoopHz = (int) num(m, "opModeLoopHz", c.opModeLoopHz);
        Map<String, Object> fld = obj(m, "field");
        c.fieldSizeIn = num(fld, "sizeIn", c.fieldSizeIn);
        c.wallClamping = bool(fld, "wallClamping", c.wallClamping);

        Map<String, Object> pol = obj(m, "pollen");
        c.pollenDiameterIn = num(pol, "diameterIn", c.pollenDiameterIn);
        c.pollenClass = new SimConfig.ClassInfo((int) num(pol, "classId", c.pollenClass.id), str(pol, "className", c.pollenClass.name));
        Map<String, Object> nec = obj(m, "nectar");
        c.nectarDiameterIn = num(nec, "diameterIn", c.nectarDiameterIn);
        Map<String, Object> nr = obj(nec, "red"), nb = obj(nec, "blue");
        c.nectarRedClass = new SimConfig.ClassInfo((int) num(nr, "classId", c.nectarRedClass.id), str(nr, "className", c.nectarRedClass.name));
        c.nectarBlueClass = new SimConfig.ClassInfo((int) num(nb, "classId", c.nectarBlueClass.id), str(nb, "className", c.nectarBlueClass.name));

        Map<String, Object> b = obj(m, "balls");
        for (Object o : list(b, "list")) {
            Map<String, Object> bm = (Map<String, Object>) o;
            SimConfig.BallSpec bs = new SimConfig.BallSpec();
            bs.type = parseType(str(bm, "type", "pollen"));
            bs.x = num(bm, "x", 0);
            bs.y = num(bm, "y", 0);
            c.balls.list.add(bs);
        }
        Map<String, Object> rnd = obj(b, "random");
        c.balls.seed = (long) num(rnd, "seed", c.balls.seed);
        c.balls.pollen = (int) num(rnd, "pollen", c.balls.pollen);
        c.balls.nectarRed = (int) num(rnd, "nectarRed", c.balls.nectarRed);
        c.balls.nectarBlue = (int) num(rnd, "nectarBlue", c.balls.nectarBlue);
        c.balls.marginIn = num(rnd, "marginIn", c.balls.marginIn);
        c.balls.minSeparationIn = num(rnd, "minSeparationIn", c.balls.minSeparationIn);
        c.balls.clearRadiusAroundStartIn = num(rnd, "clearRadiusAroundStartIn", c.balls.clearRadiusAroundStartIn);

        Map<String, Object> r = obj(m, "robot");
        SimConfig.Robot rb = c.robot;
        rb.lengthIn = num(r, "lengthIn", rb.lengthIn);
        rb.widthIn = num(r, "widthIn", rb.widthIn);
        rb.heightIn = num(r, "heightIn", rb.heightIn);
        Map<String, Object> st = obj(r, "start");
        rb.startX = num(st, "x", rb.startX);
        rb.startY = num(st, "y", rb.startY);
        rb.startHeadingDeg = num(st, "headingDeg", rb.startHeadingDeg);
        rb.maxForwardIps = num(r, "maxForwardIps", rb.maxForwardIps);
        rb.maxStrafeIps = num(r, "maxStrafeIps", rb.maxStrafeIps);
        rb.maxTurnDegPerSec = num(r, "maxTurnDegPerSec", rb.maxTurnDegPerSec);
        rb.motorTau = num(r, "motorTimeConstantSec", rb.motorTau);
        rb.brakeTau = num(r, "brakeTimeConstantSec", rb.brakeTau);
        rb.floatTau = num(r, "floatTimeConstantSec", rb.floatTau);
        rb.wheelDiameterIn = num(r, "wheelDiameterIn", rb.wheelDiameterIn);
        rb.ticksPerRev = num(r, "ticksPerRev", rb.ticksPerRev);
        Map<String, Object> w = obj(r, "wheels");
        String[] keys = {"fl", "fr", "bl", "br"};
        for (int k = 0; k < 4; k++) {
            Map<String, Object> wk = obj(w, keys[k]);
            rb.wheels[k] = new SimConfig.Wheel(str(wk, "motor", rb.wheels[k].motor), (int) Math.signum(num(wk, "driveSign", rb.wheels[k].driveSign)));
            if (rb.wheels[k].driveSign == 0) throw new IllegalArgumentException("wheels." + keys[k] + ".driveSign must be +1 or -1");
        }
        Map<String, Object> in = obj(r, "intake");
        rb.intakeMotor = str(in, "motor", rb.intakeMotor);
        rb.intakeWidthIn = num(in, "widthIn", rb.intakeWidthIn);
        rb.intakeReachIn = num(in, "reachIn", rb.intakeReachIn);
        rb.intakeInsetIn = num(in, "insetIn", rb.intakeInsetIn);
        rb.intakeRequiresPower = bool(in, "requirePower", rb.intakeRequiresPower);

        for (Object o : list(obj(m, "hardware"), "extraMotors")) c.extraMotors.add(String.valueOf(o));

        Map<String, Object> l = obj(m, "limelight");
        SimConfig.Limelight ll = c.limelight;
        ll.name = str(l, "name", ll.name);
        Map<String, Object> mt = obj(l, "mount");
        ll.mountX = num(mt, "xIn", ll.mountX);
        ll.mountY = num(mt, "yIn", ll.mountY);
        ll.mountZ = num(mt, "zIn", ll.mountZ);
        ll.tiltDownDeg = num(mt, "tiltDownDeg", ll.tiltDownDeg);
        ll.yawDeg = num(mt, "yawDeg", ll.yawDeg);
        ll.rollDeg = num(mt, "rollDeg", ll.rollDeg);
        Map<String, Object> res = obj(l, "resolution");
        ll.widthPx = (int) num(res, "w", ll.widthPx);
        ll.heightPx = (int) num(res, "h", ll.heightPx);
        Map<String, Object> fov = obj(l, "fovDeg");
        ll.hFovDeg = num(fov, "h", ll.hFovDeg);
        ll.vFovDeg = num(fov, "v", ll.vFovDeg);
        ll.fps = num(l, "fps", ll.fps);
        ll.captureLatencyMs = num(l, "captureLatencyMs", ll.captureLatencyMs);
        ll.targetingLatencyMs = num(l, "targetingLatencyMs", ll.targetingLatencyMs);
        ll.crosshairX = ll.widthPx / 2.0;
        ll.crosshairY = ll.heightPx / 2.0;
        Map<String, Object> ch = obj(l, "crosshairPx");
        ll.crosshairX = num(ch, "x", ll.crosshairX);
        ll.crosshairY = num(ch, "y", ll.crosshairY);
        ll.confidence = num(l, "confidence", ll.confidence);
        ll.partialDetections = bool(l, "partialDetections", ll.partialDetections);
        ll.pipelineType = str(l, "pipelineType", ll.pipelineType);
        for (Object o : list(l, "pipelines")) {
            if (o instanceof Map) {
                List<Object> cl = list((Map<String, Object>) o, "classes");
                if (cl.isEmpty()) { ll.pipelines.add(null); continue; }
                int[] ids = new int[cl.size()];
                for (int k = 0; k < ids.length; k++) ids[k] = ((Number) cl.get(k)).intValue();
                ll.pipelines.add(ids);
            } else {
                ll.pipelines.add(null);
            }
        }
        Map<String, Object> bc = obj(m, "ballCounter");
        c.ballCounter.name = str(bc, "name", c.ballCounter.name);
        c.ballCounter.capacity = (int) num(bc, "capacity", c.ballCounter.capacity);

        validate(c);
        return c;
    }

    private static void validate(SimConfig c) {
        if (c.fieldSizeIn <= 0) throw new IllegalArgumentException("field.sizeIn must be > 0");
        if (c.robot.lengthIn <= 0 || c.robot.widthIn <= 0) throw new IllegalArgumentException("robot dimensions must be > 0");
        SimConfig.Limelight l = c.limelight;
        if (l.widthPx <= 0 || l.heightPx <= 0 || l.hFovDeg <= 0 || l.hFovDeg >= 180 || l.vFovDeg <= 0 || l.vFovDeg >= 180)
            throw new IllegalArgumentException("limelight resolution/fov invalid");
        if (l.fps <= 0) throw new IllegalArgumentException("limelight.fps must be > 0");
        if (c.ballCounter.capacity < 0) throw new IllegalArgumentException("ballCounter.capacity must be >= 0");
    }

    private static BallType parseType(String s) {
        switch (s.toLowerCase().replace("_", "").replace("-", "")) {
            case "pollen": return BallType.POLLEN;
            case "nectarred": case "rednectar": case "red": return BallType.NECTAR_RED;
            case "nectarblue": case "bluenectar": case "blue": return BallType.NECTAR_BLUE;
            default: throw new IllegalArgumentException("unknown ball type: " + s + " (use pollen, nectarRed, nectarBlue)");
        }
    }

    @SuppressWarnings("unchecked")
    private static Map<String, Object> obj(Map<String, Object> m, String k) {
        Object o = m.get(k);
        return o instanceof Map ? (Map<String, Object>) o : Collections.<String, Object>emptyMap();
    }

    @SuppressWarnings("unchecked")
    private static List<Object> list(Map<String, Object> m, String k) {
        Object o = m.get(k);
        return o instanceof List ? (List<Object>) o : Collections.<Object>emptyList();
    }

    private static double num(Map<String, Object> m, String k, double d) {
        Object o = m.get(k);
        return o instanceof Number ? ((Number) o).doubleValue() : d;
    }

    private static String str(Map<String, Object> m, String k, String d) {
        Object o = m.get(k);
        return o instanceof String ? (String) o : d;
    }

    private static boolean bool(Map<String, Object> m, String k, boolean d) {
        Object o = m.get(k);
        return o instanceof Boolean ? (Boolean) o : d;
    }
}
