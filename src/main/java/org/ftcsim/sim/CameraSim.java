package org.ftcsim.sim;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Deque;
import java.util.List;
import java.util.concurrent.locks.LockSupport;
import org.ftcsim.config.SimConfig;

/**
 * Simulated Limelight 3A camera pipeline:
 *   capture (at fps) -> project balls (pinhole model) -> detections -> held for capture+targeting latency
 *   -> becomes available to the Control Hub poller.
 * Detection is perfect: every ball whose bounding box overlaps the image is reported.
 */
public final class CameraSim {
    /** One detection in image space, mirroring DetectorResult fields. */
    public static final class Det {
        public String className; public int classId; public double conf;
        public double ta, txp, typ, tx, ty, txnc, tync;
        public double x0, y0, x1, y1;           // bounding box in pixels
        public BallType type;
        public List<List<Double>> corners() {
            List<List<Double>> c = new ArrayList<>();
            c.add(pt(x0, y0)); c.add(pt(x1, y0)); c.add(pt(x1, y1)); c.add(pt(x0, y1));
            return c;
        }
        private static List<Double> pt(double x, double y) {
            List<Double> p = new ArrayList<>(2); p.add(x); p.add(y); return p;
        }
    }

    public static final class Frame {
        public long captureNanos, availableNanos;
        public double timestampSec;
        public int pipeline;
        public List<Det> dets;
    }

    private final SimConfig cfg;
    private final Simulator sim;
    private final long t0 = System.nanoTime();
    private volatile int pipeline = 0;
    private volatile boolean running;
    private Thread thread;
    private final Deque<Frame> pending = new ArrayDeque<>();
    private Frame lastAvailable;
    private volatile double measuredFps;

    // camera basis in robot frame (x fwd, y left, z up)
    private final double[] f = new double[3], r = new double[3], u = new double[3];
    private final double fx, fy;

    public CameraSim(Simulator sim, SimConfig cfg) {
        this.sim = sim;
        this.cfg = cfg;
        SimConfig.Limelight l = cfg.limelight;
        fx = (l.widthPx / 2.0) / Math.tan(Math.toRadians(l.hFovDeg) / 2);
        fy = (l.heightPx / 2.0) / Math.tan(Math.toRadians(l.vFovDeg) / 2);
        double psi = Math.toRadians(l.yawDeg), phi = Math.toRadians(l.tiltDownDeg), rho = Math.toRadians(l.rollDeg);
        // yaw about z (CCW +)
        double[] f0 = {Math.cos(psi), Math.sin(psi), 0};
        double[] r0 = {Math.sin(psi), -Math.cos(psi), 0};   // right = -left
        double[] u0 = {0, 0, 1};
        // tilt down about right axis
        double[] f1 = new double[3], u1 = new double[3];
        for (int k = 0; k < 3; k++) {
            f1[k] = f0[k] * Math.cos(phi) - u0[k] * Math.sin(phi);
            u1[k] = u0[k] * Math.cos(phi) + f0[k] * Math.sin(phi);
        }
        // roll about forward axis (positive = image rotates clockwise)
        for (int k = 0; k < 3; k++) {
            f[k] = f1[k];
            r[k] = r0[k] * Math.cos(rho) - u1[k] * Math.sin(rho);
            u[k] = u1[k] * Math.cos(rho) + r0[k] * Math.sin(rho);
        }
    }

    public void start() {
        if (running) return;
        running = true;
        thread = new Thread(this::loop, "ftcsim-camera");
        thread.setDaemon(true);
        thread.start();
    }

    public void stop() {
        running = false;
        if (thread != null) thread.interrupt();
    }

    public void setPipeline(int idx) { pipeline = idx; }
    public int getPipeline() { return pipeline; }
    public double getMeasuredFps() { return measuredFps; }

    private void loop() {
        long period = (long) (1e9 / cfg.limelight.fps);
        long latency = (long) ((cfg.limelight.captureLatencyMs + cfg.limelight.targetingLatencyMs) * 1e6);
        long next = System.nanoTime();
        long lastFrame = next;
        while (running) {
            long now = System.nanoTime();
            Pose p = sim.pose();
            List<Ball> balls = sim.balls();
            Frame fr = new Frame();
            fr.captureNanos = now;
            fr.availableNanos = now + latency;
            fr.timestampSec = (now - t0) / 1e9;
            fr.pipeline = pipeline;
            fr.dets = detect(p, balls, fr.pipeline);
            synchronized (pending) {
                pending.addLast(fr);
                while (pending.size() > 64) pending.removeFirst();
            }
            double dt = (now - lastFrame) / 1e9;
            if (dt > 0) measuredFps = 0.9 * measuredFps + 0.1 * (1.0 / dt);
            lastFrame = now;
            next += period;
            long wait = next - System.nanoTime();
            if (wait > 0) LockSupport.parkNanos(wait); else next = System.nanoTime();
            if (Thread.interrupted() && !running) return;
        }
    }

    /** Newest frame whose latency has elapsed (repeats the same frame until a newer one is ready). */
    public Frame pollFrame(long nowNanos) {
        synchronized (pending) {
            while (!pending.isEmpty() && pending.peekFirst().availableNanos <= nowNanos) {
                lastAvailable = pending.removeFirst();
            }
            return lastAvailable;
        }
    }

    public Frame lastAvailable() { synchronized (pending) { return lastAvailable; } }

    /** Direction in robot frame for image corner signs (sx,sy in {-1,+1}); used by the viewer for the FOV cone. */
    public double[] cornerDirRobot(int sx, int sy) {
        double tx = Math.tan(Math.toRadians(cfg.limelight.hFovDeg) / 2) * sx;
        double ty = Math.tan(Math.toRadians(cfg.limelight.vFovDeg) / 2) * sy;
        double[] d = new double[3];
        for (int k = 0; k < 3; k++) d[k] = f[k] + r[k] * tx + u[k] * ty;
        return d;
    }

    public List<Det> detect(Pose p, List<Ball> balls, int pipelineIdx) {
        SimConfig.Limelight l = cfg.limelight;
        double c = Math.cos(p.heading), s = Math.sin(p.heading);
        double camX = p.x + l.mountX * c - l.mountY * s;
        double camY = p.y + l.mountX * s + l.mountY * c;
        double camZ = l.mountZ;
        double[] fw = rotate(f, c, s), rw = rotate(r, c, s), uw = rotate(u, c, s);
        int[] allowed = pipelineIdx >= 0 && pipelineIdx < l.pipelines.size() ? l.pipelines.get(pipelineIdx) : null;
        double W = l.widthPx, H = l.heightPx;
        List<Det> out = new ArrayList<>();
        for (Ball b : balls) {
            SimConfig.ClassInfo ci = cfg.classFor(b.type);
            if (allowed != null && !contains(allowed, ci.id)) continue;
            double dx = b.x - camX, dy = b.y - camY, dz = b.radius - camZ;
            double zc = dx * fw[0] + dy * fw[1] + dz * fw[2];
            double xc = dx * rw[0] + dy * rw[1] + dz * rw[2];
            double yc = dx * uw[0] + dy * uw[1] + dz * uw[2];
            if (zc <= 0.05) continue;
            double dh = Math.hypot(xc, zc), dv = Math.hypot(yc, zc);
            if (dh <= b.radius || dv <= b.radius) continue;
            double ax = Math.atan2(xc, zc), ah = Math.asin(b.radius / dh);
            double ay = Math.atan2(yc, zc), av = Math.asin(b.radius / dv);
            double lim = Math.toRadians(88);
            double aL = clamp(ax - ah, -lim, lim), aR = clamp(ax + ah, -lim, lim);
            double aT = clamp(ay + av, -lim, lim), aB = clamp(ay - av, -lim, lim);
            double rawX0 = W / 2 + fx * Math.tan(aL), rawX1 = W / 2 + fx * Math.tan(aR);
            double rawY0 = H / 2 - fy * Math.tan(aT), rawY1 = H / 2 - fy * Math.tan(aB);
            double x0 = clamp(rawX0, 0, W), x1 = clamp(rawX1, 0, W);
            double y0 = clamp(rawY0, 0, H), y1 = clamp(rawY1, 0, H);
            if (x1 - x0 < 1e-6 || y1 - y0 < 1e-6) continue;
            if (!l.partialDetections && (rawX0 < 0 || rawX1 > W || rawY0 < 0 || rawY1 > H)) continue;
            Det d = new Det();
            d.type = b.type;
            d.className = ci.name; d.classId = ci.id; d.conf = l.confidence;
            d.x0 = x0; d.y0 = y0; d.x1 = x1; d.y1 = y1;
            double bx = (x0 + x1) / 2, by = (y0 + y1) / 2;
            d.ta = (x1 - x0) * (y1 - y0) / (W * H) * 100.0;
            d.txp = bx - l.crosshairX;
            d.typ = l.crosshairY - by;
            d.tx = Math.toDegrees(Math.atan((bx - l.crosshairX) / fx));
            d.ty = Math.toDegrees(Math.atan((l.crosshairY - by) / fy));
            d.txnc = Math.toDegrees(Math.atan((bx - W / 2) / fx));
            d.tync = Math.toDegrees(Math.atan((H / 2 - by) / fy));
            out.add(d);
        }
        return out;
    }

    private static double[] rotate(double[] v, double c, double s) {
        return new double[]{v[0] * c - v[1] * s, v[0] * s + v[1] * c, v[2]};
    }

    private static boolean contains(int[] a, int v) {
        for (int x : a) if (x == v) return true;
        return false;
    }

    private static double clamp(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }
}
