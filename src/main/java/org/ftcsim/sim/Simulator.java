package org.ftcsim.sim;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.concurrent.locks.LockSupport;
import org.ftcsim.config.SimConfig;
import org.ftcsim.hardware.BallCounter;
import org.ftcsim.hardware.SimMotor;

/**
 * Physics + hardware container. Reads wheel powers from SimMotors, integrates mecanum kinematics,
 * applies the intake, and owns the camera. reset() rebuilds world, hardware and camera.
 */
public final class Simulator {
    /** Everything the OpMode can see, rebuilt on each reset. */
    public static final class Hardware {
        public final HardwareMap map = new HardwareMap();
        public final Map<String, SimMotor> motors = new LinkedHashMap<>();
        public final SimMotor[] wheels = new SimMotor[4];   // fl, fr, bl, br
        public SimMotor intake;
        public Limelight3A limelight;
        public CameraSim camera;
        public GoBildaPinpointDriver pinpoint;
        public BallCounter ballCounter;
    }

    public final SimConfig cfg;
    private final Object lock = new Object();
    private volatile World world;
    private volatile Hardware hw;
    private volatile Pose pose;
    private final double[] wf = new double[4];     // normalized wheel-forward speed, -1..1
    private volatile boolean running;
    private Thread thread;
    private volatile double simSeconds;

    public Simulator(SimConfig cfg) {
        this.cfg = cfg;
        reset();
    }

    public void reset() {
        synchronized (lock) {
            if (hw != null) {
                hw.camera.stop();
                if (hw.limelight != null) hw.limelight.shutdown();
            }
            world = new World(cfg);
            pose = new Pose(cfg.robot.startX, cfg.robot.startY, Math.toRadians(cfg.robot.startHeadingDeg));
            for (int k = 0; k < 4; k++) wf[k] = 0;
            simSeconds = 0;

            Hardware h = new Hardware();
            for (int k = 0; k < 4; k++) {
                String n = cfg.robot.wheels[k].motor;
                SimMotor m = new SimMotor(n);
                h.wheels[k] = m;
                h.motors.put(n, m);
                h.map.put(n, m);
            }
            if (cfg.robot.intakeMotor != null && !cfg.robot.intakeMotor.isEmpty()) {
                h.intake = new SimMotor(cfg.robot.intakeMotor);
                h.motors.put(cfg.robot.intakeMotor, h.intake);
                h.map.put(cfg.robot.intakeMotor, h.intake);
            }
            for (String n : cfg.extraMotors) {
                SimMotor m = new SimMotor(n);
                h.motors.put(n, m);
                h.map.put(n, m);
            }
            h.camera = new CameraSim(this, cfg);
            h.limelight = new Limelight3A(cfg.limelight.name, h.camera, cfg);
            h.map.put(cfg.limelight.name, h.limelight);
            if (cfg.pinpoint != null && cfg.pinpoint.name != null && !cfg.pinpoint.name.isEmpty()) {
                h.pinpoint = new GoBildaPinpointDriver(cfg.pinpoint.name, this);
                h.map.put(cfg.pinpoint.name, h.pinpoint);
            }
            h.ballCounter = new BallCounter(cfg.ballCounter.name, cfg.ballCounter.capacity);
            h.map.put(cfg.ballCounter.name, h.ballCounter);
            h.camera.start();
            hw = h;
        }
    }

    public HardwareMap hardwareMap() { return hw.map; }
    public Hardware hardware() { return hw; }
    public Pose pose() { return pose; }
    public World world() { return world; }
    public List<Ball> balls() { return world.snapshot(); }
    public double simSeconds() { return simSeconds; }

    public void stopAllMotors() {
        Hardware h = hw;
        for (DcMotor m : h.motors.values()) m.setPower(0);
    }

    public void start() {
        if (running) return;
        running = true;
        thread = new Thread(this::loop, "ftcsim-physics");
        thread.setDaemon(true);
        thread.start();
    }

    public void shutdown() {
        running = false;
        if (thread != null) thread.interrupt();
        synchronized (lock) {
            if (hw != null) {
                hw.camera.stop();
                hw.limelight.shutdown();
            }
        }
    }

    private void loop() {
        long last = System.nanoTime();
        while (running) {
            long now = System.nanoTime();
            double dt = Math.min(0.05, (now - last) / 1e9);
            last = now;
            step(dt);
            LockSupport.parkNanos(2_000_000L);
        }
    }

    /** One physics step. Public so tests can step deterministically. */
    public void step(double dt) {
        synchronized (lock) {
            SimConfig.Robot r = cfg.robot;
            Hardware h = hw;
            for (int k = 0; k < 4; k++) {
                SimMotor m = h.wheels[k];
                double p = m.getPhysicalPower();
                int sign = r.wheels[k].driveSign;
                double target = Math.max(-1, Math.min(1, sign * p));
                double tau;
                if (Math.abs(p) < 1e-3) {
                    tau = m.getZeroPowerBehavior() == DcMotor.ZeroPowerBehavior.BRAKE ? r.brakeTau : r.floatTau;
                } else {
                    tau = r.motorTau;
                }
                wf[k] += (target - wf[k]) * (1 - Math.exp(-dt / Math.max(tau, 1e-4)));
                double surfaceIps = wf[k] * r.maxForwardIps;
                double revs = surfaceIps / (Math.PI * r.wheelDiameterIn) * dt;
                m.addPhysicalTicks(revs * r.ticksPerRev * sign);
            }
            double fl = wf[0], fr = wf[1], bl = wf[2], br = wf[3];
            double vx = r.maxForwardIps * (fl + fr + bl + br) / 4.0;
            double vy = r.maxStrafeIps * (-fl + fr + bl - br) / 4.0;          // + = left
            double w = Math.toRadians(r.maxTurnDegPerSec) * (-fl + fr - bl + br) / 4.0; // + = CCW

            Pose p0 = pose;
            double hd = p0.heading + w * dt;
            hd = Math.atan2(Math.sin(hd), Math.cos(hd));
            double c = Math.cos(hd), s = Math.sin(hd);
            double x = p0.x + (vx * c - vy * s) * dt;
            double y = p0.y + (vx * s + vy * c) * dt;

            if (cfg.wallClamping) {
                double hx = Math.abs(c) * r.lengthIn / 2 + Math.abs(s) * r.widthIn / 2;
                double hy = Math.abs(s) * r.lengthIn / 2 + Math.abs(c) * r.widthIn / 2;
                double lim = cfg.fieldSizeIn / 2.0;
                x = Math.max(-lim + hx, Math.min(lim - hx, x));
                y = Math.max(-lim + hy, Math.min(lim - hy, y));
            }
            pose = new Pose(x, y, hd);
            if (h.pinpoint != null) {
                h.pinpoint.feedVelocity(vx * c - vy * s, vx * s + vy * c, w);
                h.pinpoint.update();
            }

            applyIntake(x, y, hd, h);
            simSeconds += dt;
        }
    }

    private void applyIntake(double x, double y, double hd, Hardware h) {
        SimConfig.Robot r = cfg.robot;
        if (r.intakeRequiresPower && (h.intake == null || Math.abs(h.intake.getPower()) < 0.05)) return;
        double c = Math.cos(hd), s = Math.sin(hd);
        double x0 = r.lengthIn / 2 - r.intakeInsetIn, x1 = r.lengthIn / 2 + r.intakeReachIn;
        double hy = r.intakeWidthIn / 2;
        for (Ball b : world.snapshot()) {
            double dx = b.x - x, dy = b.y - y;
            double lx = dx * c + dy * s, ly = -dx * s + dy * c;
            double nx = Math.max(x0, Math.min(x1, lx)), ny = Math.max(-hy, Math.min(hy, ly));
            if (Math.hypot(lx - nx, ly - ny) <= b.radius && world.remove(b)) h.ballCounter.addBall();
        }
    }
}
