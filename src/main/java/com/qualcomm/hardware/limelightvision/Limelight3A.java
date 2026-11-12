package com.qualcomm.hardware.limelightvision;

import com.qualcomm.robotcore.hardware.HardwareDevice;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.locks.LockSupport;
import org.ftcsim.config.SimConfig;
import org.ftcsim.sim.CameraSim;

/**
 * Shim of Limelight3A backed by CameraSim. start() launches a poll thread (setPollRateHz)
 * that fetches the newest available camera frame and publishes it as an LLResult.
 */
public class Limelight3A implements HardwareDevice {
    private final String name;
    private final CameraSim camera;
    private final SimConfig cfg;

    private volatile LLResult latestResult;
    private volatile long lastUpdateMs;
    private volatile int pollRateHz = 100;
    private volatile boolean running;
    private volatile boolean paused;
    private Thread pollThread;

    public Limelight3A(String name, CameraSim camera, SimConfig cfg) {
        this.name = name; this.camera = camera; this.cfg = cfg;
    }

    public LLResult getLatestResult() { return latestResult; }

    public synchronized void start() {
        paused = false;
        if (running) return;
        running = true;
        pollThread = new Thread(this::pollLoop, "ftcsim-limelight-poll");
        pollThread.setDaemon(true);
        pollThread.start();
    }

    public synchronized void pause() { paused = true; }

    public synchronized void stop() {
        running = false;
        if (pollThread != null) pollThread.interrupt();
        pollThread = null;
    }

    public boolean isRunning() { return running && !paused; }

    /** Clamped to 1..250 Hz. Takes effect the next time start() launches the poll thread. */
    public synchronized void setPollRateHz(int rateHz) { pollRateHz = Math.max(1, Math.min(250, rateHz)); }

    public long getTimeSinceLastUpdate() {
        return lastUpdateMs == 0 ? Long.MAX_VALUE : System.currentTimeMillis() - lastUpdateMs;
    }

    public boolean isConnected() { return true; }

    public LLStatus getStatus() {
        return new LLStatus(name, camera.getPipeline(), cfg.limelight.pipelineType, camera.getMeasuredFps());
    }

    public boolean reloadPipeline() { return true; }

    public boolean pipelineSwitch(int index) { camera.setPipeline(index); return true; }

    public boolean captureSnapshot(String snapname) { return true; }
    public boolean deleteSnapshots() { return true; }
    public boolean deleteSnapshot(String snapname) { return true; }
    public boolean updatePythonInputs(double a, double b, double c, double d, double e, double f, double g, double h) { return true; }
    public boolean updatePythonInputs(double[] inputs) { return true; }
    public boolean updateRobotOrientation(double yaw) { return true; }
    public boolean uploadPipeline(String jsonString, Integer index) { return true; }
    public boolean uploadPython(String pythonString, Integer index) { return true; }

    public LLResultTypes.CalibrationResult getCalDefault() { return new LLResultTypes.CalibrationResult(); }
    public LLResultTypes.CalibrationResult getCalFile() { return new LLResultTypes.CalibrationResult(); }
    public LLResultTypes.CalibrationResult getCalEEPROM() { return new LLResultTypes.CalibrationResult(); }
    public LLResultTypes.CalibrationResult getCalLatest() { return new LLResultTypes.CalibrationResult(); }

    public void shutdown() { stop(); }

    private void pollLoop() {
        long period = 1_000_000_000L / pollRateHz;
        long next = System.nanoTime();
        while (running) {
            if (!paused) poll();
            next += period;
            long wait = next - System.nanoTime();
            if (wait > 0) LockSupport.parkNanos(wait); else next = System.nanoTime();
            if (Thread.interrupted() && !running) return;
        }
    }

    private void poll() {
        CameraSim.Frame fr = camera.pollFrame(System.nanoTime());
        if (fr == null) return;
        List<LLResultTypes.DetectorResult> dets = new ArrayList<>();
        CameraSim.Det best = null;
        for (CameraSim.Det d : fr.dets) {
            dets.add(new LLResultTypes.DetectorResult(d.className, d.classId, d.conf, d.ta,
                    d.txp, d.typ, d.tx, d.ty, d.txnc, d.tync, d.corners()));
            if (best == null || d.ta > best.ta) best = d;
        }
        long nowMs = System.currentTimeMillis();
        LLResult res = new LLResult(best != null,
                best == null ? 0 : best.tx, best == null ? 0 : best.ty, best == null ? 0 : best.ta,
                best == null ? 0 : best.txnc, best == null ? 0 : best.tync,
                fr.pipeline, cfg.limelight.pipelineType,
                cfg.limelight.captureLatencyMs, cfg.limelight.targetingLatencyMs,
                fr.timestampSec, nowMs, dets);
        latestResult = res;
        lastUpdateMs = nowMs;
    }

    // ---- HardwareDevice ----
    @Override public Manufacturer getManufacturer() { return Manufacturer.Limelight; }
    @Override public String getDeviceName() { return name; }
    @Override public String getConnectionInfo() { return "sim 172.29.0.1"; }
    @Override public int getVersion() { return 1; }
    @Override public void resetDeviceConfigurationForOpMode() {}
    @Override public void close() { stop(); }
}
