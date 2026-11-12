package com.qualcomm.robotcore.eventloop.opmode;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;

/** Shim of the FTC SDK OpMode (iterative). Methods named sim* are sim-only, not in the SDK. */
public abstract class OpMode {
    public HardwareMap hardwareMap;
    public Telemetry telemetry;
    public Gamepad gamepad1;
    public Gamepad gamepad2;
    public volatile double time;

    private volatile long startNs = System.nanoTime();
    protected volatile boolean simStarted;
    protected volatile boolean simStopRequested;
    protected volatile long simLoopPeriodNs = 10_000_000L;

    public abstract void init();
    public void init_loop() {}
    public void start() {}
    public abstract void loop();
    public void stop() {}

    public double getRuntime() { return (System.nanoTime() - startNs) / 1e9; }
    public void resetRuntime() { startNs = System.nanoTime(); }

    // ---- sim-only hooks used by the runner ----
    public final void simAttach(HardwareMap hw, Telemetry t, Gamepad g1, Gamepad g2, int loopHz) {
        this.hardwareMap = hw; this.telemetry = t; this.gamepad1 = g1; this.gamepad2 = g2;
        this.simLoopPeriodNs = (long) (1e9 / Math.max(1, loopHz));
        resetRuntime();
    }
    public final void simStart() { resetRuntime(); simStarted = true; }
    public final void simStop() { simStopRequested = true; }
    public final boolean simIsStarted() { return simStarted; }
    public final boolean simIsStopRequested() { return simStopRequested; }
    public final long simLoopPeriodNs() { return simLoopPeriodNs; }
}
