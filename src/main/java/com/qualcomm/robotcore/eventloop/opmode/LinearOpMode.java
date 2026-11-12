package com.qualcomm.robotcore.eventloop.opmode;

import java.util.concurrent.locks.LockSupport;

/** Shim of the FTC SDK LinearOpMode. opModeIsActive() caps the loop rate (config opModeLoopHz). */
public abstract class LinearOpMode extends OpMode {
    private long lastLoopNs;

    public abstract void runOpMode() throws InterruptedException;

    @Override public final void init() {}
    @Override public final void loop() {}

    public void waitForStart() {
        while (!isStarted() && !isStopRequested()) {
            LockSupport.parkNanos(1_000_000L);
        }
    }

    public final boolean opModeIsActive() {
        boolean active = isStarted() && !isStopRequested();
        if (active) throttle();
        return active;
    }

    public final boolean opModeInInit() { return !isStarted() && !isStopRequested(); }

    public final boolean isStarted() { return simStarted || Thread.currentThread().isInterrupted(); }

    public final boolean isStopRequested() { return simStopRequested || Thread.currentThread().isInterrupted(); }

    public final void idle() { Thread.yield(); }

    public final void sleep(long milliseconds) {
        try {
            Thread.sleep(milliseconds);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
    }

    public final void requestOpModeStop() { simStopRequested = true; }

    private void throttle() {
        long now = System.nanoTime();
        long target = lastLoopNs + simLoopPeriodNs;
        if (lastLoopNs != 0 && target > now) {
            LockSupport.parkNanos(target - now);
            now = System.nanoTime();
        }
        lastLoopNs = now;
    }
}
