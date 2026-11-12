package com.qualcomm.robotcore.util;

import java.util.concurrent.TimeUnit;

/** Shim of the FTC SDK ElapsedTime (wall clock). */
public class ElapsedTime {
    public enum Resolution { SECONDS, MILLISECONDS }

    private static final double SECOND_IN_NANO = 1_000_000_000.0;
    private static final double MILLIS_IN_NANO = 1_000_000.0;

    private long nsStartTime;
    private final double resolution;

    public ElapsedTime() { this(Resolution.SECONDS); }

    public ElapsedTime(Resolution resolution) {
        this.resolution = resolution == Resolution.SECONDS ? SECOND_IN_NANO : MILLIS_IN_NANO;
        nsStartTime = System.nanoTime();
    }

    public void reset() { nsStartTime = System.nanoTime(); }

    private long nsElapsed() { return System.nanoTime() - nsStartTime; }

    public double startTime() { return nsStartTime / resolution; }
    public double time() { return nsElapsed() / resolution; }
    public long time(TimeUnit unit) { return unit.convert(nsElapsed(), TimeUnit.NANOSECONDS); }
    public double seconds() { return nsElapsed() / SECOND_IN_NANO; }
    public double milliseconds() { return nsElapsed() / MILLIS_IN_NANO; }
    public long nanoseconds() { return nsElapsed(); }

    @Override public String toString() { return String.format("%1.4f seconds", seconds()); }
}
