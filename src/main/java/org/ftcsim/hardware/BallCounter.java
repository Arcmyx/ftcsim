package org.ftcsim.hardware;

import com.qualcomm.robotcore.hardware.HardwareDevice;

/**
 * Simulated "how many balls is the robot holding" sensor. Register-and-poll, like the Limelight:
 *
 * <pre>
 *   BallCounter counter = hardwareMap.get(BallCounter.class, "ballCounter");
 *   int held = counter.getBallCount();
 * </pre>
 *
 * The count goes up when the intake collects a ball (capped at {@link #getCapacity()}) and down when
 * the sim launches balls (numpad 0 = one, numpad 1 = all in the viewer). Launched balls simply vanish.
 * Thread-safe: the sim thread, the UI thread and the OpMode thread all touch it.
 */
public class BallCounter implements HardwareDevice {
    private final String name;
    private final int capacity;
    private int count;

    public BallCounter(String name, int capacity) {
        this.name = name;
        this.capacity = Math.max(0, capacity);
    }

    // ---- OpMode-facing (poll these) ----
    public synchronized int getBallCount() { return count; }
    public int getCapacity() { return capacity; }
    public synchronized boolean isFull() { return count >= capacity; }
    public synchronized boolean isEmpty() { return count == 0; }

    // ---- Sim-facing ----
    /** Called by the intake when a ball is collected. Returns true if it was stored, false if already full (count stays capped). */
    public synchronized boolean addBall() {
        if (count >= capacity) return false;
        count++;
        return true;
    }

    /** Launches one ball if any are held. Returns true if a ball was launched. */
    public synchronized boolean launchOne() {
        if (count == 0) return false;
        count--;
        return true;
    }

    /** Launches everything held. Returns how many balls were launched. */
    public synchronized int launchAll() {
        int n = count;
        count = 0;
        return n;
    }

    // ---- HardwareDevice ----
    @Override public Manufacturer getManufacturer() { return Manufacturer.Other; }
    @Override public String getDeviceName() { return name; }
    @Override public String getConnectionInfo() { return "sim"; }
    @Override public int getVersion() { return 1; }
    @Override public void resetDeviceConfigurationForOpMode() {}
    @Override public void close() {}
}
