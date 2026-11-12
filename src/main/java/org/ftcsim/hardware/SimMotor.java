package org.ftcsim.hardware;

import com.qualcomm.robotcore.hardware.DcMotorEx;

/**
 * Simulated motor. The OpMode thread writes power/mode; the sim thread reads
 * getPhysicalPower() (direction applied) and feeds back encoder ticks.
 */
public class SimMotor implements DcMotorEx {
    private final String name;
    private volatile Direction direction = Direction.FORWARD;
    private volatile double power;
    private volatile RunMode mode = RunMode.RUN_WITHOUT_ENCODER;
    private volatile ZeroPowerBehavior zeroPower = ZeroPowerBehavior.BRAKE;
    private volatile double physicalTicks;
    private volatile int targetPosition;

    public SimMotor(String name) { this.name = name; }

    // ---- OpMode-facing (SDK API) ----
    @Override public void setDirection(Direction d) { direction = d; }
    @Override public Direction getDirection() { return direction; }
    @Override public void setPower(double p) { power = Math.max(-1.0, Math.min(1.0, p)); }
    @Override public double getPower() { return power; }
    @Override public void setMode(RunMode m) {
        mode = m;
        if (m == RunMode.STOP_AND_RESET_ENCODER) physicalTicks = 0;
    }
    @Override public RunMode getMode() { return mode; }
    @Override public void setZeroPowerBehavior(ZeroPowerBehavior b) { zeroPower = b; }
    @Override public ZeroPowerBehavior getZeroPowerBehavior() { return zeroPower; }
    @Override public int getCurrentPosition() {
        return (int) Math.round(direction == Direction.REVERSE ? -physicalTicks : physicalTicks);
    }
    @Override public void setTargetPosition(int p) { targetPosition = p; }
    @Override public int getTargetPosition() { return targetPosition; }
    @Override public boolean isBusy() { return false; }

    // ---- Sim-facing ----
    /** Power after direction inversion: positive = wheel's physical forward roll. */
    public double getPhysicalPower() { return direction == Direction.REVERSE ? -power : power; }
    public void addPhysicalTicks(double ticks) { physicalTicks += ticks; }

    // ---- HardwareDevice ----
    @Override public Manufacturer getManufacturer() { return Manufacturer.Other; }
    @Override public String getDeviceName() { return name; }
    @Override public String getConnectionInfo() { return "sim"; }
    @Override public int getVersion() { return 1; }
    @Override public void resetDeviceConfigurationForOpMode() {
        power = 0; direction = Direction.FORWARD; mode = RunMode.RUN_WITHOUT_ENCODER;
        zeroPower = ZeroPowerBehavior.BRAKE;
    }
    @Override public void close() { power = 0; }
}
