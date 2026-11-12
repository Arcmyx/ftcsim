package com.qualcomm.hardware.gobilda;

import com.qualcomm.robotcore.hardware.HardwareDevice;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.ftcsim.sim.Pose;
import org.ftcsim.sim.Simulator;

public class GoBildaPinpointDriver implements HardwareDevice {
    private final String name;
    private final Simulator sim;

    public enum DeviceStatus {
        NOT_READY, READY, CALIBRATING, FAULT_HW, FAULT_IMU, FAULT_MOTOR_X, FAULT_MOTOR_Y
    }

    public enum EncoderResolution {
        TICKS_PER_MM_GOBUILDA_4_BAR(19.8943678),
        TICKS_PER_MM_GOBUILDA_ODOMALET(46.2);

        private final double resolution;
        EncoderResolution(double resolution) { this.resolution = resolution; }
        public double getResolution() { return resolution; }
    }

    public enum EncoderDirection {
        FORWARD, REVERSE
    }

    public enum YawSign {
        COUNTERCLOCKWISE, CLOCKWISE
    }
    public enum GoBildaOdometryPods {
        goBILDA_SWINGARM_POD, goBILDA_4_BAR_POD
    }
    private DeviceStatus deviceStatus = DeviceStatus.READY;
    private double posX = 0.0; // in mm
    private double posY = 0.0; // in mm
    private double heading = 0.0; // in radians
    private double velX = 0.0; // mm/s
    private double velY = 0.0; // mm/s
    private double headingVelocity = 0.0; // rad/s
    private int loopTime = 2;
    private double frequency = 500.0;
    private int deviceID = 1;
    private double xOffset = 0.0;
    private double yOffset = 0.0;
    private double yawOffset = 0.0;

    // Pedro frame: reported = R(frameRot) * (sim - simOrigin) + frame (inches). Identity until setPosition().
    private double simOriginX = 0.0, simOriginY = 0.0;
    private double frameX = 0.0, frameY = 0.0, frameRot = 0.0;

    public GoBildaPinpointDriver(String name, Simulator sim) {
        this.name = name;
        this.sim = sim;
    }

    public synchronized void update() {
        if (sim != null && sim.pose() != null) {
            Pose p = sim.pose();
            double dx = p.x - simOriginX, dy = p.y - simOriginY;
            double c = Math.cos(frameRot), s = Math.sin(frameRot);
            this.posX = (frameX + c * dx - s * dy) * 25.4;
            this.posY = (frameY + s * dx + c * dy) * 25.4;
            double h = p.heading + frameRot - yawOffset;
            this.heading = Math.atan2(Math.sin(h), Math.cos(h));
        }
    }

    public DeviceStatus getDeviceStatus() { return deviceStatus; }

    public Pose2D getPosition() {
        update();
        return new Pose2D(DistanceUnit.MM, posX, posY, AngleUnit.RADIANS, heading);
    }

    public double getPosX() {
        update();
        return posX; // in mm
    }

    public double getPosY() {
        update();
        return posY; // in mm
    }

    public double getHeading() {
        update();
        return heading; // in radians
    }

    public double getVelX() { return velX; }
    public double getVelY() { return velY; }
    public double getHeadingVelocity() { return headingVelocity; }

    public void resetYaw() {
        if (sim != null && sim.pose() != null) {
            yawOffset = sim.pose().heading + frameRot;
        }
        heading = 0.0;
    }

    public void recalibrateIMU() {
        deviceStatus = DeviceStatus.CALIBRATING;
        deviceStatus = DeviceStatus.READY;
    }

    public void setEncoderResolution(EncoderResolution resolution) {}
    public void setEncoderResolution(double resolution) {}

    public void setOffsets(double xOffset, double yOffset) {
        this.xOffset = xOffset;
        this.yOffset = yOffset;
    }

    public void setEncoderDirections(EncoderDirection xDirection, EncoderDirection yDirection) {}
    public void setYawSign(YawSign sign) {}
    public void setStatusInterval(int interval) {}

    public int getLoopTime() { return loopTime; }
    public double getFrequency() { return frequency; }
    public int getDeviceID() { return deviceID; }
    // ---- Pedro / SDK 11 driver API ----
    /** Sim thread: field-frame velocity in sim coordinates (in/s, rad/s). */
    public synchronized void feedVelocity(double vxIn, double vyIn, double wRadPerSec) {
        double c = Math.cos(frameRot), s = Math.sin(frameRot);
        velX = (c * vxIn - s * vyIn) * 25.4;
        velY = (s * vxIn + c * vyIn) * 25.4;
        headingVelocity = wRadPerSec;
    }

    public synchronized void setPosition(Pose2D pos) {
        if (sim == null || sim.pose() == null) return;
        Pose p = sim.pose();
        simOriginX = p.x;
        simOriginY = p.y;
        frameX = toMm(pos.getX(), pos.getDistanceUnit()) / 25.4;
        frameY = toMm(pos.getY(), pos.getDistanceUnit()) / 25.4;
        frameRot = pos.getHeading(AngleUnit.RADIANS) - p.heading + yawOffset;
        update();
    }

    public void resetPosAndIMU() {
        setPosition(new Pose2D(DistanceUnit.MM, 0, 0, AngleUnit.RADIANS, 0));
    }

    public double getPosX(DistanceUnit u) { update(); return fromMm(posX, u); }
    public double getPosY(DistanceUnit u) { update(); return fromMm(posY, u); }
    public double getHeading(AngleUnit u) {
        update();
        return u == AngleUnit.DEGREES ? Math.toDegrees(heading) : heading;
    }
    public double getVelX(DistanceUnit u) { return fromMm(velX, u); }
    public double getVelY(DistanceUnit u) { return fromMm(velY, u); }
    public double getHeadingVelocity(UnnormalizedAngleUnit u) {
        return u == UnnormalizedAngleUnit.DEGREES ? Math.toDegrees(headingVelocity) : headingVelocity;
    }

    public void setOffsets(double x, double y, DistanceUnit u) {
        this.xOffset = toMm(x, u);
        this.yOffset = toMm(y, u);
    }
    public void setEncoderResolution(double ticksPerUnit, DistanceUnit unit) {}
    public void setEncoderResolution(GoBildaOdometryPods pods) {}

    private static double toMm(double v, DistanceUnit u) {
        switch (u) {
            case MM: return v;
            case CM: return v * 10.0;
            case METER: return v * 1000.0;
            case FOOT: return v * 304.8;
            case YARD: return v * 914.4;
            default: return v * 25.4;
        }
    }

    private static double fromMm(double mm, DistanceUnit u) {
        switch (u) {
            case MM: return mm;
            case CM: return mm / 10.0;
            case METER: return mm / 1000.0;
            case FOOT: return mm / 304.8;
            case YARD: return mm / 914.4;
            default: return mm / 25.4;
        }
    }
    // ---- HardwareDevice ----
    @Override public Manufacturer getManufacturer() { return Manufacturer.Other; }
    @Override public String getDeviceName() { return name; }
    @Override public String getConnectionInfo() { return "I2C Sim Bus 0"; }
    @Override public int getVersion() { return 1; }
    @Override public void resetDeviceConfigurationForOpMode() {}
    @Override public void close() {}
}
