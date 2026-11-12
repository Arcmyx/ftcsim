package com.qualcomm.robotcore.hardware;

/** Shim of the FTC SDK HardwareDevice. */
public interface HardwareDevice {
    enum Manufacturer { Unknown, Other, Lynx, Limelight }

    Manufacturer getManufacturer();
    String getDeviceName();
    String getConnectionInfo();
    int getVersion();
    void resetDeviceConfigurationForOpMode();
    void close();
}
