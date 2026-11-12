package org.firstinspires.ftc.robotcore.external;

/** Shim of the FTC SDK Telemetry (subset). */
public interface Telemetry {
    interface Item {
        Item setCaption(String caption);
        Item setValue(Object value);
        Item setValue(String format, Object... args);
    }

    Item addData(String caption, Object value);
    Item addData(String caption, String format, Object... args);
    Item addLine(String line);
    boolean update();
    void clear();
    void clearAll();
    void setAutoClear(boolean autoClear);
    boolean isAutoClear();
    void setMsTransmissionInterval(int ms);
    int getMsTransmissionInterval();
}
