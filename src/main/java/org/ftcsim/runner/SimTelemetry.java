package org.ftcsim.runner;

import java.util.ArrayList;
import java.util.List;
import org.firstinspires.ftc.robotcore.external.Telemetry;

/** Telemetry implementation: collects lines, publishes a snapshot on update(). */
public final class SimTelemetry implements Telemetry {
    private final class ItemImpl implements Item {
        private String caption;
        private String value;
        ItemImpl(String caption, String value) { this.caption = caption; this.value = value; }
        @Override public Item setCaption(String c) { caption = c; return this; }
        @Override public Item setValue(Object v) { value = String.valueOf(v); return this; }
        @Override public Item setValue(String f, Object... a) { value = String.format(f, a); return this; }
        String render() { return value == null ? caption : caption + " : " + value; }
    }

    private final List<ItemImpl> pending = new ArrayList<>();
    private volatile List<String> latest = new ArrayList<>();
    private boolean autoClear = true;
    private int interval = 250;

    public synchronized void reset() { pending.clear(); latest = new ArrayList<>(); }

    public List<String> latest() { return latest; }

    @Override public synchronized Item addData(String caption, Object value) {
        ItemImpl it = new ItemImpl(caption, String.valueOf(value));
        pending.add(it);
        return it;
    }

    @Override public synchronized Item addData(String caption, String format, Object... args) {
        ItemImpl it = new ItemImpl(caption, String.format(format, args));
        pending.add(it);
        return it;
    }

    @Override public synchronized Item addLine(String line) {
        ItemImpl it = new ItemImpl(line, null);
        pending.add(it);
        return it;
    }

    @Override public synchronized boolean update() {
        List<String> out = new ArrayList<>(pending.size());
        for (ItemImpl it : pending) out.add(it.render());
        latest = out;
        if (autoClear) pending.clear();
        return true;
    }

    @Override public synchronized void clear() { pending.clear(); }
    @Override public synchronized void clearAll() { pending.clear(); latest = new ArrayList<>(); }
    @Override public void setAutoClear(boolean a) { autoClear = a; }
    @Override public boolean isAutoClear() { return autoClear; }
    @Override public void setMsTransmissionInterval(int ms) { interval = ms; }
    @Override public int getMsTransmissionInterval() { return interval; }
}
