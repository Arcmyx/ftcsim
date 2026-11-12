package com.qualcomm.robotcore.hardware;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/** Shim of the FTC SDK HardwareMap. Devices are registered by name via put(). */
public class HardwareMap {
    private final Map<String, Object> devices = new LinkedHashMap<>();

    public synchronized void put(String name, Object device) {
        if (name == null || device == null) throw new IllegalArgumentException("name and device required");
        devices.put(name.trim(), device);
    }

    public synchronized <T> T get(Class<? extends T> type, String name) {
        T found = tryGet(type, name);
        if (found == null) {
            throw new IllegalArgumentException(
                    "Unable to find a hardware device with the name \"" + name + "\" of type " + type.getSimpleName());
        }
        return found;
    }

    public synchronized <T> T tryGet(Class<? extends T> type, String name) {
        if (name == null) return null;
        Object d = devices.get(name.trim());
        if (d != null && type.isInstance(d)) {
            @SuppressWarnings("unchecked") T t = (T) d;
            return t;
        }
        return null;
    }

    public synchronized boolean contains(String name) {
        return name != null && devices.containsKey(name.trim());
    }

    public synchronized List<String> names() {
        return new ArrayList<>(devices.keySet());
    }
}
