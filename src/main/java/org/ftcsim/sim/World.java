package org.ftcsim.sim;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;
import org.ftcsim.config.SimConfig;

/** Ball set for one run. Thread-safe. */
public final class World {
    private final List<Ball> balls = new ArrayList<>();
    private int collectedPollen, collectedRed, collectedBlue;

    public World(SimConfig cfg) {
        int id = 0;
        if (!cfg.balls.list.isEmpty()) {
            for (SimConfig.BallSpec s : cfg.balls.list) {
                balls.add(new Ball(id++, s.type, s.x, s.y, cfg.diameterFor(s.type) / 2.0));
            }
            return;
        }
        Random rnd = new Random(cfg.balls.seed);
        double half = cfg.fieldSizeIn / 2.0 - cfg.balls.marginIn;
        BallType[] types = {BallType.POLLEN, BallType.NECTAR_RED, BallType.NECTAR_BLUE};
        int[] counts = {cfg.balls.pollen, cfg.balls.nectarRed, cfg.balls.nectarBlue};
        for (int t = 0; t < 3; t++) {
            for (int n = 0; n < counts[t]; n++) {
                for (int attempt = 0; attempt < 2000; attempt++) {
                    double x = (rnd.nextDouble() * 2 - 1) * half;
                    double y = (rnd.nextDouble() * 2 - 1) * half;
                    if (Math.hypot(x - cfg.robot.startX, y - cfg.robot.startY) < cfg.balls.clearRadiusAroundStartIn) continue;
                    boolean ok = true;
                    for (Ball b : balls) {
                        if (Math.hypot(x - b.x, y - b.y) < cfg.balls.minSeparationIn) { ok = false; break; }
                    }
                    if (!ok) continue;
                    balls.add(new Ball(id++, types[t], x, y, cfg.diameterFor(types[t]) / 2.0));
                    break;
                }
            }
        }
    }

    public synchronized List<Ball> snapshot() { return new ArrayList<>(balls); }

    public synchronized boolean remove(Ball b) {
        boolean removed = balls.remove(b);
        if (removed) {
            if (b.type == BallType.POLLEN) collectedPollen++;
            else if (b.type == BallType.NECTAR_RED) collectedRed++;
            else collectedBlue++;
        }
        return removed;
    }

    public synchronized int remaining() { return balls.size(); }
    public synchronized int collectedPollen() { return collectedPollen; }
    public synchronized int collectedRed() { return collectedRed; }
    public synchronized int collectedBlue() { return collectedBlue; }
}
