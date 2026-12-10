package org.ftcsim.app;

import com.qualcomm.robotcore.hardware.Gamepad;
import java.nio.file.Paths;
import java.util.List;
import org.ftcsim.config.ConfigLoader;
import org.ftcsim.config.SimConfig;
import org.ftcsim.runner.OpModeRunner;
import org.ftcsim.runner.SimTelemetry;
import org.ftcsim.sim.Pose;
import org.ftcsim.sim.Simulator;

/**
 * No-GUI run for quick checks. Usage: HeadlessMain [config.json] [--seconds N] [--no-chase]
 * Starts the OpMode, taps right bumper (toggles HiveVision auto-chase), prints status each second.
 */
public final class HeadlessMain {
    public static void main(String[] args) throws Exception {
        String path = "sim-config.json";
        double seconds = 20;
        boolean chase = true;
        for (int i = 0; i < args.length; i++) {
            if (args[i].equals("--seconds")) seconds = Double.parseDouble(args[++i]);
            else if (args[i].equals("--no-chase")) chase = false;
            else path = args[i];
        }
        SimConfig cfg = ConfigLoader.load(Paths.get(path));
        Simulator sim = new Simulator(cfg);
        sim.start();
        SimTelemetry tel = new SimTelemetry();
        Gamepad g1 = new Gamepad(), g2 = new Gamepad();
        OpModeRunner runner = new OpModeRunner(sim, tel, g1, g2);
        runner.init(cfg.opMode);
        Thread.sleep(300);
        runner.start();
        if (chase) {
            Thread.sleep(200);
            g1.right_bumper = true;
            Thread.sleep(150);
            g1.right_bumper = false;
        }
        int total = sim.world().remaining();
        long t0 = System.nanoTime();
        int sec = 0;
        while ((System.nanoTime() - t0) / 1e9 < seconds && runner.state() != OpModeRunner.State.ERROR) {
            Thread.sleep(1000);
            Pose p = sim.pose();
            List<String> lines = tel.latest();
            System.out.printf("t=%2ds pose=(%.1f, %.1f, %.0fdeg) balls=%d/%d collected(pollen=%d red=%d blue=%d) held=%d/%d | %s%n",
                    ++sec, p.x, p.y, Math.toDegrees(p.heading), sim.world().remaining(), total,
                    sim.world().collectedPollen(), sim.world().collectedRed(), sim.world().collectedBlue(),
                    sim.hardware().ballCounter.getBallCount(), sim.hardware().ballCounter.getCapacity(),
                    String.join(" ; ", lines));
        }
        if (runner.error() != null) System.out.println("ERROR: " + runner.error());
        runner.stop();
        sim.shutdown();
    }
}
