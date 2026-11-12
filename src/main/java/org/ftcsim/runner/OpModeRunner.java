package org.ftcsim.runner;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Gamepad;
import java.util.concurrent.locks.LockSupport;
import org.ftcsim.sim.Simulator;

/** Plays the Robot Controller app: INIT -> START -> STOP lifecycle for one OpMode on its own thread. */
public final class OpModeRunner {
    public enum State { IDLE, INIT, RUNNING, FINISHED, ERROR }

    private final Simulator sim;
    private final SimTelemetry telemetry;
    private final Gamepad g1, g2;
    private volatile State state = State.IDLE;
    private volatile String error;
    private OpMode op;
    private Thread thread;

    public OpModeRunner(Simulator sim, SimTelemetry telemetry, Gamepad g1, Gamepad g2) {
        this.sim = sim; this.telemetry = telemetry; this.g1 = g1; this.g2 = g2;
    }

    public State state() { return state; }
    public String error() { return error; }

    /** Resets the sim (fresh balls, pose, hardware) and starts the OpMode's init phase. */
    public synchronized void init(String className) {
        stop();
        sim.reset();
        telemetry.reset();
        error = null;
        try {
            Object o = Class.forName(className).getDeclaredConstructor().newInstance();
            if (!(o instanceof OpMode)) throw new IllegalArgumentException(className + " is not an OpMode");
            op = (OpMode) o;
        } catch (Throwable t) {
            error = "Cannot load OpMode " + className + ": " + t;
            state = State.ERROR;
            System.err.println(error);
            return;
        }
        op.simAttach(sim.hardwareMap(), telemetry, g1, g2, sim.cfg.opModeLoopHz);
        state = State.INIT;
        final OpMode local = op;
        thread = new Thread(() -> body(local), "ftcsim-opmode");
        thread.setDaemon(true);
        thread.start();
    }

    public synchronized void start() {
        if (state == State.INIT && op != null) {
            op.simStart();
            state = State.RUNNING;
        }
    }

    public synchronized void stop() {
        if (op != null) op.simStop();
        if (thread != null) {
            try {
                thread.join(1000);
                if (thread.isAlive()) {
                    thread.interrupt();
                    thread.join(1000);
                }
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            }
            thread = null;
        }
        if (op != null) sim.stopAllMotors();
        op = null;
        if (state != State.ERROR) state = State.IDLE;
    }

    private void body(OpMode o) {
        try {
            if (o instanceof LinearOpMode) {
                ((LinearOpMode) o).runOpMode();
            } else {
                long period = o.simLoopPeriodNs();
                o.init();
                while (!o.simIsStarted() && !o.simIsStopRequested() && !Thread.currentThread().isInterrupted()) {
                    o.init_loop();
                    LockSupport.parkNanos(period);
                }
                if (!o.simIsStopRequested()) {
                    o.start();
                    while (!o.simIsStopRequested() && !Thread.currentThread().isInterrupted()) {
                        o.loop();
                        LockSupport.parkNanos(period);
                    }
                }
                o.stop();
            }
            if (state != State.ERROR && state != State.IDLE) state = State.FINISHED;
        } catch (Throwable t) {
            error = "OpMode crashed: " + t;
            state = State.ERROR;
            t.printStackTrace();
        } finally {
            sim.stopAllMotors();
        }
    }
}
