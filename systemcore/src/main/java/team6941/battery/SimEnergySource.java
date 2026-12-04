package team6941.battery;

import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.system.Timer;

/**
 * Deterministic synthetic load for {@link EnergyMonitor}, used to validate the sampler and the
 * integrators in simulation, where no Phoenix devices exist.
 *
 * <p>Five channels draw {@code I_k(t) = (5 + 3k) + 10 * (1 + sin(2*pi*0.2*t))} amps and share one
 * bus voltage {@code V(t) = 12.6 - 0.012 * sum(I_k)}. The waveform has a 5 s period and the
 * following closed-form truth: mean total current 105 A, peak total current 155 A, minimum bus
 * voltage 10.74 V, and over an integer number of periods {@code Ah = 105 * T / 3600}.
 */
public final class SimEnergySource {
    private static final int CHANNEL_COUNT = 5;
    private static final double FREQUENCY_HZ = 0.2;

    private SimEnergySource() {}

    /** Registers the five synthetic channels. Call before {@link EnergyMonitor#start()}. */
    public static void register() {
        for (int k = 0; k < CHANNEL_COUNT; k++) {
            final int channel = k;
            EnergyMonitor.register(
                    "simCh" + channel,
                    () -> busVolts(Timer.getTimestamp()),
                    () -> channelAmps(channel, Timer.getTimestamp()),
                    () -> channelAmps(channel, Timer.getTimestamp()) * 2.0,
                    () -> Timer.getTimestamp() * 10.0);
        }
    }

    /**
     * Forces the simulated driver station enabled so the match integrators run without a driver
     * station attached. Simulation only.
     */
    public static void forceEnableDriverStation() {
        DriverStationSim.setDsAttached(true);
        // 2027 replaced the per-mode setters with a single RobotMode; TELEOP is what
        // setAutonomous(false)+setTest(false) used to mean.
        DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
    }

    private static double channelAmps(int channel, double timeSec) {
        return (5.0 + 3.0 * channel)
                + 20.0 * (1.0 + Math.sin(2.0 * Math.PI * FREQUENCY_HZ * timeSec)) / 2.0;
    }

    private static double busVolts(double timeSec) {
        double total = 0.0;
        for (int k = 0; k < CHANNEL_COUNT; k++) total += channelAmps(k, timeSec);
        return 12.6 - 0.012 * total;
    }
}
