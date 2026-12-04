package team6941.battery;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.framework.RobotBase;
import org.wpilib.networktables.DoublePublisher;
import org.wpilib.networktables.DoubleSubscriber;
import org.wpilib.networktables.DoubleTopic;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.system.Timer;

/**
 * Gives {@code RobotController.getBatteryVoltage()} something to read on a controller that cannot
 * measure the pack itself.
 *
 * <p>On SystemCore the HAL does not sense the battery: {@code HAL_GetVinVoltage} returns whatever a
 * subscriber to the bare double topic {@code /sys/battery} (volts) on the OS-owned NT server at
 * {@code localhost:6810} last saw, defaulting to 0.0 (see {@code
 * hal/src/main/native/systemcore/Power.cpp}, path from {@code ROBOT_BATTERY_VOLTAGE_PATH} in {@code
 * mrc/NtNetComm.h}). On real hardware an OS daemon publishes it. This robot's controller is fed
 * through a DC-DC converter on a box where nothing does, so every battery reading downstream — the
 * dashboard, the logs — sits at 0 V. This class publishes that topic from the CAN measurement the
 * robot already has.
 *
 * <p>Two rules keep it from lying, and both are the point of the class:
 *
 * <ul>
 *   <li><b>Never fight a real measurement.</b> Before publishing anything it checks whether {@code
 *       /sys/battery} already has a publisher, and if so stands down permanently for that boot.
 *   <li><b>Go silent rather than stale.</b> While the source is valid it publishes every loop; once
 *       the source has been invalid for {@link #STALE_GRACE_SEC} it <i>closes</i> the publisher. An
 *       NT4 topic lives exactly as long as its publishers, so the topic vanishes and the HAL falls
 *       back to 0.0 on its own. A frozen last-known 12.4 V would read as a healthy battery on a
 *       robot whose CAN bus died a minute ago; 0 V says the measurement is missing, which is true.
 * </ul>
 *
 * <p>This restores the battery <i>reading</i> only. Brownout is a separate matter — {@code
 * HAL_Set/GetBrownoutVoltage} are stubs returning {@code HAL_HANDLE_ERROR} in this WPILib alpha —
 * and publishing here neither arms nor changes it.
 */
public final class BatteryVoltageShim {
    /**
     * The OS-owned "system server", deliberately not the robot's own NT server on :5810. The HAL
     * reads the battery from this one.
     */
    private static final String SYSTEM_SERVER_HOST = "localhost";

    private static final int SYSTEM_SERVER_PORT = 6810;

    /** {@code ROBOT_BATTERY_VOLTAGE_PATH}: a bare double at the server root, in volts. */
    private static final String BATTERY_TOPIC = "/sys/battery";

    private static final String CLIENT_IDENTITY = "battery-shim";

    /**
     * How long to wait after connecting for the server to announce an existing publisher before
     * concluding there is none. Deciding late costs a second of 0 V on the dashboard; deciding
     * early means publishing over the OS's own measurement, so the wait is deliberately generous.
     */
    private static final double PROBE_SETTLE_SEC = 1.0;

    /** How long the source may stay invalid before the publisher is dropped. */
    private static final double STALE_GRACE_SEC = 1.0;

    /**
     * How old the freshest supply-voltage frame may be and still count as a measurement. Those
     * frames are requested at 100 Hz, so anything past this is a bus that stopped rather than
     * jitter.
     */
    private static final double MAX_SIGNAL_AGE_SEC = 0.5;

    /**
     * Below this, the reading is not a battery. Phoenix serves a 0.0 cache for a signal it has
     * never received, so a bus that never came up at all can look arbitrarily fresh while measuring
     * nothing.
     */
    private static final double MIN_PLAUSIBLE_VOLTS = 5.0;

    private enum Mode {
        /** Connecting, and waiting to see whether anything already owns the topic. */
        PROBING,
        /** Nobody else owns the topic; publishing while the source is valid. */
        ACTIVE,
        /** Something else owns the topic. Never publishes for the rest of this boot. */
        STOOD_DOWN,
        /** Simulation: there is no system server to shim, and the sim HAL has its own battery. */
        OFF
    }

    private final DoubleSupplier volts;
    private final BooleanSupplier valid;
    private final NetworkTableInstance nt;
    private final DoubleTopic topic;
    private final DoubleSubscriber subscriber;

    private Mode mode;
    private DoublePublisher publisher = null;
    private double connectedSec = Double.NaN;
    private double lastValidSec = 0.0;
    private double lastPublishedVolts = 0.0;

    /**
     * @param volts the pack voltage to publish, volts
     * @param valid whether {@code volts} is a live measurement this loop
     */
    public BatteryVoltageShim(DoubleSupplier volts, BooleanSupplier valid) {
        this.volts = volts;
        this.valid = valid;

        if (RobotBase.isSimulation()) {
            mode = Mode.OFF;
            nt = null;
            topic = null;
            subscriber = null;
            return;
        }

        // A private instance, never getDefault(): the default instance is the robot's own NT server
        // on :5810 that AdvantageKit and the dashboards live on, and starting a client on it would
        // take that server down.
        nt = NetworkTableInstance.create();
        nt.startClient(CLIENT_IDENTITY);
        nt.setServer(SYSTEM_SERVER_HOST, SYSTEM_SERVER_PORT);
        topic = nt.getDoubleTopic(BATTERY_TOPIC);
        // An NT4 client is only told about topics it subscribes to, so the stand-down probe cannot
        // see the OS daemon's publisher without this.
        subscriber = topic.subscribe(0.0);
        mode = Mode.PROBING;
    }

    /**
     * Wires the shim to {@link EnergyMonitor}, which already measures the pack as the maximum
     * TalonFX supply voltage at 100 Hz on its own thread. No new device handle and no new CAN
     * traffic: those frames are on the bus for energy logging either way.
     */
    public static BatteryVoltageShim forEnergyMonitor() {
        return new BatteryVoltageShim(
                EnergyMonitor::packVolts, BatteryVoltageShim::energyMonitorPackVoltsValid);
    }

    /**
     * Whether {@link EnergyMonitor#packVolts()} is a live measurement this loop: a fresh frame and
     * a plausible battery voltage. Shared with the battery gate so both read the pack the same way.
     */
    public static boolean energyMonitorPackVoltsValid() {
        return EnergyMonitor.packVoltsLatencySec() < MAX_SIGNAL_AGE_SEC
                && EnergyMonitor.packVolts() > MIN_PLAUSIBLE_VOLTS;
    }

    /** Call once per robot loop. */
    public void periodic() {
        switch (mode) {
            case PROBING -> probe();
            case ACTIVE -> publish();
            case STOOD_DOWN, OFF -> {}
        }

        Logger.recordOutput("Energy/Shim/Mode", mode.name());
        Logger.recordOutput("Energy/Shim/Publishing", publisher != null);
        Logger.recordOutput("Energy/Shim/Volts", publisher != null ? lastPublishedVolts : 0.0);
    }

    private void probe() {
        if (!nt.isConnected()) {
            // No server yet, so no announcement can have arrived and there is nothing to conclude.
            // The settle window only starts once there is somebody to hear from.
            connectedSec = Double.NaN;
            return;
        }
        if (Double.isNaN(connectedSec)) {
            connectedSec = Timer.getMonotonicTimestamp();
        }

        if (topic.exists()) {
            mode = Mode.STOOD_DOWN;
            System.out.printf(
                    "[battery] shim stood down: %s is already published (%.2f V)%n",
                    BATTERY_TOPIC, subscriber.get());
            return;
        }

        if (Timer.getMonotonicTimestamp() - connectedSec >= PROBE_SETTLE_SEC) {
            mode = Mode.ACTIVE;
            System.out.println(
                    "[battery] shim active: nothing publishes "
                            + BATTERY_TOPIC
                            + ", feeding it from the TalonFX supply voltage");
        }
    }

    private void publish() {
        double now = Timer.getMonotonicTimestamp();

        if (valid.getAsBoolean()) {
            lastValidSec = now;
            if (publisher == null) {
                publisher = topic.publish();
                System.out.println("[battery] source valid; publishing " + BATTERY_TOPIC);
            }
            lastPublishedVolts = volts.getAsDouble();
            publisher.set(lastPublishedVolts);
        } else if (publisher != null && now - lastValidSec > STALE_GRACE_SEC) {
            // Closing is the mechanism, not a cleanup: with the last publisher gone the topic stops
            // existing and the HAL's subscriber returns its 0.0 default, which is the honest answer
            // while the bus is down. Re-created above the moment the source comes back.
            publisher.close();
            publisher = null;
            lastPublishedVolts = 0.0;
            System.out.println(
                    "[battery] source invalid > "
                            + STALE_GRACE_SEC
                            + " s; released "
                            + BATTERY_TOPIC
                            + " (battery voltage reads 0 until it returns)");
        }
    }
}
