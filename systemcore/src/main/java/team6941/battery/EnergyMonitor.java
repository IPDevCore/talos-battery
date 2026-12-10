package team6941.battery;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.StrictFollower;
import com.ctre.phoenix6.hardware.TalonFX;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.concurrent.ArrayBlockingQueue;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.driverstation.RobotState;
import org.wpilib.system.RobotController;
import org.wpilib.system.Threads;

/**
 * Thin battery/energy logger. Samples every registered channel's supply voltage and supply current
 * on one dedicated daemon thread, aggregates them into a bus voltage / total current pair per
 * sample, and drains those samples into the AdvantageKit log once per robot loop.
 *
 * <p>Deliberately dumb: it records what the battery did, it does not model, fit, or govern
 * anything. Registration is additive from the IO layer, so any mechanism that constructs a TalonFX
 * shows up here for free.
 *
 * <p>Usage: call {@link #register} for every channel during construction, {@link #start} once after
 * all IO is built, and {@link #periodic} every robot loop.
 */
public final class EnergyMonitor {
    /** Sampler rate, and the CAN frame rate requested for the supply voltage/current pair. */
    private static double sampleHz = 100.0;

    /** CAN frame rate requested for the per-motor velocity/position signals. */
    private static double motorSignalHz = 50.0;

    private static final int QUEUE_CAPACITY = 256;

    private static final Object lock = new Object();
    private static final List<Channel> channels = new ArrayList<>();
    private static final List<TalonFX> talons = new ArrayList<>();
    private static final NeutralOut neutral = new NeutralOut();
    private static final Map<String, List<BaseStatusSignal>> signalsByBus = new LinkedHashMap<>();

    // One {timestamp, vBus, iTotal} triple per entry, deliberately not three parallel queues of
    // doubles: on a full queue a drain can free a slot in one queue and not the others, so the
    // timestamp offer would land while the voltage and current offers drop, desyncing the three
    // streams permanently. One entry per sample makes a drop take the whole sample.
    private static final ArrayBlockingQueue<double[]> sampleQueue =
            new ArrayBlockingQueue<>(QUEUE_CAPACITY);

    private static volatile Channel[] channelSnapshot = new Channel[0];
    private static volatile BaseStatusSignal[][] busGroups = new BaseStatusSignal[0][];
    private static Sampler sampler = null;

    // Raw sampler output, written on the sampler thread and read from the main loop. Separate from
    // the match accumulators below because those are deliberately gated on enabled, and a battery
    // reading is not: it matters most on a disabled robot sitting on the cart.
    private static volatile double packVolts = Double.NaN;
    private static volatile double packVoltsLatencySec = Double.POSITIVE_INFINITY;

    // Timestamp of the last sample offered to the queue. Sampler thread only, never read elsewhere.
    private static double lastQueuedSec = 0.0;

    // Match accumulators. Reset on the disabled -> enabled edge, summarized on the reverse edge.
    private static boolean wasEnabled = false;
    private static boolean haveLastSample = false;
    private static double matchStartSec = 0.0;
    private static double lastSampleSec = 0.0;
    private static double lastSampleAmps = 0.0;
    private static double lastSampleVolts = 0.0;
    private static double matchAh = 0.0;
    private static double matchWh = 0.0;
    private static double powerWatts = 0.0;
    private static double peakAmps = 0.0;
    private static double peakAmpsSec = 0.0;
    private static double vMinVolts = Double.POSITIVE_INFINITY;
    private static double vMinSec = 0.0;
    private static boolean motorNamesLogged = false;

    private EnergyMonitor() {}

    /** Sampler rate in Hz. Call before any {@link #register}, which uses it as the frame rate. */
    public static void setSampleHz(double hz) {
        sampleHz = hz;
    }

    /** Frame rate in Hz requested for the per-motor velocity/position signals. */
    public static void setMotorSignalHz(double hz) {
        motorSignalHz = hz;
    }

    /**
     * Registers a TalonFX. Update frequencies are set here, deliberately after the caller's {@code
     * optimizeBusUtilization()}: explicitly requested frequencies survive optimization, so this
     * also un-silences the supply frames of follower motors.
     */
    /**
     * Requests a frame rate as a FLOOR: if the signal is already refreshing at least this fast for
     * someone else, leave it alone. Raising is safe, lowering is not — the other consumer may be a
     * control law that cannot see the staleness it would inherit.
     */
    private static void requestAtLeast(BaseStatusSignal signal, double hz) {
        if (signal.getAppliedUpdateFrequency() < hz) {
            signal.setUpdateFrequency(hz);
        }
    }

    public static void register(String name, TalonFX motor) {
        var supplyVolts = motor.getSupplyVoltage();
        var supplyAmps = motor.getSupplyCurrent();
        var velocity = motor.getVelocity();
        var position = motor.getPosition();

        // Supply voltage and supply current share one frame, so they cost one frame rate together.
        //
        // requestAtLeast, NOT setUpdateFrequency: energy logging is a passenger on these signals,
        // never their owner. Phoenix caches one StatusSignal per device+signal, so a bare
        // setUpdateFrequency here REPLACES whatever the owning IO asked for — and because
        // register()
        // runs after the module IO configures its motors, energy logging was silently pulling the
        // drive control signals back down to its own rates. Asking for a floor instead of a value
        // keeps this class useful on motors nobody else configures without ever slowing one that
        // something faster depends on.
        requestAtLeast(supplyVolts, sampleHz);
        requestAtLeast(supplyAmps, sampleHz);
        requestAtLeast(velocity, motorSignalHz);
        requestAtLeast(position, motorSignalHz);

        // Phoenix caches one StatusSignal instance per device+signal, and the owning IO class
        // refreshes those from the main thread. Clone so the sampler thread owns its own copies.
        Channel channel =
                new Channel(
                        name,
                        supplyVolts.clone(),
                        supplyAmps.clone(),
                        velocity.clone(),
                        position.clone());

        synchronized (lock) {
            channels.add(channel);
            talons.add(motor);
            // refreshAll rejects signals from mixed buses, so keep one array per bus. The bus comes
            // from the device, not from the caller: followers may live on a different bus.
            List<BaseStatusSignal> busSignals =
                    signalsByBus.computeIfAbsent(
                            motor.getNetwork().getName(), k -> new ArrayList<>());
            busSignals.add(channel.voltsSignal);
            busSignals.add(channel.ampsSignal);
            busSignals.add(channel.velSignal);
            busSignals.add(channel.posSignal);
            rebuildSnapshots();
        }
    }

    /**
     * Sends {@link NeutralOut} to every registered Talon that is not following another, so its
     * last request is not resumed at the next enable. A follower is left alone: it keeps its
     * Follower binding and mirrors a leader that is itself neutral. Main thread only. Returns how
     * many were sent neutral.
     */
    public static int neutralRegistered() {
        List<TalonFX> copy;
        synchronized (lock) {
            copy = List.copyOf(talons);
        }
        int sent = 0;
        for (TalonFX talon : copy) {
            ControlRequest applied = talon.getAppliedControl();
            if (applied instanceof Follower || applied instanceof StrictFollower) {
                continue;
            }
            talon.setControl(neutral);
            sent++;
        }
        return sent;
    }

    /** Number of registered Talons. */
    public static int registeredTalons() {
        synchronized (lock) {
            return talons.size();
        }
    }

    /** Registers a channel backed by plain suppliers, for simulation and tests. */
    public static void register(
            String name,
            DoubleSupplier supplyVolts,
            DoubleSupplier supplyAmps,
            DoubleSupplier velRps,
            DoubleSupplier posRot) {
        Channel channel = new Channel(name, supplyVolts, supplyAmps, velRps, posRot);
        synchronized (lock) {
            channels.add(channel);
            rebuildSnapshots();
        }
    }

    /** Starts the sampler thread. No-op when nothing is registered or when already started. */
    public static void start() {
        synchronized (lock) {
            if (sampler != null || channels.isEmpty()) return;
            sampler = new Sampler();
            sampler.start();
        }
    }

    /**
     * Most recent total pack current, amperes, or NaN before the first sample of a run.
     *
     * <p>Updated from {@link #periodic()} while enabled, so a consumer on the main loop reads a
     * value from this same tick. NaN rather than zero before the first sample: a governor that
     * cannot see the pack must know it cannot, not be told the robot is drawing nothing.
     */
    public static double latestTotalAmps() {
        return haveLastSample ? lastSampleAmps : Double.NaN;
    }

    /**
     * Most recent pack voltage, volts, or NaN before the first sample of a run.
     *
     * <p>Sampled as the max TalonFX supply voltage across the registered channels, so it reads the
     * true battery even when the controller itself is fed through a DC-DC converter and its own
     * battery sense reads nothing. Same freshness and NaN doctrine as {@link #latestTotalAmps()}: a
     * governor that cannot see the pack must know it cannot.
     */
    public static double latestPackVolts() {
        return haveLastSample ? lastSampleVolts : Double.NaN;
    }

    /**
     * Pack voltage from the most recent sampler tick, volts, or NaN before the first sample.
     *
     * <p>{@link #latestPackVolts()} is the drained-and-integrated view and only advances while
     * enabled, because its consumer is the enabled-only drive limiter. This is the raw sampler
     * output, for consumers that must read the battery on a disabled robot.
     */
    public static double packVolts() {
        return packVolts;
    }

    /**
     * Age of the freshest CAN frame behind {@link #packVolts()}, seconds, or +inf before the first
     * sample.
     *
     * <p>The voltage alone cannot say whether the bus is alive: Phoenix serves the last received
     * value forever, so a dead bus reads as a frozen voltage and not as an error. This is the
     * separate fact a consumer needs to tell a real 12.4 V from a 12.4 V the bus stopped updating a
     * minute ago. How old is too old is the consumer's policy, not this class's.
     */
    public static double packVoltsLatencySec() {
        return packVoltsLatencySec;
    }

    /** Drains the sampler queues into the log. Call once per robot loop. */
    public static void periodic() {
        Channel[] chans = channelSnapshot;
        if (chans.length == 0) return;

        List<double[]> drained = new ArrayList<>(sampleQueue.size());
        sampleQueue.drainTo(drained);
        int count = drained.size();
        double[] timestamps = new double[count];
        double[] vBus = new double[count];
        double[] iTotal = new double[count];
        for (int i = 0; i < count; i++) {
            double[] sample = drained.get(i);
            timestamps[i] = sample[0];
            vBus[i] = sample[1];
            iTotal[i] = sample[2];
        }

        boolean enabled = RobotState.isEnabled();
        if (enabled && !wasEnabled) {
            resetMatch();
            matchStartSec = count > 0 ? timestamps[0] : RobotController.getMonotonicTime() / 1e6;
        }

        if (enabled) {
            for (int i = 0; i < count; i++) {
                if (haveLastSample) {
                    double dt = timestamps[i] - lastSampleSec;
                    // Guard against a stale queue prefix or a clock step producing a huge slab.
                    if (dt > 0.0 && dt < 1.0) {
                        matchAh += 0.5 * (iTotal[i] + lastSampleAmps) * dt / 3600.0;
                        matchWh +=
                                0.5
                                        * (vBus[i] * iTotal[i] + lastSampleVolts * lastSampleAmps)
                                        * dt
                                        / 3600.0;
                    }
                }
                lastSampleSec = timestamps[i];
                lastSampleAmps = iTotal[i];
                lastSampleVolts = vBus[i];
                haveLastSample = true;

                if (iTotal[i] > peakAmps) {
                    peakAmps = iTotal[i];
                    peakAmpsSec = timestamps[i];
                }
                if (vBus[i] < vMinVolts) {
                    vMinVolts = vBus[i];
                    vMinSec = timestamps[i];
                }
            }
        }
        if (count > 0) {
            powerWatts = vBus[count - 1] * iTotal[count - 1];
        }
        if (!enabled && wasEnabled) {
            printSummary();
        }
        wasEnabled = enabled;

        Logger.recordOutput("Energy/Timestamps", timestamps);
        Logger.recordOutput("Energy/VBusVolts", vBus);
        Logger.recordOutput("Energy/ITotalAmps", iTotal);
        Logger.recordOutput("Energy/MatchAh", matchAh);
        Logger.recordOutput("Energy/MatchWh", matchWh);
        Logger.recordOutput("Energy/PowerWatts", powerWatts);
        Logger.recordOutput("Energy/PeakAmps", peakAmps);
        Logger.recordOutput("Energy/PeakAmpsTimeSec", peakAmpsSec);
        Logger.recordOutput("Energy/VMinVolts", Double.isFinite(vMinVolts) ? vMinVolts : 0.0);
        Logger.recordOutput("Energy/VMinTimeSec", vMinSec);

        if (!motorNamesLogged) {
            String[] names = new String[chans.length];
            for (int i = 0; i < chans.length; i++) names[i] = chans[i].name;
            Logger.recordOutput("Energy/MotorNames", names);
            motorNamesLogged = true;
        }
        // No refresh here: the sampler already refreshed these signals this cycle.
        double[] motorVolts = new double[chans.length];
        double[] motorAmps = new double[chans.length];
        double[] motorVel = new double[chans.length];
        double[] motorPos = new double[chans.length];
        for (int i = 0; i < chans.length; i++) {
            motorVolts[i] = chans[i].volts();
            motorAmps[i] = chans[i].amps();
            motorVel[i] = chans[i].velocityRps();
            motorPos[i] = chans[i].positionRot();
        }
        Logger.recordOutput("Energy/MotorSupplyVolts", motorVolts);
        Logger.recordOutput("Energy/MotorSupplyAmps", motorAmps);
        Logger.recordOutput("Energy/MotorVelRPS", motorVel);
        Logger.recordOutput("Energy/MotorPosRot", motorPos);
    }

    private static void resetMatch() {
        haveLastSample = false;
        matchAh = 0.0;
        matchWh = 0.0;
        peakAmps = 0.0;
        peakAmpsSec = 0.0;
        vMinVolts = Double.POSITIVE_INFINITY;
        vMinSec = 0.0;
    }

    private static void printSummary() {
        System.out.printf(
                "EnergyMonitor: %.2f Ah / %.1f Wh, peak %.0f A @T+%.1fs, Vmin %.2f V @T+%.1fs%n",
                matchAh,
                matchWh,
                peakAmps,
                peakAmpsSec - matchStartSec,
                Double.isFinite(vMinVolts) ? vMinVolts : 0.0,
                vMinSec - matchStartSec);
    }

    /** Rebuilds the lock-free views the sampler and periodic read. Call under {@code lock}. */
    private static void rebuildSnapshots() {
        channelSnapshot = channels.toArray(new Channel[0]);
        BaseStatusSignal[][] groups = new BaseStatusSignal[signalsByBus.size()][];
        int i = 0;
        for (List<BaseStatusSignal> busSignals : signalsByBus.values()) {
            groups[i++] = busSignals.toArray(new BaseStatusSignal[0]);
        }
        busGroups = groups;
    }

    private static void sampleOnce() {
        BaseStatusSignal[][] groups = busGroups;
        Channel[] chans = channelSnapshot;
        if (chans.length == 0) return;

        double totalLatency = 0.0;
        int latencyCount = 0;
        for (BaseStatusSignal[] group : groups) {
            if (group.length == 0) continue;
            BaseStatusSignal.refreshAll(group);
            for (BaseStatusSignal signal : group) {
                totalLatency += signal.getTimestamp().getLatency();
                latencyCount++;
            }
        }

        // Phoenix timestamps are not FPGA-compatible; FPGA now minus mean CAN latency is the
        // same approximation the odometry thread uses. Supplier channels contribute no latency.
        double timestamp = RobotController.getMonotonicTime() / 1e6;
        if (latencyCount > 0) {
            timestamp -= totalLatency / latencyCount;
        }

        // Subtracting a jittering latency estimate can land a sample behind its predecessor once
        // deadline pacing holds the period tight: measured a few tens of microseconds backwards,
        // ~2 per minute. The integrators already drop those, but the timebase itself is published,
        // so keep it strictly increasing for downstream consumers.
        timestamp = Math.max(timestamp, lastQueuedSec + 1e-6);
        lastQueuedSec = timestamp;

        double vBus = 0.0;
        double iTotal = 0.0;
        double freshestVoltsAge = Double.POSITIVE_INFINITY;
        for (Channel channel : chans) {
            vBus = Math.max(vBus, channel.volts());
            iTotal += channel.amps();
            freshestVoltsAge = Math.min(freshestVoltsAge, channel.voltsAgeSec());
        }

        // The freshest channel, not the mean: every device on the bus senses the same battery, so
        // one still reporting is enough to make the maximum a live reading, and all of them aging
        // out together is what a dropped bus looks like from here.
        packVolts = vBus;
        packVoltsLatencySec = freshestVoltsAge;

        // Dropping on a full queue is fine: periodic drains every loop, so a full queue means the
        // main loop already stopped consuming and the samples are worthless anyway. The whole
        // triple drops together, so the three streams can never fall out of step.
        sampleQueue.offer(new double[] {timestamp, vBus, iTotal});
    }

    /** One channel: either four Phoenix signals or four plain suppliers, never a mix. */
    private static final class Channel {
        private final String name;
        private final BaseStatusSignal voltsSignal;
        private final BaseStatusSignal ampsSignal;
        private final BaseStatusSignal velSignal;
        private final BaseStatusSignal posSignal;
        private final DoubleSupplier voltsSupplier;
        private final DoubleSupplier ampsSupplier;
        private final DoubleSupplier velSupplier;
        private final DoubleSupplier posSupplier;

        Channel(
                String name,
                BaseStatusSignal voltsSignal,
                BaseStatusSignal ampsSignal,
                BaseStatusSignal velSignal,
                BaseStatusSignal posSignal) {
            this.name = name;
            this.voltsSignal = voltsSignal;
            this.ampsSignal = ampsSignal;
            this.velSignal = velSignal;
            this.posSignal = posSignal;
            this.voltsSupplier = null;
            this.ampsSupplier = null;
            this.velSupplier = null;
            this.posSupplier = null;
        }

        Channel(
                String name,
                DoubleSupplier voltsSupplier,
                DoubleSupplier ampsSupplier,
                DoubleSupplier velSupplier,
                DoubleSupplier posSupplier) {
            this.name = name;
            this.voltsSignal = null;
            this.ampsSignal = null;
            this.velSignal = null;
            this.posSignal = null;
            this.voltsSupplier = voltsSupplier;
            this.ampsSupplier = ampsSupplier;
            this.velSupplier = velSupplier;
            this.posSupplier = posSupplier;
        }

        double volts() {
            return voltsSignal != null
                    ? voltsSignal.getValueAsDouble()
                    : voltsSupplier.getAsDouble();
        }

        double amps() {
            return ampsSignal != null ? ampsSignal.getValueAsDouble() : ampsSupplier.getAsDouble();
        }

        /**
         * Age of the last supply-voltage frame, seconds; zero for suppliers, which cannot stale.
         */
        double voltsAgeSec() {
            return voltsSignal != null ? voltsSignal.getTimestamp().getLatency() : 0.0;
        }

        double velocityRps() {
            return velSignal != null ? velSignal.getValueAsDouble() : velSupplier.getAsDouble();
        }

        double positionRot() {
            return posSignal != null ? posSignal.getValueAsDouble() : posSupplier.getAsDouble();
        }
    }

    private static final class Sampler extends Thread {
        Sampler() {
            setName("EnergyMonitor");
            setDaemon(true);
        }

        @Override
        public void run() {
            // DO NOT COPY UNLESS YOU UNDERSTAND THE CONSEQUENCES
            // https://docs.advantagekit.org/getting-started/template-projects/spark-swerve-template#real-time-thread-priority
            // 2027 dropped the realTime flag from setCurrentThreadPriority.
            Threads.setCurrentThreadPriority(1);

            // Deadline pacing, not a fixed sleep. Sleeping a whole period after every sampleOnce()
            // makes the true cycle period + work, which measured 91.7 Hz against a designed 100 on
            // the robot. Sleeping only to the next deadline keeps the mean rate on target.
            long periodMicros = (long) (1e6 / sampleHz);
            long nextDeadline = RobotController.getMonotonicTime() + periodMicros;

            while (true) {
                long remainingMicros = nextDeadline - RobotController.getMonotonicTime();
                if (remainingMicros > 0) {
                    try {
                        Thread.sleep(
                                remainingMicros / 1000L, (int) (remainingMicros % 1000L) * 1000);
                    } catch (InterruptedException e) {
                        return;
                    }
                } else if (Thread.interrupted()) {
                    // The sleep is what normally observes an interrupt; while running behind there
                    // is no sleep, so check explicitly or the thread could never be stopped.
                    return;
                }

                sampleOnce();

                // Re-read sampleHz every cycle so setSampleHz still takes effect after start().
                periodMicros = (long) (1e6 / sampleHz);
                nextDeadline += periodMicros;

                // A stall must not become a burst of catch-up samples: once more than one period
                // behind, abandon the missed slots and re-phase from now.
                long nowMicros = RobotController.getMonotonicTime();
                if (nowMicros - nextDeadline > periodMicros) {
                    nextDeadline = nowMicros + periodMicros;
                }
            }
        }
    }
}
