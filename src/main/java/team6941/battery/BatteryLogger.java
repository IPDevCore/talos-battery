// Copyright (c) 2026 Talos (FRC 6941, FRC 8810)
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package team6941.battery;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.StrictFollower;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.RobotState;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.concurrent.ArrayBlockingQueue;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkString;

/**
 * Battery/energy logger: the robot's logs carry the {@code /RealOutputs/Energy/*} and {@code
 * Battery/*} keys Talos-EnergyLab reads.
 *
 * <p>A daemon thread samples every registered Talon's supply voltage and supply current at {@link
 * #SAMPLE_HZ}, aggregates them into one (bus voltage, total current) pair per sample, and {@link
 * #periodic} drains those samples into the log once per robot loop. Currents are summed SIGNED:
 * regeneration is credited back, exactly as EnergyLab integrates it.
 *
 * <p>Logging only. It does not govern anything, and registration only RAISES signal frame rates
 * (never lowers one a control loop depends on). Usage: {@link #register} each Talon during
 * construction, {@link #start} once after all IO is built, {@link #periodic} every robot loop.
 */
public final class BatteryLogger {
  /** Sampler rate, and the CAN frame rate requested for the supply voltage/current pair. */
  public static final double SAMPLE_HZ = 100.0;

  /** Frame-rate floor for the per-motor velocity/position signals. */
  private static final double MOTOR_SIGNAL_HZ = 50.0;

  private static final int QUEUE_CAPACITY = 256;

  private static final Object lock = new Object();
  private static final List<Channel> channels = new ArrayList<>();
  private static final List<TalonFX> talons = new ArrayList<>();
  private static final NeutralOut neutral = new NeutralOut();
  private static final Map<String, List<BaseStatusSignal>> signalsByBus = new LinkedHashMap<>();

  // One {timestamp, vBus, iTotal} triple per entry so a dropped sample drops all three together.
  private static final ArrayBlockingQueue<double[]> sampleQueue =
      new ArrayBlockingQueue<>(QUEUE_CAPACITY);

  private static volatile Channel[] channelSnapshot = new Channel[0];
  private static volatile BaseStatusSignal[][] busGroups = new BaseStatusSignal[0][];
  private static Sampler sampler = null;

  private static volatile double packVolts = Double.NaN;
  private static volatile double packVoltsLatencySec = Double.POSITIVE_INFINITY;
  private static volatile double lastTotalAmps = Double.NaN;
  private static double lastQueuedSec = 0.0;

  // Per-enable accumulators: reset on the disabled -> enabled edge, summarized on the reverse edge.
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

  // Battery info as decided at the last disabled -> enabled edge ("" until the first enable).
  private static String enabledPackId = "";
  private static boolean enabledFresh = false;
  private static String enabledNote = "";

  private static boolean isPackIdMissing(String id) {
    String t = id == null ? "" : id.trim();
    return t.isEmpty() || t.equalsIgnoreCase("unknown");
  }

  // Whole-session totals (never reset), so a session summary does not depend on the last enable.
  private static double sessionAh = 0.0;
  private static double sessionWh = 0.0;

  // ---- battery status (pack identity and rest voltages, for the EnergyLab battery ledger)
  /**
   * Source of the pack identity. The gate alone writes Battery/PackId, Battery/FreshlyCharged and
   * Battery/EnabledPackId and owns the "choose a battery" alerts; this class only reads it.
   */
  private static BatteryGate gate = null;

  /** Free text for the ledger: charger, cart, anything unusual about this session. */
  private static final LoggedNetworkString sessionNote =
      new LoggedNetworkString("/Battery/Note", "");

  /** Current below which the pack is treated as resting. */
  private static final double REST_AMPS = 5.0;

  /** Rest voltage is averaged over this window and sampled this long after a disable. */
  private static final double REST_WINDOW_S = 1.0;

  private static final double AFTER_RUN_SETTLE_S = 3.0;

  private static double restSum = 0.0;
  private static int restCount = 0;
  private static double restWindowStartSec = Double.NaN;
  private static double restVolts = Double.NaN;
  private static double bootRestVolts = Double.NaN;
  private static double restVoltsBeforeRun = Double.NaN;
  private static double restVoltsAfterRun = Double.NaN;
  private static double disabledAtSec = Double.NaN;
  private static boolean afterRunPending = false;
  private static int runNumber = 0;

  private BatteryLogger() {}

  /** Requests a frame rate as a floor: raising is safe, lowering could starve a control loop. */
  private static void requestAtLeast(BaseStatusSignal signal, double hz) {
    if (signal.getAppliedUpdateFrequency() < hz) signal.setUpdateFrequency(hz);
  }

  /**
   * Registers a TalonFX under an EnergyLab channel name: {@code LF/drive}, {@code LF/steer} for the
   * swerve corners (LF/RF/LB/RB), {@code Mechanism} and {@code Mechanism/followerN} otherwise. Call
   * after the owning IO's {@code optimizeBusUtilization()}.
   */
  public static void register(String name, TalonFX motor) {
    var supplyVolts = motor.getSupplyVoltage();
    var supplyAmps = motor.getSupplyCurrent();
    var velocity = motor.getVelocity();
    var position = motor.getPosition();
    requestAtLeast(supplyVolts, SAMPLE_HZ);
    requestAtLeast(supplyAmps, SAMPLE_HZ);
    requestAtLeast(velocity, MOTOR_SIGNAL_HZ);
    requestAtLeast(position, MOTOR_SIGNAL_HZ);

    // Phoenix caches one StatusSignal per device+signal and the owning IO refreshes it from the
    // main thread; clone so the sampler thread owns its own copies.
    Channel channel =
        new Channel(
            name, supplyVolts.clone(), supplyAmps.clone(), velocity.clone(), position.clone());
    synchronized (lock) {
      channels.add(channel);
      talons.add(motor);
      // refreshAll rejects signals from mixed buses, so keep one array per bus.
      signalsByBus
          .computeIfAbsent(motor.getNetwork().getName(), k -> new ArrayList<>())
          .addAll(
              List.of(
                  channel.voltsSignal, channel.ampsSignal, channel.velSignal, channel.posSignal));
      rebuildSnapshots();
    }
  }

  /**
   * Sends {@link NeutralOut} to every registered Talon that is not following another, so its last
   * request is not resumed at the next enable. A follower is left alone: it keeps its Follower
   * binding and mirrors a leader that is itself neutral. Main thread only. Returns how many were
   * sent neutral.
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

  /** Raw pack voltage from the most recent sampler tick (max Talon supply voltage), or NaN. */
  public static double packVolts() {
    return packVolts;
  }

  /** Age of the freshest CAN frame behind {@link #packVolts()}, seconds; +inf before any sample. */
  public static double packVoltsLatencySec() {
    return packVoltsLatencySec;
  }

  /** Signed total Talon supply current from the latest sampler tick (enabled or not), or NaN. */
  public static double totalAmps() {
    return lastTotalAmps;
  }

  /** Most recent signed total current while enabled, or NaN before the first sample of a run. */
  public static double latestTotalAmps() {
    return haveLastSample ? lastSampleAmps : Double.NaN;
  }

  /** Charge drawn since the last enable edge, amp-hours. */
  public static double runAh() {
    return matchAh;
  }

  /** Energy drawn since the last enable edge, watt-hours. */
  public static double runWh() {
    return matchWh;
  }

  /** Lowest pack voltage since the last enable edge, or NaN before the first sample. */
  public static double runVMinVolts() {
    return Double.isFinite(vMinVolts) ? vMinVolts : Double.NaN;
  }

  /** Highest total current since the last enable edge. */
  public static double runPeakAmps() {
    return peakAmps;
  }

  /** Reads the pack identity from the battery gate. Call once, before {@link #periodic}. */
  public static void useGate(BatteryGate batteryGate) {
    gate = batteryGate;
  }

  /** Pack for this boot as decided by the battery gate ({@code UNKNOWN} without one). */
  public static String packId() {
    return gate == null ? BatteryPacks.UNKNOWN : gate.packId();
  }

  /** Latest disabled rest voltage (1 s mean at < 5 A), or NaN before the first one. */
  public static double restVolts() {
    return restVolts;
  }

  /** Rest voltage recorded just before the current/last run, or NaN. */
  public static double restVoltsBeforeRun() {
    return restVoltsBeforeRun;
  }

  /** Charge drawn while enabled since boot, amp-hours. */
  public static double sessionAh() {
    return sessionAh;
  }

  /** Drains the sampler queue into the log. Call once per robot loop. */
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
    double nowSec = RobotController.getFPGATime() / 1e6;
    updateRest(enabled, nowSec);
    if (enabled && !wasEnabled) {
      runNumber++;
      restVoltsBeforeRun = restVolts;
      restVoltsAfterRun = Double.NaN;
      afterRunPending = false;
      resetRun();
      matchStartSec = count > 0 ? timestamps[0] : RobotController.getFPGATime() / 1e6;
      // Freeze the battery as the gate decided it at the enable edge (it ran in disabledExit,
      // before
      // this): this, not a later choice, is the battery that ran this session.
      String decided = gate == null ? null : gate.enabledPackId();
      enabledPackId = decided != null ? decided : packId();
      enabledFresh = gate != null && gate.freshlyCharged();
      enabledNote = sessionNote.get();
      if (isPackIdMissing(enabledPackId)) {
        String msg = "BATTERY ID NOT SET at enable: this run cannot be attributed to a battery.";
        System.out.println(msg);
        DriverStation.reportWarning(msg, false);
      }
    }
    if (enabled) {
      for (int i = 0; i < count; i++) {
        if (haveLastSample) {
          double dt = timestamps[i] - lastSampleSec;
          // A stale queue prefix or a clock step must not produce a huge slab.
          if (dt > 0.0 && dt < 1.0) {
            double ah = 0.5 * (iTotal[i] + lastSampleAmps) * dt / 3600.0;
            double wh =
                0.5 * (vBus[i] * iTotal[i] + lastSampleVolts * lastSampleAmps) * dt / 3600.0;
            matchAh += ah;
            matchWh += wh;
            sessionAh += ah;
            sessionWh += wh;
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
    if (count > 0) powerWatts = vBus[count - 1] * iTotal[count - 1];
    if (!enabled && wasEnabled) {
      printSummary();
      disabledAtSec = nowSec;
      afterRunPending = true;
    }
    if (afterRunPending
        && !enabled
        && nowSec - disabledAtSec >= AFTER_RUN_SETTLE_S + REST_WINDOW_S) {
      restVoltsAfterRun = restVolts;
      afterRunPending = false;
    }
    wasEnabled = enabled;

    Logger.recordOutput("Energy/Timestamps", timestamps);
    Logger.recordOutput("Energy/VBusVolts", vBus);
    Logger.recordOutput("Energy/ITotalAmps", iTotal);
    Logger.recordOutput("Energy/MatchAh", matchAh);
    Logger.recordOutput("Energy/MatchWh", matchWh);
    Logger.recordOutput("Energy/SessionAh", sessionAh);
    Logger.recordOutput("Energy/SessionWh", sessionWh);
    Logger.recordOutput("Energy/PowerWatts", powerWatts);
    Logger.recordOutput("Energy/PeakAmps", peakAmps);
    Logger.recordOutput("Energy/PeakAmpsTimeSec", peakAmpsSec);
    Logger.recordOutput("Energy/VMinVolts", Double.isFinite(vMinVolts) ? vMinVolts : 0.0);
    Logger.recordOutput("Energy/VMinTimeSec", vMinSec);
    Logger.recordOutput("Energy/PackVolts", packVolts);
    Logger.recordOutput("Energy/PackVoltsLatencySec", packVoltsLatencySec);
    Logger.recordOutput("Energy/SamplesThisLoop", count);
    // Battery/PackId, Battery/FreshlyCharged and Battery/EnabledPackId are written by BatteryGate.
    boolean missing = isPackIdMissing(packId());
    Logger.recordOutput("Battery/EnabledFreshlyCharged", enabledFresh);
    Logger.recordOutput("Battery/EnabledNote", enabledNote);
    Logger.recordOutput("Battery/EnabledPackIdMissing", isPackIdMissing(enabledPackId));
    Logger.recordOutput("Battery/PackIdMissing", missing);
    Logger.recordOutput("Battery/Note", sessionNote.get());
    Logger.recordOutput("Battery/RestVolts", restVolts);
    Logger.recordOutput("Battery/BootRestVolts", bootRestVolts);
    Logger.recordOutput("Battery/RunNumber", runNumber);
    Logger.recordOutput("Battery/RestVoltsBeforeRun", restVoltsBeforeRun);
    Logger.recordOutput("Battery/RestVoltsAfterRun", restVoltsAfterRun);
    Logger.recordOutput("Battery/RunAh", matchAh);
    Logger.recordOutput("Battery/RunWh", matchWh);
    Logger.recordOutput(
        "Battery/RunVMinVolts", Double.isFinite(vMinVolts) ? vMinVolts : Double.NaN);
    Logger.recordOutput("Battery/RunPeakAmps", peakAmps);
    Logger.recordOutput("Battery/SessionAh", sessionAh);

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

  /**
   * Rest voltage: the mean pack voltage over {@link #REST_WINDOW_S} while disabled and drawing
   * under {@link #REST_AMPS}. Not updated while enabled, so the value at the enable edge is the
   * pre-run rest voltage; the post-run value is taken once the pack has settled after a disable.
   */
  private static void updateRest(boolean enabled, double nowSec) {
    double v = packVolts;
    double i = lastTotalAmps;
    boolean resting =
        !enabled
            && Double.isFinite(v)
            && v > 1.0
            && Double.isFinite(i)
            && Math.abs(i) < REST_AMPS
            && packVoltsLatencySec < 0.5
            && (Double.isNaN(disabledAtSec) || nowSec - disabledAtSec >= AFTER_RUN_SETTLE_S);
    if (!resting) {
      restSum = 0.0;
      restCount = 0;
      restWindowStartSec = Double.NaN;
      return;
    }
    if (Double.isNaN(restWindowStartSec)) restWindowStartSec = nowSec;
    restSum += v;
    restCount++;
    if (nowSec - restWindowStartSec >= REST_WINDOW_S && restCount > 0) {
      restVolts = restSum / restCount;
      if (Double.isNaN(bootRestVolts)) bootRestVolts = restVolts;
      restSum = 0.0;
      restCount = 0;
      restWindowStartSec = nowSec;
    }
  }

  private static void resetRun() {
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
        "BatteryLogger[%s run %d]: %.2f Ah / %.1f Wh, peak %.0f A @T+%.1fs, Vmin %.2f V @T+%.1fs%n",
        packId(),
        runNumber,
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
    // FPGA time minus mean CAN latency, the same approximation the odometry thread uses.
    double timestamp = RobotController.getFPGATime() / 1e6;
    if (latencyCount > 0) timestamp -= totalLatency / latencyCount;
    // Keep the published timebase strictly increasing despite latency jitter.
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
    packVolts = vBus;
    packVoltsLatencySec = freshestVoltsAge;
    lastTotalAmps = iTotal;
    // A full queue means the main loop stopped draining; dropping the whole triple is correct.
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
      return voltsSignal != null ? voltsSignal.getValueAsDouble() : voltsSupplier.getAsDouble();
    }

    double amps() {
      return ampsSignal != null ? ampsSignal.getValueAsDouble() : ampsSupplier.getAsDouble();
    }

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
      setName("BatteryLogger");
      setDaemon(true);
    }

    @Override
    public void run() {
      // Normal priority on the RoboRIO: this thread only logs, and a real-time sampler would
      // compete
      // with the 50 Hz robot loop whose stalls we are already fighting.
      long periodMicros = (long) (1e6 / SAMPLE_HZ);
      long nextDeadline = RobotController.getFPGATime() + periodMicros;
      while (true) {
        long remainingMicros = nextDeadline - RobotController.getFPGATime();
        if (remainingMicros > 0) {
          try {
            Thread.sleep(remainingMicros / 1000L, (int) (remainingMicros % 1000L) * 1000);
          } catch (InterruptedException e) {
            return;
          }
        } else if (Thread.interrupted()) {
          return;
        }
        sampleOnce();
        nextDeadline += periodMicros;
        // A stall must not become a burst of catch-up samples: re-phase from now.
        long nowMicros = RobotController.getFPGATime();
        if (nowMicros - nextDeadline > periodMicros) nextDeadline = nowMicros + periodMicros;
      }
    }
  }
}
