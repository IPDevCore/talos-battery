// Copyright (c) 2026 Talos (FRC 6941, FRC 8810)
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package team6941.battery;

import edu.wpi.first.networktables.NetworkTableEvent;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StringPublisher;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.RobotState;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.Subsystem;
import java.lang.reflect.Field;
import java.time.Instant;
import java.util.Collection;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.Set;
import java.util.function.Supplier;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.inputs.LoggableInputs;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

/**
 * Battery gate: someone names the pack in the robot before it may move, so every run is
 * attributed to a battery.
 *
 * <p>Off the field:
 *
 * <ul>
 *   <li>A dashboard chooser {@code /SmartDashboard/Battery} (Elastic) offers B01..B10 and {@value
 *       BatteryPacks#NOTEST_LABEL}, with no default, reset at every boot.
 *   <li>Until a choice is made, a hold command owns every subsystem it was given and refuses any
 *       command that needs one of them ({@link Command.InterruptionBehavior#kCancelIncoming}): the
 *       autonomous command, default commands and button bindings do not run. Each loop it calls the
 *       robot's {@code stopAll}, so a Talon's last request from before is overwritten with a stop
 *       and is never resumed at the enable.
 *   <li>The hold is put in place while disabled, so it already owns the subsystems when {@code
 *       autonomousInit()/teleopInit()} schedule their commands. Whether an enable is held is
 *       decided at that enable and kept until disable: a choice made while enabled applies at the
 *       next disable.
 * </ul>
 *
 * <p>With an FMS attached (any FMS, also a shop's own) nothing is ever held, and the pack is the
 * chooser value, else the one saved on the robot, else {@code UNKNOWN}.
 *
 * <p>What it does not stop: code that sets a motor outside a command that requires its subsystem
 * (a command with no requirements, a subsystem's own {@code periodic()}). Keep motor output in
 * commands that require their subsystem.
 *
 * <p>Wiring: extend {@link GatedLoggedRobot} instead of {@code LoggedRobot}, which builds and runs
 * the gate. By hand instead: construct it after the subsystems exist and call {@link #periodic()}
 * in {@code robotPeriodic()} before {@code CommandScheduler.getInstance().run()}.
 */
public final class BatteryGate {
  /** Chooser key: {@code SmartDashboard.putData("Battery", ...)}, topics under it. */
  public static final String CHOOSER_KEY = "Battery";

  /**
   * Where the AdvantageKit 26 chooser (a WPILib SendableChooser) listens and Elastic writes. Only
   * the dashboard publishes it otherwise; the robot's chooser just subscribes.
   */
  static final String SELECTED_TOPIC = "/SmartDashboard/" + CHOOSER_KEY + "/selected";

  /** Not an option: the chooser reads it as nothing chosen. */
  static final String RESET_VALUE = "none";

  /** After boot, a dashboard connecting, or a rejected value, chooser changes are ignored. */
  static final double QUIET_SECONDS = 3.0;

  /** Disabled samples averaged into the rest voltage: 0.5 s at 50 Hz. */
  static final int REST_SAMPLES = 25;

  private final boolean replay;
  private final List<String> packs;
  private final PackStore store;
  private final LoggedDashboardChooser<String> chooser;
  private final Inputs inputs = new Inputs();
  private final StringPublisher resetPublisher;
  private final Runnable stop;
  private final Supplier<? extends Collection<Subsystem>> requirements;
  private Command hold;
  private Set<Subsystem> holdRequirements = Set.of();

  private final double[] restRing = new double[REST_SAMPLES];
  private int restCount = 0;
  private int restNext = 0;

  private volatile long lastConnectNanos = 0;
  private long firstPeriodicNanos = 0;
  private long lastRejectNanos = 0;
  private BatteryGateLogic logic;
  private boolean wasEnabled = false;
  private String lastPrintedReason = "";

  private final Alert heldAlert =
      new Alert(
          "Battery gate: robot held, motors stopped. Disable, choose the battery in Elastic, enable"
              + " again.",
          AlertType.kError);
  private final Alert chooseAlert =
      new Alert(
          "Choose the battery (Battery: B01-B10 or "
              + BatteryPacks.NOTEST_LABEL
              + ") in Elastic before enabling.",
          AlertType.kWarning);
  private final Alert pendingAlert = new Alert("", AlertType.kInfo);

  /**
   * B01..B10, saved at {@link PackStore#defaultPath()}.
   *
   * @param stopAll stops every motor the subsystems own; called each loop while held
   * @param subsystems every subsystem with a motor, so nothing that needs one can run while held
   */
  public BatteryGate(Runnable stopAll, Subsystem... subsystems) {
    this(
        BatteryPacks.defaultPacks(),
        new PackStore(PackStore.defaultPath(), BatteryPacks.defaultPacks()),
        stopAll,
        subsystems);
  }

  public BatteryGate(
      List<String> packs, PackStore store, Runnable stopAll, Subsystem... subsystems) {
    this(packs, store, stopAll, fixed(subsystems));
    if (subsystems.length == 0) {
      throw new IllegalArgumentException("BatteryGate needs the robot's subsystems to hold");
    }
  }

  /**
   * @param stop stops the motors; called each loop while held
   * @param requirements the subsystems to hold, read again each loop (a subsystem registered
   *     later is held from then on), for example {@link #registeredSubsystems()}
   */
  public BatteryGate(
      List<String> packs,
      PackStore store,
      Runnable stop,
      Supplier<? extends Collection<Subsystem>> requirements) {
    this.replay = Logger.hasReplaySource();
    this.packs = List.copyOf(packs);
    this.store = store;
    this.stop = Objects.requireNonNull(stop, "stop");
    this.requirements = Objects.requireNonNull(requirements, "requirements");

    chooser = new LoggedDashboardChooser<>(CHOOSER_KEY);
    for (String pack : this.packs) {
      chooser.addOption(pack, pack);
    }
    chooser.addOption(BatteryPacks.NOTEST_LABEL, BatteryPacks.NOTEST);

    if (replay) {
      resetPublisher = null;
      logic = null; // built from the logged inputs on the first loop
      return;
    }

    NetworkTableInstance nt = NetworkTableInstance.getDefault();
    // Elastic re-sends its last selection when it reconnects. A value already on the topic
    // makes it show "none" instead; QUIET_SECONDS covers a re-send that arrives anyway.
    resetPublisher = nt.getStringTopic(SELECTED_TOPIC).publish();
    resetPublisher.set(RESET_VALUE);
    nt.addConnectionListener(
        false,
        event -> {
          if (event.is(NetworkTableEvent.Kind.kConnected)) {
            lastConnectNanos = System.nanoTime();
          }
        });

    inputs.persisted = store.read().orElse("");
    // Usually false here (the Driver Station data is first read by the robot loop); the loop
    // picks an FMS up long before any enable.
    inputs.fmsAtBoot = DriverStation.isFMSAttached();
    logic = new BatteryGateLogic(this.packs, emptyToNull(inputs.persisted), inputs.fmsAtBoot);
    print("boot: saved=" + (inputs.persisted.isEmpty() ? "none" : inputs.persisted));
    // Fail closed from here to the first loop: a program that starts enabled off the field holds
    // before its first autonomousInit()/teleopInit() can schedule anything.
    applyHold();
  }

  /** Call in {@code robotPeriodic()}, before the command scheduler runs. */
  public void periodic() {
    long now = System.nanoTime();
    if (firstPeriodicNanos == 0) {
      firstPeriodicNanos = now;
    }
    if (!replay) {
      readInputs(now);
    }
    Logger.processInputs("BatteryGate", inputs);
    if (logic == null) {
      logic = new BatteryGateLogic(packs, emptyToNull(inputs.persisted), inputs.fmsAtBoot);
    }

    boolean enabled = RobotState.isEnabled();
    if (!enabled) {
      restRing[restNext] = inputs.volts;
      restNext = (restNext + 1) % REST_SAMPLES;
      restCount = Math.min(restCount + 1, REST_SAMPLES);
    } else {
      restCount = 0;
      restNext = 0;
    }

    String choiceBefore = logic.choice();
    int rejectedBefore = logic.rejectedChoices();
    logic.update(snapshot());
    if (logic.rejectedChoices() != rejectedBefore) {
      lastRejectNanos = now;
      print("ignored a chooser value re-sent before a person could have chosen it");
    }
    if (logic.choice() != null && !logic.choice().equals(choiceBefore)) {
      print(
          String.format(
              "chosen %s, rest %.2f V, freshly charged %b",
              logic.choice(), logic.restVoltsAtChoice(), logic.freshlyCharged()));
    }

    if (!replay) {
      if (logic.takeResetRequest()) {
        resetPublisher.set(RESET_VALUE);
      }
      String save = logic.takeToPersist();
      if (save != null) {
        store.write(
            save,
            String.format("chosen %s, rest %.2f V", Instant.now(), logic.restVoltsAtChoice()));
      }
    }

    if (enabled && !wasEnabled) {
      onEnableEdge();
    }
    wasEnabled = enabled;

    applyHold();
    log();
  }

  /** Pack for this boot: the choice, else (FMS) the saved pack, else {@code UNKNOWN}. */
  public String packId() {
    return logic == null ? BatteryPacks.UNKNOWN : logic.packId();
  }

  /** The pack as decided at the latest enable edge, or null before the first enable. */
  public String enabledPackId() {
    return logic == null ? null : logic.enabledPackId();
  }

  /** Whether the rest voltage at the moment of choosing was at least the fresh threshold. */
  public boolean freshlyCharged() {
    return logic != null && logic.freshlyCharged();
  }

  /** Whether the hold command owns the subsystems now. */
  public boolean holding() {
    return hold != null && hold.isScheduled();
  }

  /**
   * Every subsystem registered with the command scheduler: what a {@link SubsystemBase} does when
   * it is built. Read from the scheduler's private map, the one place WPILib keeps them; empty if
   * that ever fails.
   */
  public static Collection<Subsystem> registeredSubsystems() {
    try {
      Field field = CommandScheduler.class.getDeclaredField("m_subsystems");
      field.setAccessible(true);
      return List.copyOf(((Map<?, ?>) field.get(CommandScheduler.getInstance())).keySet())
          .stream()
          .map(Subsystem.class::cast)
          .toList();
    } catch (ReflectiveOperationException | RuntimeException e) {
      return List.of();
    }
  }

  private static Supplier<Collection<Subsystem>> fixed(Subsystem... subsystems) {
    List<Subsystem> list = List.of(subsystems);
    return () -> list;
  }

  private void applyHold() {
    boolean want = logic.holdCommands();
    if (!want) {
      if (holding()) {
        hold.cancel();
      }
      return;
    }
    Set<Subsystem> now = new LinkedHashSet<>(requirements.get());
    if (holding() && now.equals(holdRequirements)) {
      return;
    }
    // A new subsystem appeared (or none was scheduled): hold with the full set from now on.
    if (holding()) {
      hold.cancel();
    }
    holdRequirements = Set.copyOf(now);
    hold =
        Commands.run(stop, now.toArray(Subsystem[]::new))
            .ignoringDisable(true)
            .withInterruptBehavior(Command.InterruptionBehavior.kCancelIncoming)
            .withName("BatteryGate hold");
    CommandScheduler.getInstance().schedule(hold);
    if (now.isEmpty()) {
      print("no subsystem is registered: the hold stops the motors but cannot keep commands out");
    }
  }

  private void onEnableEdge() {
    print(
        "enable: "
            + (logic.allowed() ? "allowed" : "HELD (" + logic.reason() + ")")
            + " pack="
            + logic.packId());
    if (!logic.allowed() && !replay) {
      DriverStation.reportWarning(
          "Battery gate: no battery chosen this boot, robot held and motors stopped for this"
              + " enable. Disable, choose the battery in Elastic, enable again.",
          false);
    }
  }

  private void readInputs(long now) {
    String value = chooser.get();
    inputs.choice = value == null ? "" : value;
    long quietSince = Math.max(firstPeriodicNanos, Math.max(lastConnectNanos, lastRejectNanos));
    inputs.listening = (now - quietSince) / 1e9 >= QUIET_SECONDS;
    inputs.volts = RobotController.getBatteryVoltage();
  }

  private BatteryGateLogic.Snapshot snapshot() {
    double sum = 0.0;
    for (int i = 0; i < restCount; i++) {
      sum += restRing[i];
    }
    double restVolts = restCount == 0 ? inputs.volts : sum / restCount;
    return new BatteryGateLogic.Snapshot(
        RobotState.isEnabled(),
        DriverStation.isFMSAttached(),
        emptyToNull(inputs.choice),
        inputs.listening,
        restVolts,
        restCount >= REST_SAMPLES);
  }

  private void log() {
    Logger.recordOutput("Battery/PackId", logic.packId());
    Logger.recordOutput("Battery/RestVoltsAtChoice", logic.restVoltsAtChoice());
    Logger.recordOutput("Battery/FreshlyCharged", logic.freshlyCharged());
    Logger.recordOutput("Battery/GateBlocked", logic.gateBlocked());
    if (logic.enabledPackId() != null) {
      Logger.recordOutput("Battery/EnabledPackId", logic.enabledPackId());
    }

    Logger.recordOutput("BatteryGate/Reason", logic.reason().name());
    Logger.recordOutput("BatteryGate/Choice", nullToEmpty(logic.choice()));
    Logger.recordOutput("BatteryGate/PendingChoice", nullToEmpty(logic.pendingChoice()));
    Logger.recordOutput("BatteryGate/FmsSeen", logic.fmsSeen());
    Logger.recordOutput("BatteryGate/RejectedChoices", logic.rejectedChoices());
    Logger.recordOutput("BatteryGate/Holding", holding());
    Logger.recordOutput("BatteryGate/HeldSubsystems", holding() ? holdRequirements.size() : 0);

    boolean disabled = !RobotState.isEnabled();
    boolean blocked = logic.gateBlocked();
    heldAlert.set(blocked);
    chooseAlert.set(disabled && !logic.fmsSeen() && logic.choice() == null);
    pendingAlert.setText(
        "Battery choice "
            + nullToEmpty(logic.pendingChoice())
            + " applies when the robot is disabled.");
    pendingAlert.set(logic.pendingChoice() != null);

    String reasonNow = blocked ? logic.reason().name() : "";
    if (!reasonNow.equals(lastPrintedReason)) {
      lastPrintedReason = reasonNow;
      if (!blocked) {
        print("released");
      }
    }
  }

  private void print(String text) {
    if (!replay) {
      System.out.println("[BatteryGate] " + text);
    }
  }

  private static String emptyToNull(String value) {
    return value == null || value.isEmpty() ? null : value;
  }

  private static String nullToEmpty(String value) {
    return value == null ? "" : value;
  }

  /** Raw readings, logged so that a replay makes the same decisions. */
  static final class Inputs implements LoggableInputs {
    String choice = "";
    boolean listening = false;
    double volts = 0.0;
    String persisted = "";
    boolean fmsAtBoot = false;

    @Override
    public void toLog(LogTable table) {
      table.put("Choice", choice);
      table.put("Listening", listening);
      table.put("Volts", volts);
      table.put("Persisted", persisted);
      table.put("FmsAtBoot", fmsAtBoot);
    }

    @Override
    public void fromLog(LogTable table) {
      choice = table.get("Choice", choice);
      listening = table.get("Listening", listening);
      volts = table.get("Volts", volts);
      persisted = table.get("Persisted", persisted);
      fmsAtBoot = table.get("FmsAtBoot", fmsAtBoot);
    }
  }
}
