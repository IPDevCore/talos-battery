// Copyright (c) 2026 Talos (FRC 6941, FRC 8810)
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package team6941.battery;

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
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.command2.Subsystem;
import org.wpilib.driverstation.Alert;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.RobotState;
import org.wpilib.hardware.hal.ControlWord;
import org.wpilib.hardware.hal.DriverStationJNI;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.Topic;

/**
 * Battery gate for a robot on the 2027 Driver Station: someone picks the pack in the Driver
 * Station's op-mode list before the robot may move, so every run is attributed to a battery.
 *
 * <p>Off the field:
 *
 * <ul>
 *   <li>At boot, before code-ready, the teleop op-mode list is published once and never changed
 *       ({@link BatteryOpModeList}): {@value BatteryPacks#PLACEHOLDER}, "Teleop · B01" .. "Teleop ·
 *       B10", "Teleop · {@value BatteryPacks#NOTEST_LABEL}". The Driver Station shows a changed
 *       list only after it restarts, so the list must be right from the start.
 *   <li>Selecting a battery op mode while disabled is the pick. The Driver Station restores its
 *       last selection when it connects; that restored selection is not a pick until it changes
 *       (see {@link BatteryGateLogic}).
 *   <li>Until the selected op mode is the one picked this boot, a hold command owns every
 *       subsystem it was given and refuses any command that needs one of them ({@link
 *       Command.InterruptionBehavior#kCancelIncoming}): the autonomous command, default commands
 *       and button bindings do not run. Each loop it calls the robot's {@code stopAll}, so a
 *       Talon's last request from before is overwritten with a stop and never resumed at the
 *       enable. The hold is put in place while disabled, so it already owns the subsystems when
 *       {@code autonomousInit()/teleopInit()} schedule their commands. Whether an enable is held
 *       is decided at that enable and kept until disable. A held enable raises an Alert and a
 *       Driver Station warning.
 *   <li>A Driver Station without op-mode support selects no battery op mode, so off the field
 *       every enable is held. (The HAL's dashboard op-mode chooser, {@value
 *       #DASHBOARD_OPMODE_TOPIC}, is no sign of one: alpha-6 publishes it with the 2027 Driver
 *       Station too. It is logged as {@code DashboardOpModes} and not used.)
 * </ul>
 *
 * <p>The rest voltage is {@link EnergyMonitor#packVolts()} (the max TalonFX supply voltage, the
 * same reading {@link BatteryVoltageShim} feeds to {@code /sys/battery}), counted only while {@link
 * BatteryVoltageShim#energyMonitorPackVoltsValid()} says it is live.
 *
 * <p>With an FMS attached (any FMS, also a shop's own) nothing is ever held, and the pack is the
 * pick, else the battery op mode selected (even if only restored), else the one saved on the robot,
 * else {@code UNKNOWN}.
 *
 * <p>What it does not stop: code that sets a motor outside a command that requires its subsystem
 * (a command with no requirements, a subsystem's own {@code periodic()}).
 *
 * <p>Wiring: extend {@link GatedLoggedRobot} instead of {@code LoggedRobot}, which publishes the
 * op-mode list, builds the gate and runs it every loop. By hand instead: construct it in the robot
 * constructor after the subsystems exist (the op-mode list must be published before code-ready)
 * and call {@link #periodic()} in {@code robotPeriodic()} before the scheduler runs.
 */
public final class BatteryGate {
    /** The HAL's dashboard op-mode chooser. Logged only: it exists with the 2027 Driver Station too. */
    static final String DASHBOARD_OPMODE_TOPIC = "/SmartDashboard/Teleop OpMode/.type";

    /** Disabled samples averaged into the rest voltage: 0.5 s at 50 Hz. */
    static final int REST_SAMPLES = 25;

    static final String PICK_TEXT = "Pick your battery in the Driver Station op-mode list";
    static final String RESTORED_TEXT =
            "Re-select your battery: the Driver Station restored last time's choice";
    static final String NO_OPMODES_TEXT =
            "This Driver Station has no op-mode list: use the 2027 Driver Station to pick the"
                    + " battery";

    private final boolean replay;
    private final PackStore store;
    private final BatteryOpModeList opModes;
    private final Inputs inputs = new Inputs();
    private final ControlWord word = new ControlWord();
    private final Topic dashboardOpModeTopic;
    private final Runnable stop;
    private final Supplier<? extends Collection<Subsystem>> requirements;
    private Command hold;
    private Set<Subsystem> holdRequirements = Set.of();

    private final double[] restRing = new double[REST_SAMPLES];
    private int restCount = 0;
    private int restNext = 0;

    private BatteryGateLogic logic;
    private boolean wasEnabled = false;
    private String lastPrintedReason = "";

    private final Alert heldAlert = new Alert("BatteryGate/Held", "", Alert.Level.HIGH);
    private final Alert pickAlert = new Alert("BatteryGate/Pick", "", Alert.Level.MEDIUM);
    private final Alert pendingAlert = new Alert("BatteryGate/Pending", "", Alert.Level.LOW);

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
        // Before code-ready, so the Driver Station's first list is the whole, final list.
        this(new BatteryOpModeList(packs, !Logger.hasReplaySource()), store, stop, requirements);
    }

    /** With an op-mode list already published (by {@link GatedLoggedRobot}, before code-ready). */
    BatteryGate(
            BatteryOpModeList opModes,
            PackStore store,
            Runnable stop,
            Supplier<? extends Collection<Subsystem>> requirements) {
        this.replay = Logger.hasReplaySource();
        this.store = store;
        this.stop = Objects.requireNonNull(stop, "stop");
        this.requirements = Objects.requireNonNull(requirements, "requirements");
        this.opModes = opModes;

        if (replay) {
            dashboardOpModeTopic = null;
            logic = null; // built from the logged inputs on the first loop
            return;
        }

        dashboardOpModeTopic = NetworkTableInstance.getDefault().getTopic(DASHBOARD_OPMODE_TOPIC);

        inputs.persisted = store.read().orElse("");
        // The cached state is only refreshed by the robot loop, which has not run yet.
        DriverStationJNI.getUncachedControlWord(word);
        inputs.fmsAtBoot = word.isFMSAttached();
        logic = newLogic();
        print(
                "boot: fms="
                        + inputs.fmsAtBoot
                        + " saved="
                        + (inputs.persisted.isEmpty() ? "none" : inputs.persisted)
                        + " published "
                        + opModes.names().size()
                        + " teleop op modes");
        // Fail closed from here to the first loop: a program that starts enabled off the field
        // holds before its first autonomousInit()/teleopInit() can schedule anything.
        applyHold();
    }

    private BatteryGateLogic newLogic() {
        return new BatteryGateLogic(
                opModes.packById(), emptyToNull(inputs.persisted), inputs.fmsAtBoot);
    }

    /** Call in {@code robotPeriodic()}, before the command scheduler runs. */
    public void periodic() {
        if (!replay) {
            readInputs();
        }
        Logger.processInputs("BatteryGate", inputs);
        if (logic == null) {
            logic = newLogic();
        }

        if (RobotState.isDisabled()) {
            restRing[restNext] = inputs.volts;
            restNext = (restNext + 1) % REST_SAMPLES;
            restCount = Math.min(restCount + 1, REST_SAMPLES);
        } else {
            restCount = 0;
            restNext = 0;
        }

        String choiceBefore = logic.choice();
        long restoredBefore = logic.restoredId();
        logic.update(snapshot());
        if (logic.restoredId() != restoredBefore) {
            print(
                    "Driver Station attached with '"
                            + selectedName(logic.restoredId())
                            + "' selected");
        }
        if (logic.choice() != null && !logic.choice().equals(choiceBefore)) {
            print(
                    String.format(
                            "picked %s, rest %.2f V, freshly charged %b",
                            logic.choice(), logic.restVoltsAtChoice(), logic.freshlyCharged()));
        }

        if (!replay) {
            String save = logic.takeToPersist();
            if (save != null) {
                store.write(
                        save,
                        String.format("%s: rest %.2f V", Instant.now(), logic.restVoltsAtChoice()));
            }
        }

        boolean enabled = RobotState.isEnabled();
        if (enabled && !wasEnabled) {
            onEnableEdge();
        }
        wasEnabled = enabled;

        applyHold();
        log();
    }

    /** Pack for this boot: the pick, else (FMS) the selected or saved pack, else {@code UNKNOWN}. */
    public String packId() {
        return logic == null ? BatteryPacks.UNKNOWN : logic.packId();
    }

    /** Whether the hold command owns the subsystems now. */
    public boolean holding() {
        return hold != null && hold.isScheduled();
    }

    /**
     * Every subsystem registered with the command scheduler: what a {@code SubsystemBase} does
     * when it is built. Read from the scheduler's private map, the one place WPILib keeps them;
     * empty if that ever fails.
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
                        + logic.packId()
                        + " mode="
                        + RobotState.getRobotMode()
                        + " opMode='"
                        + selectedName(RobotState.getOpModeId())
                        + "'");
    }

    private void readInputs() {
        DriverStationJNI.getUncachedControlWord(word);
        inputs.fmsUncached = word.isFMSAttached();
        inputs.dashboardOpModes = dashboardOpModeTopic.exists();
        // NaN while the source is not live, so a stale or missing reading never becomes a rest
        // voltage.
        inputs.volts =
                BatteryVoltageShim.energyMonitorPackVoltsValid()
                        ? EnergyMonitor.packVolts()
                        : Double.NaN;
    }

    /**
     * Driver Station attach, FMS and the selected op mode come from {@link RobotState}, which
     * AdvantageKit logs and replays (DriverStation/DSAttached, OpModeId).
     */
    private BatteryGateLogic.Snapshot snapshot() {
        double sum = 0.0;
        int valid = 0;
        for (int i = 0; i < restCount; i++) {
            if (Double.isFinite(restRing[i])) {
                sum += restRing[i];
                valid++;
            }
        }
        // No live sample at all (bus down): 0 V, which reads as not freshly charged.
        double restVolts =
                valid > 0 ? sum / valid : (Double.isFinite(inputs.volts) ? inputs.volts : 0.0);
        return new BatteryGateLogic.Snapshot(
                RobotState.isEnabled(),
                inputs.fmsUncached || RobotState.isFMSAttached(),
                RobotState.isDSAttached(),
                // Op-mode support is not inferred from the dashboard chooser topic: on 9996 with
                // the 2027 Driver Station (2026-12-07) it existed while the DS selected
                // "Teleop · B07", and every pick was refused.
                true,
                RobotState.getOpModeId(),
                restVolts,
                restCount >= REST_SAMPLES);
    }

    private String selectedName(long id) {
        String name = opModes.nameOf(id);
        return name.isEmpty() ? (id == 0 ? "" : "id " + id) : name;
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
        Logger.recordOutput("BatteryGate/SelectedOpMode", selectedName(RobotState.getOpModeId()));
        Logger.recordOutput("BatteryGate/RestoredOpMode", selectedName(logic.restoredId()));
        Logger.recordOutput("BatteryGate/Picked", logic.picked());
        Logger.recordOutput("BatteryGate/Choice", nullToEmpty(logic.choice()));
        Logger.recordOutput("BatteryGate/PendingChoice", nullToEmpty(logic.pendingChoice()));
        Logger.recordOutput("BatteryGate/FmsSeen", logic.fmsSeen());
        Logger.recordOutput("BatteryGate/Holding", holding());
        Logger.recordOutput("BatteryGate/HeldSubsystems", holding() ? holdRequirements.size() : 0);

        boolean disabled = !RobotState.isEnabled();
        boolean blocked = logic.gateBlocked();
        heldAlert.setText(heldText(logic.reason()));
        heldAlert.set(blocked);
        BatteryGateLogic.Reason wouldHold = logic.wouldHold();
        pickAlert.setText(reasonText(wouldHold));
        pickAlert.set(disabled && wouldHold != BatteryGateLogic.Reason.NONE);
        pendingAlert.setText(
                "Battery pick "
                        + nullToEmpty(logic.pendingChoice())
                        + " applies once the rest voltage is sampled (0.5 s disabled).");
        pendingAlert.set(logic.pendingChoice() != null);

        String reasonNow = blocked ? logic.reason().name() : "";
        if (!reasonNow.equals(lastPrintedReason)) {
            lastPrintedReason = reasonNow;
            if (!blocked) {
                print("released");
            } else if (!replay) {
                DriverStationErrors.reportWarning(heldText(logic.reason()), false);
            }
        }
    }

    private static String reasonText(BatteryGateLogic.Reason reason) {
        return switch (reason) {
            case RESTORED -> RESTORED_TEXT;
            case NO_OPMODE_SUPPORT -> NO_OPMODES_TEXT;
            default -> PICK_TEXT;
        };
    }

    private static String heldText(BatteryGateLogic.Reason reason) {
        return "Battery gate: robot held, motors stopped. Disable, then: "
                + reasonText(reason)
                + ".";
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
        boolean fmsUncached = false;
        boolean dashboardOpModes = false;
        double volts = 0.0;
        String persisted = "";
        boolean fmsAtBoot = false;

        @Override
        public void toLog(LogTable table) {
            table.put("FmsUncached", fmsUncached);
            table.put("DashboardOpModes", dashboardOpModes);
            table.put("Volts", volts);
            table.put("Persisted", persisted);
            table.put("FmsAtBoot", fmsAtBoot);
        }

        @Override
        public void fromLog(LogTable table) {
            fmsUncached = table.get("FmsUncached", fmsUncached);
            dashboardOpModes = table.get("DashboardOpModes", dashboardOpModes);
            volts = table.get("Volts", volts);
            persisted = table.get("Persisted", persisted);
            fmsAtBoot = table.get("FmsAtBoot", fmsAtBoot);
        }
    }
}
