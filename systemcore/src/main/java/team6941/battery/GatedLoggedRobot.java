// Copyright (c) 2026 Talos (FRC 6941, FRC 8810)
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package team6941.battery;

import org.littletonrobotics.junction.LoggedRobot;
import org.wpilib.command2.SubsystemBase;

/**
 * A {@code LoggedRobot} with the battery gate in its main loop. Extend this instead of {@code
 * LoggedRobot}; nothing else is required.
 *
 * <p>The constructor publishes the battery op-mode list ("Teleop · B01" .. "Teleop · B10", "Teleop
 * · 不是电池测试"), before the program reports code-ready, so the 2027 Driver Station shows it. Every
 * loop the gate then reads the selection and decides. Off the field, until a battery op mode is
 * picked this boot, it keeps one command scheduled that requires every registered subsystem and
 * refuses any command that needs one of them, so the autonomous command, default commands and
 * button bindings do not run. Each loop it stops the motors: every Talon registered with {@link
 * EnergyMonitor} that is not a follower is sent neutral, and the robot's own stop (see {@link
 * #setBatteryStop}) is called. With an FMS attached nothing is held. See {@link BatteryGate} for the
 * rules.
 *
 * <pre>{@code
 * public class Robot extends GatedLoggedRobot {
 *   public Robot() {
 *     super(RobotConstants.LOOPER_DT);
 *     // ... Logger setup, Logger.start(), RobotContainer, as before ...
 *     setBatteryStop(robotContainer::stopAll); // optional, recommended
 *   }
 * }
 * }</pre>
 *
 * <p>How it runs in the loop: WPILib 2027 makes {@code IterativeRobotBase.loopFunc()} final, so the
 * gate runs as the first subsystem registered with the command scheduler: its {@code periodic()}
 * comes before every other subsystem's and before any command runs, in the robot's {@code
 * CommandScheduler.getInstance().run()}. The hold is already in place while disabled, so it owns
 * the subsystems when {@code autonomousInit()/teleopInit()} schedule their commands.
 *
 * <p>Subsystems are found in the command scheduler, where every {@code SubsystemBase} registers
 * itself, so a subsystem built later is held from then on. A motor driven outside a command that
 * requires its subsystem is not kept out, but it is stopped every loop if its Talon is registered
 * with {@link EnergyMonitor} or {@code setBatteryStop} stops it.
 */
public abstract class GatedLoggedRobot extends LoggedRobot {
    private final BatteryOpModeList opModes;
    private final GateLoop gateLoop;
    private Runnable batteryStop = () -> {};
    private BatteryGate batteryGate;

    protected GatedLoggedRobot() {
        this(LoggedRobot.defaultPeriodSecs);
    }

    protected GatedLoggedRobot(double periodSeconds) {
        super(periodSeconds);
        // Here, before the subclass constructor and long before code-ready: the Driver Station only
        // shows a changed list after it restarts, so the list must be the whole, final one from the
        // start. Publishing in log replay is harmless; the ids are the same.
        opModes = new BatteryOpModeList(BatteryPacks.defaultPacks(), true);
        // Registered before any of the robot's subsystems, so its periodic() runs first.
        gateLoop = new GateLoop();
    }

    /**
     * Stops every motor the robot owns. Called each loop while the gate holds the robot, together
     * with neutral for the Talons registered with {@link EnergyMonitor}. Optional.
     */
    protected final void setBatteryStop(Runnable stop) {
        batteryStop = stop == null ? () -> {} : stop;
    }

    /** The gate, or null before the first loop. */
    public final BatteryGate batteryGate() {
        return batteryGate;
    }

    private void runGate() {
        if (batteryGate == null) {
            // Built on the first loop, after the constructor has started the logger (replay or not).
            batteryGate =
                    new BatteryGate(
                            opModes,
                            new PackStore(PackStore.defaultPath(), BatteryPacks.defaultPacks()),
                            this::stopMotors,
                            () ->
                                    BatteryGate.registeredSubsystems().stream()
                                            .filter(subsystem -> subsystem != gateLoop)
                                            .toList());
        }
        batteryGate.periodic();
    }

    private void stopMotors() {
        EnergyMonitor.neutralRegistered();
        batteryStop.run();
    }

    /** The gate's place in the loop: the first registered subsystem. Holds no motor itself. */
    private final class GateLoop extends SubsystemBase {
        GateLoop() {
            super("BatteryGate");
        }

        @Override
        public void periodic() {
            runGate();
        }
    }
}
