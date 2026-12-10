// Copyright (c) 2026 Talos (FRC 6941, FRC 8810)
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package team6941.battery;

import org.littletonrobotics.junction.LoggedRobot;

/**
 * A {@code LoggedRobot} with the battery gate in its main loop. Extend this instead of {@code
 * LoggedRobot}; nothing else is required.
 *
 * <p>Every loop, before the framework runs {@code autonomousInit()/teleopInit()}, the mode's
 * periodic and {@code robotPeriodic()}, the gate reads the battery chooser and decides. Off the
 * field, until a battery is chosen in Elastic ({@code Battery}), it keeps one command scheduled that
 * requires every registered subsystem and refuses any command that needs one of them, so the
 * autonomous command, default commands and button bindings do not run. Each loop it stops the
 * motors: every Talon registered with {@link BatteryLogger} that is not a follower is sent neutral,
 * and the robot's own stop (see {@link #setBatteryStop}) is called. With an FMS attached nothing is
 * held. See {@link BatteryGate} for the rules.
 *
 * <pre>{@code
 * public class Robot extends GatedLoggedRobot {
 *   public Robot() {
 *     // ... Logger setup, Logger.start(), RobotContainer, as before ...
 *     setBatteryStop(robotContainer::stopAll); // optional, recommended
 *   }
 * }
 * }</pre>
 *
 * <p>Subsystems are found in the command scheduler, where every {@code SubsystemBase} registers
 * itself, so a subsystem built later is held from then on. A motor driven outside a command that
 * requires its subsystem is not kept out, but it is stopped every loop if its Talon is registered
 * with {@link BatteryLogger} or {@code setBatteryStop} stops it.
 */
public abstract class GatedLoggedRobot extends LoggedRobot {
  private Runnable batteryStop = () -> {};
  private BatteryGate batteryGate;

  protected GatedLoggedRobot() {
    super();
  }

  protected GatedLoggedRobot(double periodSeconds) {
    super(periodSeconds);
  }

  /**
   * Stops every motor the robot owns. Called each loop while the gate holds the robot, together
   * with neutral for the Talons registered with {@link BatteryLogger}. Optional.
   */
  protected final void setBatteryStop(Runnable stop) {
    batteryStop = stop == null ? () -> {} : stop;
  }

  /** The gate, or null before the first loop. */
  public final BatteryGate batteryGate() {
    return batteryGate;
  }

  @Override
  protected void loopFunc() {
    if (batteryGate == null) {
      // Built on the first loop, after the constructor has started the logger (replay or not).
      batteryGate =
          new BatteryGate(
              BatteryPacks.defaultPacks(),
              new PackStore(PackStore.defaultPath(), BatteryPacks.defaultPacks()),
              this::stopMotors,
              BatteryGate::registeredSubsystems);
      BatteryLogger.useGate(batteryGate);
    }
    // Before the framework's loop, so the hold is in place before any mode init or command.
    batteryGate.periodic();
    super.loopFunc();
  }

  private void stopMotors() {
    BatteryLogger.neutralRegistered();
    batteryStop.run();
  }
}
