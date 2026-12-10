# talos-battery

Robot-side half of the Talos-Shop battery ledger (Energy Lab), as a WPILib vendordep for 2026 roboRIO
robots. It does three things:

- **Battery chooser.** Elastic shows `Battery`: B01–B10 or "Not a battery test". The robot publishes
  `Battery/PackId`, `Battery/EnabledPackId` and `Battery/FreshlyCharged`, which the shop brain files
  each recording under.
- **Battery gate.** Off the field, a robot with no battery chosen this boot does not move. With an FMS
  attached nothing is held.
- **Energy log.** Each registered Talon's supply voltage and current, summed at 100 Hz into the
  `Energy/*` keys Energy Lab reads.

## Install

1. In VS Code: **WPILib: Manage Vendor Libraries → Install new library (online)**, and paste
   `https://raw.githubusercontent.com/IPDevCore/talos-battery/main/talos-battery.json`.
   Or copy `talos-battery.json` into the project's `vendordeps/`.
2. The project also needs AdvantageKit and Phoenix 6.

Nothing else: no token, no `build.gradle` change.

## Wire it in

Extend `GatedLoggedRobot` instead of `LoggedRobot`. That is the whole gate:

```java
import team6941.battery.BatteryLogger;
import team6941.battery.GatedLoggedRobot;

public class Robot extends GatedLoggedRobot {
  public Robot() {
    // ... Logger.start(), then build the subsystems (RobotContainer), as before ...

    setBatteryStop(robotContainer::stopAll); // optional, recommended
    BatteryLogger.start(); // after every Talon is registered
  }

  @Override
  public void robotPeriodic() {
    CommandScheduler.getInstance().run();
    BatteryLogger.periodic();
  }
}
```

Register each Talon for the energy log where it is built, with the name Energy Lab shows:
`BatteryLogger.register("LF/drive", driveTalon);`

## How the gate holds the robot

The gate runs in the robot's main loop, not in the motor layer. `GatedLoggedRobot` overrides
`loopFunc()` and runs the gate before the framework's own loop, so before any
`autonomousInit()`/`teleopInit()`, mode periodic or `robotPeriodic()`.

Until a battery is chosen, the gate keeps one command scheduled that requires every subsystem
registered with the command scheduler (every `SubsystemBase` registers itself when it is built) and
refuses any command that needs one of them (`kCancelIncoming`). The autonomous command, default
commands and button bindings therefore do not start. Each loop it stops the motors: every Talon
registered with `BatteryLogger` that is not a follower is sent `NeutralOut`, and the robot's
`setBatteryStop` runnable is called. A Talon's request from before the hold is overwritten and is never
resumed at the enable.

- The hold is already in place while disabled, so it owns the subsystems before
  `autonomousInit()`/`teleopInit()` schedule anything.
- A subsystem built later is held from then on.
- Whether an enable is held is decided at that enable and kept until disable. A battery chosen while
  enabled applies at the next disable.
- It does **not** keep out code that drives a motor outside a command requiring that subsystem: a
  command with no requirements, or a subsystem's own `periodic()`. Such a motor is still stopped every
  loop if its Talon is registered or `setBatteryStop` stops it, but the other code writes it again.
  Keep motor output in commands that require their subsystem.

`BatteryGate` can still be built and called by hand (`new BatteryGate(stopAll, subsystems...)`,
`periodic()` before the scheduler) for a robot that cannot change its base class. Do not do both.

## SystemCore (WPILib 2027)

`talos-battery-systemcore.json` is the same library for SystemCore robots (WPILib 2027 alpha-6,
AdvantageKit 27, Phoenix 6 26.50, CommandsV2), built from `systemcore/`. Differences:

- The battery is picked in the **2027 Driver Station's op-mode list** ("Teleop · B01" … "Teleop · 不是电池测试").
  A selection the Driver Station restores when it connects is not a pick until it is changed.
- The energy logger is `EnergyMonitor`, plus `BatteryVoltageShim` (feeds the pack voltage to the HAL
  on a converter-fed SystemCore) and `SimEnergySource` (simulation).
- Wiring is the same: `extends GatedLoggedRobot`, optionally `setBatteryStop(...)`. Its constructor
  publishes the op-mode list, before code-ready.
- WPILib 2027 makes `loopFunc()` final, so there the gate runs as the first subsystem registered with
  the command scheduler: its `periodic()` comes before every other subsystem's and before any command,
  inside the robot's `CommandScheduler.getInstance().run()`. Keep that call in `robotPeriodic()`.

Build it with JDK 25: `cd systemcore && ./gradlew build publish`.

## Publish a new version

1. Bump `version` in `build.gradle` and in `talos-battery.json` (both places in the json), or in
   `systemcore/build.gradle` and `talos-battery-systemcore.json`.
2. `./gradlew build publish`. This writes the maven layout into `repo/`.
3. Commit `repo/` and the json, push to `main`. CI checks that the json, the build and `repo/` agree.

Projects pick the new version up when someone runs **Check for updates** in WPILib's vendor libraries,
or by replacing the json.
