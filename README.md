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

```java
import team6941.battery.BatteryGate;
import team6941.battery.BatteryLogger;

public class Robot extends LoggedRobot {
  private final BatteryGate batteryGate;

  public Robot() {
    // ... Logger.start(), then build the subsystems (RobotContainer) ...

    // Every subsystem that owns a motor, and a Runnable that stops all of them.
    batteryGate = new BatteryGate(robotContainer::stopAll, drive, shooter, intake);
    BatteryLogger.useGate(batteryGate);
    BatteryLogger.start(); // after every Talon is registered
  }

  @Override
  public void robotPeriodic() {
    batteryGate.periodic(); // before the scheduler
    CommandScheduler.getInstance().run();
    BatteryLogger.periodic();
  }
}
```

Register each Talon for the energy log where it is built, with the name Energy Lab shows:
`BatteryLogger.register("LF/drive", driveTalon);`

## How the gate holds the robot

Until a battery is chosen, the gate keeps one command scheduled that requires every subsystem you
gave it and refuses any command that needs one of them (`kCancelIncoming`). The autonomous command,
default commands and button bindings therefore do not start. Each loop it calls your `stopAll`, so a
Talon's request from before the hold is overwritten and is never resumed at the enable.

- The hold is already in place while disabled, so it owns the subsystems before
  `autonomousInit()`/`teleopInit()` schedule anything.
- Whether an enable is held is decided at that enable and kept until disable. A battery chosen while
  enabled applies at the next disable.
- It does **not** stop code that drives a motor outside a command requiring that subsystem: a command
  with no requirements, or a subsystem's own `periodic()`. Keep motor output in commands that
  require their subsystem.

## SystemCore (WPILib 2027)

`talos-battery-systemcore.json` is the same library for SystemCore robots (WPILib 2027 alpha-6,
AdvantageKit 27, Phoenix 6 26.50, CommandsV2), built from `systemcore/`. Differences:

- The battery is picked in the **2027 Driver Station's op-mode list** ("Teleop · B01" … "Teleop · Not a
  battery test"), not in Elastic. A selection the Driver Station restores when it connects is not a
  pick until it is changed.
- The energy logger is `EnergyMonitor`, plus `BatteryVoltageShim` (feeds the pack voltage to the HAL
  on a converter-fed SystemCore) and `SimEnergySource` (simulation).
- Construct `BatteryGate` in the Robot constructor after the subsystems (the op-mode list is
  published there, before code-ready), and call `batteryGate.periodic()` in `robotPeriodic()` after
  `EnergyMonitor.periodic()` and before the scheduler.

Build it with JDK 25: `cd systemcore && ./gradlew build publish`.

## Publish a new version

1. Bump `version` in `build.gradle` and in `talos-battery.json` (both places in the json), or in
   `systemcore/build.gradle` and `talos-battery-systemcore.json`.
2. `./gradlew build publish`. This writes the maven layout into `repo/`.
3. Commit `repo/` and the json, push to `main`. CI checks that the json, the build and `repo/` agree.

Projects pick the new version up when someone runs **Check for updates** in WPILib's vendor libraries,
or by replacing the json.
