// Copyright (c) 2026 Talos (FRC 6941, FRC 8810)
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package team6941.battery;

import java.util.List;
import java.util.Objects;

/**
 * The battery gate as pure logic: no WPILib, no clock, no I/O, so it is unit tested off the robot.
 * {@link BatteryGate} feeds it a {@link Snapshot} each loop and applies what it decides.
 *
 * <p>Rules:
 *
 * <ul>
 *   <li>A choice counts only if it was made after this boot. Values that arrive while {@link
 *       Snapshot#listening} is false (right after boot or a dashboard connecting, when Elastic
 *       re-sends its last selection) are rejected and a chooser reset is requested.
 *   <li>A choice is applied only while disabled, once a rest voltage is ready. A choice made while
 *       enabled waits for the next disable.
 *   <li>Whether an enable may leave neutral is decided once, on the enable edge, and latched until
 *       disable. Nothing done during an enable can release it (except an FMS appearing).
 *   <li>Allowed: an FMS has been seen this boot, or a choice was applied this boot.
 * </ul>
 */
public final class BatteryGateLogic {
  /**
   * Freshly charged at or above this rest voltage. Team study: uncharged below 12.30 V on the bus,
   * which the roboRIO reads as about 12.17 V; this is compared with the roboRIO reading.
   */
  public static final double FRESH_VOLTS = 12.45;

  /** Why an enable is held. */
  public enum Reason {
    NONE,
    NO_CHOICE
  }

  /**
   * Everything the logic reads in one loop.
   *
   * @param enabled robot enabled
   * @param fmsAttached an FMS is attached now
   * @param choice the dashboard chooser's current value as an id, or null
   * @param listening whether a change of {@code choice} now can be a person's choice
   * @param restVolts battery voltage averaged over the recent disabled samples
   * @param restReady whether {@code restVolts} has enough disabled samples behind it
   */
  public record Snapshot(
      boolean enabled,
      boolean fmsAttached,
      String choice,
      boolean listening,
      double restVolts,
      boolean restReady) {}

  private final List<String> packs;
  private final String persisted;

  private boolean fmsSeen;
  private String lastRawChoice = null;
  private String pending = null;
  private String choice = null;
  private double restVoltsAtChoice = 0.0;

  private boolean enabled = false;
  private boolean decided = false;
  private boolean allowed = false;
  private Reason reason = Reason.NONE;
  private String enabledPackId = null;

  private String toPersist = null;
  private boolean resetRequested = false;
  private int rejectedChoices = 0;

  /**
   * @param packs choosable pack ids
   * @param persisted the pack saved on the robot last time, or null
   * @param fmsAtBoot an FMS was attached when the program started
   */
  public BatteryGateLogic(List<String> packs, String persisted, boolean fmsAtBoot) {
    this.packs = List.copyOf(packs);
    this.persisted = BatteryPacks.isChoice(persisted, this.packs) ? persisted : null;
    fmsSeen = fmsAtBoot;
  }

  /** Call once per loop. */
  public void update(Snapshot s) {
    fmsSeen |= s.fmsAttached();

    if (!Objects.equals(s.choice(), lastRawChoice)) {
      lastRawChoice = s.choice();
      if (BatteryPacks.isChoice(s.choice(), packs)) {
        if (s.listening()) {
          pending = s.choice();
        } else {
          rejectedChoices++;
          resetRequested = true;
        }
      }
    }

    if (s.enabled()) {
      if (!decided) {
        // No enable edge was seen: the program started enabled.
        decide(s);
      } else if (!allowed && fmsSeen) {
        // An FMS never blocks, even one that shows up during a held enable.
        allowed = true;
        reason = Reason.NONE;
      }
    } else {
      decided = false;
      allowed = false;
      reason = Reason.NONE;
      if (pending != null && s.restReady()) {
        toPersist = pending;
        choice = pending;
        pending = null;
        restVoltsAtChoice = s.restVolts();
      }
    }
    enabled = s.enabled();
  }

  /**
   * Call on the disabled-to-enabled edge, before anything in that loop can command an output.
   * Decides and latches whether this enable may leave neutral.
   */
  public void onEnableEdge(Snapshot s) {
    decide(s);
    enabled = true;
  }

  private void decide(Snapshot s) {
    fmsSeen |= s.fmsAttached();
    if (fmsSeen) {
      allowed = true;
      reason = Reason.NONE;
    } else if (choice == null) {
      allowed = false;
      reason = Reason.NO_CHOICE;
    } else {
      allowed = true;
      reason = Reason.NONE;
    }
    decided = true;
    enabledPackId = packId();
  }

  /** Chooser value this boot, else (on an FMS) the persisted pack, else {@code UNKNOWN}. */
  public String packId() {
    if (choice != null) {
      return choice;
    }
    if (fmsSeen && persisted != null) {
      return persisted;
    }
    return BatteryPacks.UNKNOWN;
  }

  /** The pack as decided at the latest enable edge, or null before the first enable. */
  public String enabledPackId() {
    return enabledPackId;
  }

  /** Whether the current enable may leave neutral. False while disabled. */
  public boolean allowed() {
    return enabled && allowed;
  }

  /** Enabled and held neutral. */
  public boolean gateBlocked() {
    return enabled && !allowed;
  }

  public Reason reason() {
    return gateBlocked() ? reason : Reason.NONE;
  }

  /**
   * Whether the hold must own the subsystems now: this enable is held, or (disabled) the next
   * enable would be. Holding ahead of the enable means nothing scheduled at the enable runs.
   */
  public boolean holdCommands() {
    return enabled ? !allowed : !fmsSeen && choice == null;
  }

  /** Rest voltage sampled when the current choice was applied; 0 before any choice. */
  public double restVoltsAtChoice() {
    return restVoltsAtChoice;
  }

  public boolean freshlyCharged() {
    return choice != null && isFresh(restVoltsAtChoice);
  }

  public static boolean isFresh(double restVolts) {
    return restVolts >= FRESH_VOLTS;
  }

  /** A choice made during an enable, waiting for the next disable; or null. */
  public String pendingChoice() {
    return pending;
  }

  /** The choice applied this boot, or null. */
  public String choice() {
    return choice;
  }

  public boolean fmsSeen() {
    return fmsSeen;
  }

  public int rejectedChoices() {
    return rejectedChoices;
  }

  /** A newly applied choice to save on the robot, once; or null. */
  public String takeToPersist() {
    String value = toPersist;
    toPersist = null;
    return value;
  }

  /** Whether the chooser should be reset to nothing, once. */
  public boolean takeResetRequest() {
    boolean value = resetRequested;
    resetRequested = false;
    return value;
  }
}
