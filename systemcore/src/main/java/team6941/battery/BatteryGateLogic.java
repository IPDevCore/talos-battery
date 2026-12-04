// Copyright (c) 2026 Talos (FRC 6941, FRC 8810)
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package team6941.battery;

import java.util.HashSet;
import java.util.Map;
import java.util.Set;

/**
 * The battery gate as pure logic: no WPILib, no clock, no I/O, so it is unit tested off the robot.
 * {@link BatteryGate} feeds it a {@link Snapshot} each loop and on each enable edge and applies
 * what it decides.
 *
 * <p>The Driver Station op-mode selection is the battery pick. Rules:
 *
 * <ul>
 *   <li>The Driver Station remembers its last selection across reboots and restores it. The
 *       selection seen when the Driver Station attaches (at boot, or again after it detached) is
 *       recorded as restored; a battery op mode equal to it is remembered, not picked.
 *   <li>A pick is a change of the selection, seen while disabled, to a battery op mode (B01..,
 *       not-a-test). Changing away and back again counts. The placeholder is never a pick. A change
 *       seen while enabled is looked at only after the next disable.
 *   <li>A pick is applied (rest voltage sampled, pack saved) once the rest voltage is ready.
 *   <li>Whether an enable may leave neutral is decided once, on the enable edge, and latched until
 *       disable. Allowed: an FMS has been seen this boot, or the selected op mode is the one picked
 *       this boot. A Driver Station without op-mode support never makes a pick.
 * </ul>
 */
public final class BatteryGateLogic {
    /** Freshly charged at or above this rest voltage (team study: below 12.30 V is uncharged). */
    public static final double FRESH_VOLTS = 12.45;

    /** Why an enable is (or would be) held. */
    public enum Reason {
        NONE,
        /** No battery picked this boot, or the selected op mode is not the pick. */
        NO_PICK,
        /** The selected battery op mode is the one the Driver Station restored, not a pick. */
        RESTORED,
        /** The Driver Station sends no op-mode selection, so nothing can be picked. */
        NO_OPMODE_SUPPORT
    }

    /**
     * Everything the logic reads in one loop.
     *
     * @param enabled robot enabled
     * @param fmsAttached an FMS is attached now (uncached or cached; either counts)
     * @param dsAttached a Driver Station is attached now
     * @param opModesSupported the Driver Station sends op-mode selections (the 2027 one does)
     * @param selectedId the selected op-mode id the Driver Station reports
     * @param restVolts battery voltage averaged over the recent disabled samples
     * @param restReady whether {@code restVolts} has enough disabled samples behind it
     */
    public record Snapshot(
            boolean enabled,
            boolean fmsAttached,
            boolean dsAttached,
            boolean opModesSupported,
            long selectedId,
            double restVolts,
            boolean restReady) {}

    private final Map<Long, String> packById;
    private final String persisted;

    private boolean fmsSeen;
    private boolean dsAttached = false;
    private boolean restoredKnown = false;
    private long restoredId = 0;
    private long lastSeenId = 0;
    private long selectedId = 0;
    private boolean opModesSupported = true;
    private String lastSelectedPack = null;

    private Long pendingId = null;
    private long pickedId = 0;
    private String choice = null;
    private double restVoltsAtChoice = 0.0;

    private boolean enabled = false;
    private boolean decided = false;
    private boolean allowed = false;
    private Reason reason = Reason.NONE;
    private String enabledPackId = null;

    private String toPersist = null;

    /**
     * @param packById battery op-mode id to pack id (B01.., {@link BatteryPacks#NOTEST})
     * @param persisted the pack saved on the robot last time, or null
     * @param fmsAtBoot an FMS was attached when the program started
     */
    public BatteryGateLogic(Map<Long, String> packById, String persisted, boolean fmsAtBoot) {
        this.packById = Map.copyOf(packById);
        Set<String> packs = new HashSet<>(this.packById.values());
        this.persisted = persisted != null && packs.contains(persisted) ? persisted : null;
        fmsSeen = fmsAtBoot;
    }

    /** Call once per loop. */
    public void update(Snapshot s) {
        fmsSeen |= s.fmsAttached();
        selectedId = s.selectedId();
        opModesSupported = s.opModesSupported();
        if (s.dsAttached() && packById.containsKey(selectedId)) {
            lastSelectedPack = packById.get(selectedId);
        }
        trackSelection(s);

        if (s.enabled()) {
            if (!decided) {
                // No enable edge was seen: the program started enabled.
                decide();
            } else if (!allowed && fmsSeen) {
                // An FMS never blocks, even one that shows up during a held enable.
                allowed = true;
                reason = Reason.NONE;
            }
        } else {
            decided = false;
            allowed = false;
            reason = Reason.NONE;
            if (pendingId != null && s.restReady()) {
                pickedId = pendingId;
                choice = packById.get(pendingId);
                pendingId = null;
                restVoltsAtChoice = s.restVolts();
                toPersist = choice;
            }
        }
        enabled = s.enabled();
    }

    private void trackSelection(Snapshot s) {
        if (!s.dsAttached()) {
            dsAttached = false;
            return;
        }
        if (!dsAttached) {
            dsAttached = true;
            lastSeenId = s.selectedId();
            if (choice != null && s.selectedId() == pickedId) {
                return; // the pick made this boot, restored after a Driver Station reconnect
            }
            restoredKnown = true;
            restoredId = s.selectedId();
            pendingId = null;
            clearChoice();
            return;
        }
        if (s.enabled() || s.selectedId() == lastSeenId) {
            return; // a change while enabled is seen at the next disable
        }
        lastSeenId = s.selectedId();
        pendingId = s.opModesSupported() && packById.containsKey(lastSeenId) ? lastSeenId : null;
        if (choice != null && lastSeenId != pickedId) {
            clearChoice();
        }
    }

    private void clearChoice() {
        choice = null;
        pickedId = 0;
        restVoltsAtChoice = 0.0;
    }

    /**
     * Call on the disabled-to-enabled edge, before anything in that loop can command an output.
     * Decides and latches whether this enable may leave neutral.
     */
    public void onEnableEdge(Snapshot s) {
        fmsSeen |= s.fmsAttached();
        selectedId = s.selectedId();
        opModesSupported = s.opModesSupported();
        decide();
        enabled = true;
    }

    private void decide() {
        reason = fmsSeen ? Reason.NONE : readiness();
        allowed = reason == Reason.NONE;
        decided = true;
        enabledPackId = packId();
    }

    /** What an enable now would get, ignoring an FMS. */
    private Reason readiness() {
        if (!opModesSupported) {
            return Reason.NO_OPMODE_SUPPORT;
        }
        if (picked()) {
            return Reason.NONE;
        }
        if (restoredKnown && selectedId == restoredId && packById.containsKey(selectedId)) {
            return Reason.RESTORED;
        }
        return Reason.NO_PICK;
    }

    /** Why an enable now would be held, or NONE if it would be allowed. */
    public Reason wouldHold() {
        return fmsSeen ? Reason.NONE : readiness();
    }

    /** The selected op mode is the battery op mode picked this boot. */
    public boolean picked() {
        return opModesSupported && choice != null && pendingId == null && selectedId == pickedId;
    }

    /**
     * The pick this boot; on an FMS, else the battery op mode last selected (even if only
     * remembered), else the persisted pack; else {@code UNKNOWN}.
     */
    public String packId() {
        if (choice != null) {
            return choice;
        }
        if (fmsSeen) {
            if (lastSelectedPack != null) {
                return lastSelectedPack;
            }
            if (persisted != null) {
                return persisted;
            }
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
        return enabled ? !allowed : wouldHold() != Reason.NONE;
    }

    /** Rest voltage sampled when the current pick was applied; 0 with no pick. */
    public double restVoltsAtChoice() {
        return restVoltsAtChoice;
    }

    public boolean freshlyCharged() {
        return choice != null && isFresh(restVoltsAtChoice);
    }

    public static boolean isFresh(double restVolts) {
        return restVolts >= FRESH_VOLTS;
    }

    /** A pick waiting for the rest voltage, as a pack id; or null. */
    public String pendingChoice() {
        return pendingId == null ? null : packById.get(pendingId);
    }

    /** The pack picked this boot, or null. */
    public String choice() {
        return choice;
    }

    /** The selection the Driver Station restored when it attached, or 0 before it attached. */
    public long restoredId() {
        return restoredKnown ? restoredId : 0;
    }

    public boolean fmsSeen() {
        return fmsSeen;
    }

    /** A newly applied pick to save on the robot, once; or null. */
    public String takeToPersist() {
        String value = toPersist;
        toPersist = null;
        return value;
    }
}
