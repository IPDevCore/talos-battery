// Copyright (c) 2026 Talos (FRC 6941, FRC 8810)
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package team6941.battery;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Map;
import team6941.battery.BatteryGateLogic.Reason;
import org.junit.jupiter.api.Test;

class BatteryGateLogicTest {
    /** Ids as replay computes them (no HAL needed). */
    private static final BatteryOpModeList LIST =
            new BatteryOpModeList(BatteryPacks.defaultPacks(), false);

    private static final Map<Long, String> PACK_BY_ID = LIST.packById();
    private static final long PLACEHOLDER = LIST.placeholderId();

    private static long id(String pack) {
        for (var e : PACK_BY_ID.entrySet()) {
            if (e.getValue().equals(pack)) {
                return e.getKey();
            }
        }
        throw new IllegalArgumentException(pack);
    }

    /** Builder for snapshots; defaults: disabled, no FMS, DS attached on the placeholder. */
    private static final class S {
        boolean enabled = false;
        boolean fms = false;
        boolean ds = true;
        boolean opModes = true;
        long selected = PLACEHOLDER;
        double volts = 12.6;
        boolean restReady = true;

        BatteryGateLogic.Snapshot get() {
            return new BatteryGateLogic.Snapshot(
                    enabled, fms, ds, opModes, selected, volts, restReady);
        }
    }

    private static BatteryGateLogic offField() {
        return new BatteryGateLogic(PACK_BY_ID, null, false);
    }

    private static void enable(BatteryGateLogic logic, S s) {
        s.enabled = true;
        logic.onEnableEdge(s.get());
        logic.update(s.get());
    }

    private static void disable(BatteryGateLogic logic, S s) {
        s.enabled = false;
        logic.update(s.get());
    }

    @Test
    void placeholderAtBootIsHeld() {
        var logic = offField();
        var s = new S();
        logic.update(s.get());
        assertEquals(BatteryPacks.UNKNOWN, logic.packId());
        assertEquals(Reason.NO_PICK, logic.wouldHold());

        enable(logic, s);
        assertTrue(logic.gateBlocked());
        assertTrue(logic.holdCommands());
        assertEquals(Reason.NO_PICK, logic.reason());
        assertEquals(BatteryPacks.UNKNOWN, logic.enabledPackId());
    }

    @Test
    void pickWhileDisabledAllowsAndPersists() {
        var logic = offField();
        var s = new S();
        logic.update(s.get());
        s.selected = id("B03");
        s.volts = 12.61;
        logic.update(s.get());
        assertTrue(logic.picked());
        assertEquals("B03", logic.packId());
        assertEquals(12.61, logic.restVoltsAtChoice(), 1e-9);
        assertTrue(logic.freshlyCharged());
        assertEquals("B03", logic.takeToPersist());
        assertNull(logic.takeToPersist());

        enable(logic, s);
        assertTrue(logic.allowed());
        assertFalse(logic.holdCommands());
        assertEquals("B03", logic.enabledPackId());
    }

    @Test
    void restoredSelectionIsNotAPick() {
        var logic = new BatteryGateLogic(PACK_BY_ID, "B05", false);
        var s = new S();
        s.selected = id("B05"); // the DS restored last time's choice
        logic.update(s.get());
        assertFalse(logic.picked());
        assertEquals(id("B05"), logic.restoredId());
        assertEquals(BatteryPacks.UNKNOWN, logic.packId());
        assertNull(logic.takeToPersist());
        assertEquals(Reason.RESTORED, logic.wouldHold());

        enable(logic, s);
        assertTrue(logic.gateBlocked());
        assertEquals(Reason.RESTORED, logic.reason());
    }

    @Test
    void selectionBeforeTheDsAttachesIsRecordedAtAttach() {
        var logic = offField();
        var s = new S();
        s.ds = false;
        s.selected = 0;
        logic.update(s.get());
        s.ds = true;
        s.selected = id("B02"); // first data from the DS carries its restored selection
        logic.update(s.get());
        assertFalse(logic.picked());
        assertEquals(Reason.RESTORED, logic.wouldHold());
    }

    @Test
    void changeAwayAndBackIsAPick() {
        var logic = offField();
        var s = new S();
        s.selected = id("B05");
        logic.update(s.get());
        assertFalse(logic.picked());

        s.selected = PLACEHOLDER;
        logic.update(s.get());
        assertFalse(logic.picked());
        s.selected = id("B05");
        logic.update(s.get());
        assertTrue(logic.picked());
        assertEquals("B05", logic.takeToPersist());

        enable(logic, s);
        assertTrue(logic.allowed());
    }

    @Test
    void placeholderIsNeverAPick() {
        var logic = offField();
        var s = new S();
        s.selected = id("B01");
        logic.update(s.get());
        s.selected = PLACEHOLDER; // changed, but to the placeholder
        logic.update(s.get());
        assertFalse(logic.picked());
        assertNull(logic.takeToPersist());
        enable(logic, s);
        assertEquals(Reason.NO_PICK, logic.reason());
    }

    @Test
    void movingOffAPickToThePlaceholderDropsIt() {
        var logic = offField();
        var s = new S();
        logic.update(s.get());
        s.selected = id("B04");
        logic.update(s.get());
        assertTrue(logic.picked());
        s.selected = PLACEHOLDER;
        logic.update(s.get());
        assertFalse(logic.picked());
        assertEquals(BatteryPacks.UNKNOWN, logic.packId());
        assertFalse(logic.freshlyCharged());
    }

    @Test
    void notATestPickIsAllowedAsNotest() {
        var logic = offField();
        var s = new S();
        logic.update(s.get());
        s.selected = id(BatteryPacks.NOTEST);
        logic.update(s.get());
        assertTrue(logic.picked());
        assertEquals(BatteryPacks.NOTEST, logic.packId());
        assertEquals(BatteryPacks.NOTEST, logic.takeToPersist());
        enable(logic, s);
        assertTrue(logic.allowed());
        assertEquals(BatteryPacks.NOTEST, logic.enabledPackId());
    }

    @Test
    void pickWaitsForRestVoltage() {
        var logic = offField();
        var s = new S();
        logic.update(s.get());
        s.restReady = false;
        s.selected = id("B06");
        logic.update(s.get());
        assertFalse(logic.picked());
        assertEquals("B06", logic.pendingChoice());
        s.restReady = true;
        s.volts = 12.2;
        logic.update(s.get());
        assertTrue(logic.picked());
        assertFalse(logic.freshlyCharged());
        assertNull(logic.pendingChoice());
    }

    @Test
    void selectionChangeWhileEnabledIsIgnoredUntilDisable() {
        var logic = offField();
        var s = new S();
        logic.update(s.get());
        s.selected = id("B03");
        logic.update(s.get());
        logic.takeToPersist();
        enable(logic, s);
        assertTrue(logic.allowed());

        s.selected = id("B07"); // changed during the enable
        logic.update(s.get());
        assertTrue(logic.allowed(), "latched for this enable");
        assertNull(logic.pendingChoice());
        assertNull(logic.takeToPersist());
        assertEquals("B03", logic.choice());

        // Seen at disable: now it is the pick.
        disable(logic, s);
        assertEquals("B07", logic.choice());
        assertEquals("B07", logic.takeToPersist());
        enable(logic, s);
        assertTrue(logic.allowed());
        assertEquals("B07", logic.enabledPackId());
    }

    @Test
    void allowedIsLatchedUntilDisable() {
        var logic = offField();
        var s = new S();
        logic.update(s.get());
        enable(logic, s);
        assertTrue(logic.gateBlocked());
        s.selected = id("B03"); // impossible on the DS, but must not release a held enable
        logic.update(s.get());
        assertTrue(logic.gateBlocked());
        disable(logic, s);
        assertFalse(logic.gateBlocked());
        assertTrue(logic.picked());
        enable(logic, s);
        assertTrue(logic.allowed());
    }

    @Test
    void enableEdgeWithAnotherSelectionIsHeld() {
        var logic = offField();
        var s = new S();
        logic.update(s.get());
        s.selected = id("B03");
        logic.update(s.get());
        s.selected = id("B08"); // changed in the very loop that enables
        enable(logic, s);
        assertTrue(logic.gateBlocked());
    }

    @Test
    void dsReconnectRestoringThePickKeepsIt() {
        var logic = offField();
        var s = new S();
        logic.update(s.get());
        s.selected = id("B03");
        logic.update(s.get());
        s.ds = false;
        s.selected = 0;
        logic.update(s.get());
        s.ds = true;
        s.selected = id("B03");
        logic.update(s.get());
        assertTrue(logic.picked());
    }

    @Test
    void dsReconnectRestoringAnotherSelectionDropsThePick() {
        var logic = offField();
        var s = new S();
        logic.update(s.get());
        s.selected = id("B03");
        logic.update(s.get());
        s.ds = false;
        logic.update(s.get());
        s.ds = true;
        s.selected = id("B09"); // e.g. another laptop with its own memory
        logic.update(s.get());
        assertFalse(logic.picked());
        assertEquals(Reason.RESTORED, logic.wouldHold());
    }

    @Test
    void driverStationWithoutOpModesNeverPicks() {
        var logic = offField();
        var s = new S();
        s.opModes = false;
        s.selected = 0;
        logic.update(s.get());
        s.selected = id("B03");
        logic.update(s.get());
        assertFalse(logic.picked());
        assertNull(logic.takeToPersist());
        enable(logic, s);
        assertTrue(logic.gateBlocked());
        assertEquals(Reason.NO_OPMODE_SUPPORT, logic.reason());
    }

    @Test
    void fmsNeverBlocksAndUsesSelectedThenPersistedThenUnknown() {
        // Selected battery op mode, even if only remembered, beats persisted.
        var selected = new BatteryGateLogic(PACK_BY_ID, "B01", true);
        var s = new S();
        s.selected = id("B04");
        selected.update(s.get());
        assertFalse(selected.picked());
        assertEquals("B04", selected.packId());
        enable(selected, s);
        assertTrue(selected.allowed());
        assertEquals("B04", selected.enabledPackId());

        // No battery op mode selected: persisted.
        var persisted = new BatteryGateLogic(PACK_BY_ID, "B01", true);
        var p = new S();
        persisted.update(p.get());
        assertEquals("B01", persisted.packId());
        enable(persisted, p);
        assertTrue(persisted.allowed());
        assertEquals("B01", persisted.enabledPackId());

        // Nothing persisted (or garbage): UNKNOWN, still allowed.
        var unknown = new BatteryGateLogic(PACK_BY_ID, "garbage", true);
        var u = new S();
        unknown.update(u.get());
        assertEquals(BatteryPacks.UNKNOWN, unknown.packId());
        enable(unknown, u);
        assertTrue(unknown.allowed());
        assertEquals(BatteryPacks.UNKNOWN, unknown.enabledPackId());
    }

    @Test
    void fmsIsStickyAndReleasesAHeldEnable() {
        var logic = offField();
        var s = new S();
        logic.update(s.get());
        enable(logic, s);
        assertTrue(logic.gateBlocked());
        s.fms = true;
        logic.update(s.get());
        assertTrue(logic.allowed());

        s.fms = false; // FMS link blip
        disable(logic, s);
        enable(logic, s);
        assertTrue(logic.allowed());
    }

    @Test
    void programStartingEnabledIsHeldOffFieldAllowedOnFms() {
        var s = new S();
        s.enabled = true;
        var off = offField();
        off.update(s.get());
        assertTrue(off.gateBlocked());

        var fms = new BatteryGateLogic(PACK_BY_ID, "B03", true);
        fms.update(s.get());
        assertTrue(fms.allowed());
        assertEquals("B03", fms.enabledPackId());
    }

    @Test
    void freshnessThreshold() {
        assertTrue(BatteryGateLogic.isFresh(12.45));
        assertFalse(BatteryGateLogic.isFresh(12.44));
        assertFalse(BatteryGateLogic.isFresh(Double.NaN));
    }

    // The gate calls only update() each loop; the enable is seen there, not in a separate hook.

    private static void loop(BatteryGateLogic logic, S s) {
        logic.update(s.get());
    }

    @Test
    void holdIsInPlaceBeforeTheEnableAndStaysForIt() {
        var logic = offField();
        var s = new S();
        loop(logic, s);
        assertTrue(logic.holdCommands(), "held ahead of the enable, so nothing scheduled at it runs");

        s.enabled = true;
        loop(logic, s);
        assertTrue(logic.gateBlocked());
        assertTrue(logic.holdCommands());
    }

    @Test
    void pickWhileDisabledDropsTheHoldBeforeTheEnable() {
        var logic = offField();
        var s = new S();
        loop(logic, s);
        s.selected = id("B02");
        loop(logic, s);
        assertFalse(logic.holdCommands());

        s.enabled = true;
        loop(logic, s);
        assertTrue(logic.allowed());
        assertFalse(logic.holdCommands());
    }

    @Test
    void restoredSelectionKeepsTheHold() {
        var logic = offField();
        var s = new S();
        s.ds = false;
        loop(logic, s);
        s.ds = true;
        s.selected = id("B07");
        loop(logic, s);
        assertEquals(Reason.RESTORED, logic.wouldHold());
        assertTrue(logic.holdCommands());
    }

    @Test
    void pickDuringAHeldEnableKeepsTheHoldUntilDisable() {
        var logic = offField();
        var s = new S();
        loop(logic, s);
        s.enabled = true;
        loop(logic, s);
        s.selected = id("B04");
        loop(logic, s);
        assertTrue(logic.holdCommands(), "a pick made while enabled never starts motion");

        s.enabled = false;
        loop(logic, s);
        loop(logic, s);
        assertFalse(logic.holdCommands());
        assertEquals("B04", logic.packId());
    }

    @Test
    void anFmsNeverHolds() {
        var logic = new BatteryGateLogic(PACK_BY_ID, "B05", true);
        var s = new S();
        s.fms = true;
        loop(logic, s);
        assertFalse(logic.holdCommands());
        s.enabled = true;
        loop(logic, s);
        assertFalse(logic.holdCommands());
    }
}
