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

import java.util.List;
import org.junit.jupiter.api.Test;

class BatteryGateLogicTest {
  private static final List<String> PACKS = BatteryPacks.defaultPacks();

  /** Builder for snapshots; defaults: disabled, no FMS, nothing chosen, listening, rest ready. */
  private static final class S {
    boolean enabled = false;
    boolean fms = false;
    String choice = null;
    boolean listening = true;
    double volts = 12.6;
    boolean restReady = true;

    BatteryGateLogic.Snapshot get() {
      return new BatteryGateLogic.Snapshot(enabled, fms, choice, listening, volts, restReady);
    }
  }

  private static BatteryGateLogic offField() {
    return new BatteryGateLogic(PACKS, null, false);
  }

  @Test
  void bootBlocksWithNoChoice() {
    var logic = offField();
    var s = new S();
    logic.update(s.get());
    assertEquals(BatteryPacks.UNKNOWN, logic.packId());
    assertTrue(logic.holdCommands(), "held ahead of the enable, so nothing scheduled at it runs");

    s.enabled = true;
    logic.onEnableEdge(s.get());
    logic.update(s.get());
    assertTrue(logic.gateBlocked());
    assertTrue(logic.holdCommands());
    assertEquals(BatteryGateLogic.Reason.NO_CHOICE, logic.reason());
    assertEquals(BatteryPacks.UNKNOWN, logic.enabledPackId());
  }

  @Test
  void choiceWhileDisabledAllowsTheNextEnable() {
    var logic = offField();
    var s = new S();
    logic.update(s.get());
    s.choice = "B03";
    s.volts = 12.61;
    logic.update(s.get());
    assertEquals("B03", logic.packId());
    assertEquals(12.61, logic.restVoltsAtChoice(), 1e-9);
    assertTrue(logic.freshlyCharged());
    assertEquals("B03", logic.takeToPersist());
    assertNull(logic.takeToPersist());

    s.enabled = true;
    logic.onEnableEdge(s.get());
    logic.update(s.get());
    assertTrue(logic.allowed());
    assertFalse(logic.holdCommands());
    assertEquals("B03", logic.enabledPackId());
  }

  @Test
  void choiceDuringEnableNeverStartsMotionAndAppliesAtDisable() {
    var logic = offField();
    var s = new S();
    logic.update(s.get());
    s.enabled = true;
    logic.onEnableEdge(s.get());
    logic.update(s.get());
    assertTrue(logic.gateBlocked());

    s.choice = "B05";
    logic.update(s.get());
    assertTrue(logic.gateBlocked());
    assertEquals("B05", logic.pendingChoice());
    assertEquals(BatteryPacks.UNKNOWN, logic.packId());

    // Rest voltage not ready yet right after disabling: still pending.
    s.enabled = false;
    s.restReady = false;
    logic.update(s.get());
    assertFalse(logic.gateBlocked());
    assertEquals("B05", logic.pendingChoice());
    assertNull(logic.choice());

    s.restReady = true;
    s.volts = 12.20;
    logic.update(s.get());
    assertNull(logic.pendingChoice());
    assertEquals("B05", logic.packId());
    assertFalse(logic.freshlyCharged());

    s.enabled = true;
    logic.onEnableEdge(s.get());
    assertTrue(logic.allowed());
    assertEquals("B05", logic.enabledPackId());
  }

  @Test
  void allowedIsLatchedUntilDisable() {
    var logic = offField();
    var s = new S();
    s.choice = "B01";
    logic.update(s.get());
    s.enabled = true;
    logic.onEnableEdge(s.get());
    assertTrue(logic.allowed());
    // auto -> teleop without a disable, chooser touched: stays as decided.
    s.choice = "B02";
    logic.update(s.get());
    assertTrue(logic.allowed());
    assertEquals("B01", logic.enabledPackId());
  }

  @Test
  void choicesBeforeListeningAreRejectedAndResetRequested() {
    var logic = offField();
    var s = new S();
    s.listening = false;
    s.choice = "B07"; // Elastic re-sending last boot's pick
    logic.update(s.get());
    assertNull(logic.choice());
    assertEquals(1, logic.rejectedChoices());
    assertTrue(logic.takeResetRequest());
    assertFalse(logic.takeResetRequest());

    // The reset lands, then a person chooses.
    s.choice = null;
    logic.update(s.get());
    s.listening = true;
    logic.update(s.get());
    assertNull(logic.choice(), "the old value staying put is not a choice");
    s.choice = "B07";
    logic.update(s.get());
    assertEquals("B07", logic.choice());
  }

  @Test
  void staleValueNeverResetIsNotAChoice() {
    var logic = offField();
    var s = new S();
    s.listening = false;
    s.choice = "B07";
    logic.update(s.get());
    // The value stays on the topic after the quiet period: still nothing chosen, still held.
    s.listening = true;
    logic.update(s.get());
    assertNull(logic.choice());
    s.enabled = true;
    logic.onEnableEdge(s.get());
    assertTrue(logic.gateBlocked());
  }

  @Test
  void notATestIsAChoice() {
    var logic = offField();
    var s = new S();
    s.choice = BatteryPacks.NOTEST;
    logic.update(s.get());
    assertEquals(BatteryPacks.NOTEST, logic.packId());
    s.enabled = true;
    logic.onEnableEdge(s.get());
    assertTrue(logic.allowed());
    assertEquals(BatteryPacks.NOTEST, logic.enabledPackId());
  }

  @Test
  void invalidChooserValueIsIgnored() {
    var logic = offField();
    var s = new S();
    s.choice = "none";
    logic.update(s.get());
    assertNull(logic.choice());
    assertEquals(0, logic.rejectedChoices());
  }

  @Test
  void fmsResolutionOrder() {
    // Persisted pack, no choice.
    var logic = new BatteryGateLogic(PACKS, "B04", true);
    assertEquals("B04", logic.packId());
    // Chooser beats persisted.
    var s = new S();
    s.fms = true;
    s.choice = "B09";
    logic.update(s.get());
    assertEquals("B09", logic.packId());

    // Nothing persisted (or garbage): UNKNOWN.
    var none = new BatteryGateLogic(PACKS, "garbage", true);
    assertEquals(BatteryPacks.UNKNOWN, none.packId());

    // Persisted is ignored off the field: a choice is needed every boot.
    var off = new BatteryGateLogic(PACKS, "B04", false);
    assertEquals(BatteryPacks.UNKNOWN, off.packId());
  }

  @Test
  void fmsSeenWhileDisabledUsesPersistedPack() {
    var logic = new BatteryGateLogic(PACKS, "B04", false);
    var s = new S();
    s.fms = true;
    logic.update(s.get());
    assertEquals("B04", logic.packId());
    s.enabled = true;
    logic.onEnableEdge(s.get());
    assertTrue(logic.allowed());
    assertEquals("B04", logic.enabledPackId());
  }

  @Test
  void fmsNeverBlocksAndIsSticky() {
    var logic = new BatteryGateLogic(PACKS, null, false);
    var s = new S();
    s.fms = true;
    logic.update(s.get());
    s.fms = false; // FMS link blip at the edge
    s.enabled = true;
    logic.onEnableEdge(s.get());
    assertTrue(logic.allowed());
    assertEquals(BatteryPacks.UNKNOWN, logic.enabledPackId());
  }

  @Test
  void fmsAppearingDuringHeldEnableReleases() {
    var logic = offField();
    var s = new S();
    logic.update(s.get());
    s.enabled = true;
    logic.onEnableEdge(s.get());
    assertTrue(logic.gateBlocked());
    s.fms = true;
    logic.update(s.get());
    assertTrue(logic.allowed());
  }

  @Test
  void programStartingEnabledIsHeldOffFieldAllowedOnFms() {
    var off = offField();
    var s = new S();
    s.enabled = true;
    off.update(s.get());
    assertTrue(off.gateBlocked());

    var fms = new BatteryGateLogic(PACKS, "B03", true);
    fms.update(s.get());
    assertTrue(fms.allowed());
    assertEquals("B03", fms.enabledPackId());
  }

  @Test
  void freshnessThreshold() {
    assertTrue(BatteryGateLogic.isFresh(12.45));
    assertTrue(BatteryGateLogic.isFresh(12.80));
    assertFalse(BatteryGateLogic.isFresh(12.449));
    assertFalse(BatteryGateLogic.isFresh(12.30));
    assertFalse(offField().freshlyCharged(), "nothing chosen yet");
  }

  @Test
  void newChoiceReplacesOldWhileDisabled() {
    var logic = offField();
    var s = new S();
    s.choice = "B03";
    logic.update(s.get());
    s.choice = "B06";
    s.volts = 12.50;
    logic.update(s.get());
    assertEquals("B06", logic.packId());
    assertEquals(12.50, logic.restVoltsAtChoice(), 1e-9);
  }

  // The gate calls only update() each loop; the enable is seen there, not in a separate hook.

  @Test
  void holdIsInPlaceBeforeTheEnableAndStaysForIt() {
    var logic = offField();
    var s = new S();
    logic.update(s.get());
    assertTrue(logic.holdCommands());

    s.enabled = true;
    logic.update(s.get());
    assertTrue(logic.gateBlocked());
    assertTrue(logic.holdCommands());
  }

  @Test
  void choiceWhileDisabledDropsTheHoldBeforeTheEnable() {
    var logic = offField();
    var s = new S();
    logic.update(s.get());
    assertTrue(logic.holdCommands());

    s.choice = "B02";
    logic.update(s.get());
    assertFalse(logic.holdCommands());

    s.enabled = true;
    logic.update(s.get());
    assertTrue(logic.allowed());
    assertFalse(logic.holdCommands());
  }

  @Test
  void choiceWaitsForARestVoltageBeforeTheHoldDrops() {
    var logic = offField();
    var s = new S();
    s.restReady = false;
    s.choice = "B02";
    logic.update(s.get());
    assertTrue(logic.holdCommands());

    s.restReady = true;
    logic.update(s.get());
    assertFalse(logic.holdCommands());
  }

  @Test
  void choiceDuringAHeldEnableKeepsTheHoldUntilDisable() {
    var logic = offField();
    var s = new S();
    logic.update(s.get());
    s.enabled = true;
    logic.update(s.get());
    assertTrue(logic.holdCommands());

    s.choice = "B04";
    logic.update(s.get());
    assertTrue(logic.holdCommands(), "a choice made while enabled never starts motion");

    s.enabled = false;
    logic.update(s.get());
    assertFalse(logic.holdCommands());
    assertEquals("B04", logic.packId());
  }

  @Test
  void anFmsNeverHolds() {
    var logic = new BatteryGateLogic(PACKS, "B05", true);
    var s = new S();
    s.fms = true;
    logic.update(s.get());
    assertFalse(logic.holdCommands());

    s.enabled = true;
    logic.update(s.get());
    assertFalse(logic.holdCommands());
    assertEquals("B05", logic.packId());
  }

  @Test
  void anFmsAppearingDuringAHeldEnableReleasesIt() {
    var logic = offField();
    var s = new S();
    logic.update(s.get());
    s.enabled = true;
    logic.update(s.get());
    assertTrue(logic.holdCommands());

    s.fms = true;
    logic.update(s.get());
    assertFalse(logic.holdCommands());
  }
}
