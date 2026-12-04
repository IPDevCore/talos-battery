// Copyright (c) 2026 Talos (FRC 6941, FRC 8810)
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package team6941.battery;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/** Pack ids and dashboard labels used by {@link BatteryGate}. */
public final class BatteryPacks {
  /** Chosen "not a battery test": the robot may run, the run is not attributed to a pack. */
  public static final String NOTEST = "NOTEST";

  /** No pack known: nothing chosen this boot (and, on an FMS, nothing persisted). */
  public static final String UNKNOWN = "UNKNOWN";

  /** Dashboard label for {@link #NOTEST}. */
  public static final String NOTEST_LABEL = "不是电池测试";

  /** Default pack count: B01 to B10. */
  public static final int DEFAULT_COUNT = 10;

  private BatteryPacks() {}

  /** "B01" .. "Bnn". */
  public static List<String> defaultPacks() {
    List<String> packs = new ArrayList<>();
    for (int i = 1; i <= DEFAULT_COUNT; i++) {
      packs.add(String.format("B%02d", i));
    }
    return Collections.unmodifiableList(packs);
  }

  /** Whether the id is something a person can choose: a pack in the list or {@link #NOTEST}. */
  public static boolean isChoice(String id, List<String> packs) {
    return id != null && (NOTEST.equals(id) || packs.contains(id));
  }
}
