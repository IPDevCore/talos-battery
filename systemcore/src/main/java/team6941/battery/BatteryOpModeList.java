// Copyright (c) 2026 Talos (FRC 6941, FRC 8810)
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package team6941.battery;

import java.util.ArrayList;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import org.wpilib.driverstation.RobotState;
import org.wpilib.hardware.hal.OpModeOption;
import org.wpilib.hardware.hal.RobotMode;

/**
 * The fixed teleop op-mode list this gate publishes once at boot: {@value BatteryPacks#PLACEHOLDER}
 * first, then "Teleop · B01" .. "Teleop · B10", then "Teleop · {@value BatteryPacks#NOTEST_LABEL}".
 * It never changes afterwards: the 2027 Driver Station only shows a changed list after it restarts.
 * Other op modes (autonomous, utility) are left alone.
 *
 * <p>The op-mode ids only label a choice on the Driver Station. {@code IterativeRobotBase} never
 * reads them, which is why {@link BatteryGate} maps the selected id to a pack itself.
 */
final class BatteryOpModeList {
    private final List<String> names;
    private final Map<Long, String> packById;
    private final Map<Long, String> nameById;
    private final long placeholderId;

    /**
     * @param packs pack ids, in list order
     * @param publish false in log replay: ids are computed the way {@code addOpMode} does, but
     *     nothing is sent to the HAL
     */
    BatteryOpModeList(List<String> packs, boolean publish) {
        List<String> choices = new ArrayList<>(packs);
        choices.add(BatteryPacks.NOTEST);

        List<String> allNames = new ArrayList<>();
        Map<Long, String> packs0 = new LinkedHashMap<>();
        Map<Long, String> names0 = new LinkedHashMap<>();

        allNames.add(BatteryPacks.PLACEHOLDER);
        placeholderId = add(BatteryPacks.PLACEHOLDER, publish);
        names0.put(placeholderId, BatteryPacks.PLACEHOLDER);
        for (String pack : choices) {
            String name = BatteryPacks.teleopName(pack);
            allNames.add(name);
            long id = add(name, publish);
            packs0.put(id, pack);
            names0.put(id, name);
        }
        if (names0.size() != allNames.size()) {
            throw new IllegalStateException("battery op-mode ids collide: " + allNames);
        }
        if (publish) {
            // One publish with the whole list, before code-ready. Never again.
            RobotState.publishOpModes();
        }
        names = Collections.unmodifiableList(allNames);
        packById = Collections.unmodifiableMap(packs0);
        nameById = Collections.unmodifiableMap(names0);
    }

    private static long add(String name, boolean publish) {
        return publish
                ? RobotState.addOpMode(RobotMode.TELEOPERATED, name)
                : OpModeOption.makeId(RobotMode.TELEOPERATED, name.hashCode());
    }

    /** Op-mode id to pack id (B01.., {@link BatteryPacks#NOTEST}); the placeholder is not in it. */
    Map<Long, String> packById() {
        return packById;
    }

    /** All published names, in list order. */
    List<String> names() {
        return names;
    }

    long placeholderId() {
        return placeholderId;
    }

    /** The name of one of these op modes, or "" for any other id. */
    String nameOf(long id) {
        return nameById.getOrDefault(id, "");
    }
}
