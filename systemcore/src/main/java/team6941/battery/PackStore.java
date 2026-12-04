// Copyright (c) 2026 Talos (FRC 6941, FRC 8810)
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package team6941.battery;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.AtomicMoveNotSupportedException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardCopyOption;
import java.util.List;
import java.util.Optional;

/**
 * The last chosen pack, saved in a one-line text file on the robot so an FMS boot with no choice
 * still names a pack. Lives outside the deploy directory, which a deploy wipes.
 */
public final class PackStore {
    /** {@code ~/battery_gate_pack.txt}: on a SystemCore, {@code /home/systemcore/...}. */
    public static Path defaultPath() {
        return Path.of(System.getProperty("user.home"), "battery_gate_pack.txt");
    }

    private final Path path;
    private final List<String> packs;

    public PackStore(Path path, List<String> packs) {
        this.path = path;
        this.packs = List.copyOf(packs);
    }

    public Path path() {
        return path;
    }

    /** The saved choice, if the file exists and holds a valid one. Never throws. */
    public Optional<String> read() {
        try {
            if (!Files.isRegularFile(path)) {
                return Optional.empty();
            }
            List<String> lines = Files.readAllLines(path, StandardCharsets.UTF_8);
            if (lines.isEmpty()) {
                return Optional.empty();
            }
            String id = lines.get(0).trim();
            return BatteryPacks.isChoice(id, packs) ? Optional.of(id) : Optional.empty();
        } catch (IOException | RuntimeException e) {
            System.err.println("PackStore: could not read " + path + ": " + e);
            return Optional.empty();
        }
    }

    /**
     * Saves a choice: written to a temporary file, then moved over the old one, so a power cut
     * leaves either the old or the new pack, never half a file.
     *
     * @return whether it was saved
     */
    public boolean write(String id, String note) {
        if (!BatteryPacks.isChoice(id, packs)) {
            return false;
        }
        Path tmp = path.resolveSibling(path.getFileName() + ".tmp");
        try {
            Path dir = path.toAbsolutePath().getParent();
            if (dir != null) {
                Files.createDirectories(dir);
            }
            Files.writeString(tmp, id + "\n" + note + "\n", StandardCharsets.UTF_8);
            try {
                Files.move(
                        tmp,
                        path,
                        StandardCopyOption.REPLACE_EXISTING,
                        StandardCopyOption.ATOMIC_MOVE);
            } catch (AtomicMoveNotSupportedException e) {
                Files.move(tmp, path, StandardCopyOption.REPLACE_EXISTING);
            }
            return true;
        } catch (IOException | RuntimeException e) {
            System.err.println("PackStore: could not write " + path + ": " + e);
            return false;
        }
    }
}
