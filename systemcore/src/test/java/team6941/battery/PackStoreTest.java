// Copyright (c) 2026 Talos (FRC 6941, FRC 8810)
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package team6941.battery;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Optional;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

class PackStoreTest {
    @TempDir Path dir;

    private PackStore store(Path path) {
        return new PackStore(path, BatteryPacks.defaultPacks());
    }

    @Test
    void missingFileReadsEmpty() {
        assertEquals(Optional.empty(), store(dir.resolve("none.txt")).read());
    }

    @Test
    void roundTripAndOverwrite() {
        var store = store(dir.resolve("sub").resolve("pack.txt"));
        assertTrue(store.write("B03", "note"));
        assertEquals(Optional.of("B03"), store.read());
        assertTrue(store.write(BatteryPacks.NOTEST, "note"));
        assertEquals(Optional.of(BatteryPacks.NOTEST), store.read());
        assertFalse(Files.exists(dir.resolve("sub").resolve("pack.txt.tmp")));
    }

    @Test
    void invalidValuesAreNeitherWrittenNorRead() throws Exception {
        Path path = dir.resolve("pack.txt");
        var store = store(path);
        assertFalse(store.write("B99", "note"));
        assertFalse(store.write(BatteryPacks.UNKNOWN, "note"));
        Files.writeString(path, "garbage\n");
        assertEquals(Optional.empty(), store.read());
        Files.writeString(path, "");
        assertEquals(Optional.empty(), store.read());
    }
}
