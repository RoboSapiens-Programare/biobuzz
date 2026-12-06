package org.firstinspires.ftc.teamcode.robot.FileTelemetry;

import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Files;
import java.nio.file.Path;
import org.json.JSONArray;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

class FileTelemetryTest {
    @Test
    void csvWritesHeaderOnceAndAppendsRows(@TempDir Path tempDir) throws Exception {
        java.io.File file = tempDir.resolve("telemetry.csv").toFile();
        FileTelemetry telemetry = new FileTelemetry(FileTelemetry.Type.CSV, file);
        telemetry.addField("action");
        telemetry.addField("value");

        telemetry.takeSnapshot("a", 1);
        telemetry.takeSnapshot("b", 2);
        telemetry.close();

        assertEquals(
                "action,value\na,1\nb,2\n",
                new String(Files.readAllBytes(file.toPath()), java.nio.charset.StandardCharsets.UTF_8));
        assertEquals(2, telemetry.getSnapshotCount());
    }

    @Test
    void csvTruncatesExistingFile(@TempDir Path tempDir) throws Exception {
        java.io.File file = tempDir.resolve("telemetry.csv").toFile();
        Files.write(file.toPath(), "old data\n".getBytes(java.nio.charset.StandardCharsets.UTF_8));

        FileTelemetry telemetry = new FileTelemetry(FileTelemetry.Type.CSV, file);
        telemetry.addField("action");
        telemetry.takeSnapshot("new");
        telemetry.close();

        assertEquals(
                "action\nnew\n",
                new String(Files.readAllBytes(file.toPath()), java.nio.charset.StandardCharsets.UTF_8));
    }

    @Test
    void jsonArrayAppendsAndReloadsRows(@TempDir Path tempDir) throws Exception {
        java.io.File file = tempDir.resolve("telemetry.json").toFile();
        FileTelemetry telemetry = new FileTelemetry(FileTelemetry.Type.JSON_ARRAY, file);
        telemetry.addField("action");
        telemetry.addField("value");

        telemetry.takeSnapshot("shoot", 1.5);
        telemetry.takeSnapshot("drive", 2.0);

        JSONArray array =
                new JSONArray(new String(Files.readAllBytes(file.toPath()), java.nio.charset.StandardCharsets.UTF_8));
        assertEquals(2, array.length());
        assertEquals("shoot", array.getJSONObject(0).getString("action"));
        assertEquals(2.0, array.getJSONObject(1).getDouble("value"), 1e-12);
        assertEquals(2, telemetry.getSnapshotCount());
    }

    @Test
    void jsonArrayRecoversFromMalformedFile(@TempDir Path tempDir) throws Exception {
        java.io.File file = tempDir.resolve("telemetry.json").toFile();
        Files.write(file.toPath(), "not json".getBytes(java.nio.charset.StandardCharsets.UTF_8));

        FileTelemetry telemetry = new FileTelemetry(FileTelemetry.Type.JSON_ARRAY, file);
        telemetry.addField("action");
        telemetry.takeSnapshot("shoot");

        JSONArray array =
                new JSONArray(new String(Files.readAllBytes(file.toPath()), java.nio.charset.StandardCharsets.UTF_8));
        assertEquals(1, array.length());
        assertEquals("shoot", array.getJSONObject(0).getString("action"));
    }

    @Test
    void jsonTypeWritesOneObjectPerLine(@TempDir Path tempDir) throws Exception {
        java.io.File file = tempDir.resolve("telemetry-lines.json").toFile();
        FileTelemetry telemetry = new FileTelemetry(FileTelemetry.Type.JSON, file);
        telemetry.addField("action");
        telemetry.addField("value");

        telemetry.takeSnapshot("a", 1);
        telemetry.takeSnapshot("b", 2);
        telemetry.close();

        assertEquals(
                "{\"action\":\"a\",\"value\":1}\n{\"action\":\"b\",\"value\":2}\n",
                new String(Files.readAllBytes(file.toPath()), java.nio.charset.StandardCharsets.UTF_8));
        assertEquals(2, telemetry.getSnapshotCount());
    }

    @Test
    void jsonArrayReloadsExistingRowsAndContinuesAppending(@TempDir Path tempDir) throws Exception {
        java.io.File file = tempDir.resolve("existing.json").toFile();
        Files.write(
                file.toPath(),
                "[{\"action\":\"a\"},{\"action\":\"b\"}]".getBytes(java.nio.charset.StandardCharsets.UTF_8));

        FileTelemetry telemetry = new FileTelemetry(FileTelemetry.Type.JSON_ARRAY, file);
        telemetry.addField("action");

        assertEquals(2, telemetry.getSnapshotCount());

        telemetry.takeSnapshot("c");
        telemetry.close();

        JSONArray array =
                new JSONArray(new String(Files.readAllBytes(file.toPath()), java.nio.charset.StandardCharsets.UTF_8));
        assertEquals(3, array.length());
        assertEquals("c", array.getJSONObject(2).getString("action"));
        assertEquals(3, telemetry.getSnapshotCount());
    }

    @Test
    void overwriteModeUsesStableDefaultNames(@TempDir Path tempDir) {
        FileTelemetry csv =
                new FileTelemetry(FileTelemetry.Type.CSV, tempDir.toString(), FileTelemetry.OverwriteMode.OVERWRITE);
        FileTelemetry json = new FileTelemetry(
                FileTelemetry.Type.JSON_ARRAY, tempDir.toString(), FileTelemetry.OverwriteMode.OVERWRITE);

        assertEquals("telemetry.csv", csv.getOutputFile().getName());
        assertEquals("telemetry.json", json.getOutputFile().getName());
    }

    @Test
    void dateAndTimestampModesIncludeTypeExtension(@TempDir Path tempDir) {
        FileTelemetry dated =
                new FileTelemetry(FileTelemetry.Type.JSON, tempDir.toString(), FileTelemetry.OverwriteMode.DATE_BASED);
        FileTelemetry stamped = new FileTelemetry(
                FileTelemetry.Type.CSV, tempDir.toString(), FileTelemetry.OverwriteMode.TIMESTAMP_BASED);

        String datedName = dated.getOutputFile().getName();
        assertTrue(datedName.startsWith("telemetry_"));
        assertTrue(datedName.endsWith(".json"));

        assertTrue(stamped.getOutputFile().getName().matches("telemetry_\\d+\\.csv"));
    }

    @Test
    void closeCanBeCalledRepeatedly(@TempDir Path tempDir) throws Exception {
        java.io.File file = tempDir.resolve("close.csv").toFile();
        FileTelemetry telemetry = new FileTelemetry(FileTelemetry.Type.CSV, file);
        telemetry.addField("action");
        telemetry.takeSnapshot("a");

        telemetry.close();
        assertDoesNotThrow(telemetry::close);

        assertEquals(
                "action\na\n", new String(Files.readAllBytes(file.toPath()), java.nio.charset.StandardCharsets.UTF_8));
        assertEquals(1, telemetry.getSnapshotCount());
    }
}
