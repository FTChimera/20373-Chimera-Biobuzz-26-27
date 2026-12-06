package org.firstinspires.ftc.teamcode.sim.solversscope;

import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

import java.io.File;
import java.nio.ByteBuffer;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;

import static org.junit.Assert.*;

/**
 * Byte-level checks for {@link RlogWriter}: the file must parse the
 * way SolversScope's RLOGDecoder parses it (revision 2, big-endian,
 * [0x00][double] cycle, [0x01] key def, [0x02] value update).
 */
public class RlogWriterTest {
    @Rule public final TemporaryFolder temp = new TemporaryFolder();

    @Test public void writesRevisionTimestampKeyDefAndValues() throws Exception {
        File file = temp.newFile("test.rlog");
        try (RlogWriter writer = new RlogWriter(file)) {
            writer.cycle(0.0);
            writer.putDouble("A/B", 1.5);
            writer.putString("A/C", "hi");
            writer.putPose2d("A/P", 1.0, 2.0, 0.5);
            writer.cycle(0.02);
            writer.putDouble("A/B", 2.5);
        }
        byte[] bytes = Files.readAllBytes(file.toPath());
        ByteBuffer buffer = ByteBuffer.wrap(bytes);
        assertEquals("revision", 2, buffer.get());
        assertEquals("first cycle marker", 0, buffer.get());
        assertEquals(0.0, buffer.getDouble(), 0.0);
        assertKeyDef(buffer, 0, "A/B", "double");
        assertValue(buffer, 0, 8);
        assertEquals(1.5, buffer.getDouble(), 0.0);
        assertKeyDef(buffer, 1, "A/C", "string");
        assertValue(buffer, 1, 2);
        byte[] text = new byte[2];
        buffer.get(text);
        assertEquals("hi", new String(text, StandardCharsets.UTF_8));
        assertKeyDef(buffer, 2, "A/P", "struct:Pose2d");
        assertValue(buffer, 2, 24);
        assertEquals(1.0, buffer.getDouble(), 0.0);
        assertEquals(2.0, buffer.getDouble(), 0.0);
        assertEquals(0.5, buffer.getDouble(), 0.0);
        assertEquals("second cycle marker", 0, buffer.get());
        assertEquals(0.02, buffer.getDouble(), 0.0);
        // A/B is already defined: no second key def, just the update.
        assertValue(buffer, 0, 8);
        assertEquals(2.5, buffer.getDouble(), 0.0);
        assertFalse("no trailing bytes", buffer.hasRemaining());
    }

    @Test public void putBeforeCycleThrows() throws Exception {
        File file = temp.newFile("test.rlog");
        try (RlogWriter writer = new RlogWriter(file)) {
            try {
                writer.putDouble("A/B", 1.0);
                fail("expected IllegalStateException");
            } catch (IllegalStateException expected) {
                // A key def before any timestamp would corrupt the stream.
            }
        }
    }

    @Test public void schemaRawEntryRoundTripsAsBytes() throws Exception {
        File file = temp.newFile("test.rlog");
        try (RlogWriter writer = new RlogWriter(file)) {
            writer.cycle(0.0);
            writer.putRaw("/.schema/struct:Pose2d", "structschema",
                    "Translation2d translation;Rotation2d rotation".getBytes(StandardCharsets.UTF_8));
        }
        byte[] bytes = Files.readAllBytes(file.toPath());
        ByteBuffer buffer = ByteBuffer.wrap(bytes);
        assertEquals(2, buffer.get());
        assertEquals(0, buffer.get());
        assertEquals(0.0, buffer.getDouble(), 0.0);
        assertKeyDef(buffer, 0, "/.schema/struct:Pose2d", "structschema");
        assertValue(buffer, 0, 45);
        byte[] schema = new byte[45];
        buffer.get(schema);
        assertEquals("Translation2d translation;Rotation2d rotation",
                new String(schema, StandardCharsets.UTF_8));
    }

    private static void assertKeyDef(ByteBuffer buffer, int id, String key, String type) {
        assertEquals("key def marker", 1, buffer.get());
        assertEquals(id, buffer.getShort());
        int keyLen = buffer.getShort() & 0xFFFF;
        byte[] keyBytes = new byte[keyLen];
        buffer.get(keyBytes);
        assertEquals(key, new String(keyBytes, StandardCharsets.UTF_8));
        int typeLen = buffer.getShort() & 0xFFFF;
        byte[] typeBytes = new byte[typeLen];
        buffer.get(typeBytes);
        assertEquals(type, new String(typeBytes, StandardCharsets.UTF_8));
    }

    private static void assertValue(ByteBuffer buffer, int id, int payloadLen) {
        assertEquals("value marker", 2, buffer.get());
        assertEquals(id, buffer.getShort());
        assertEquals(payloadLen, buffer.getShort() & 0xFFFF);
    }
}
