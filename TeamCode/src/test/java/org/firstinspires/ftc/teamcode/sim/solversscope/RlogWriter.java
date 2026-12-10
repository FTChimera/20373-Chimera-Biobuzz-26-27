package org.firstinspires.ftc.teamcode.sim.solversscope;

import java.io.BufferedOutputStream;
import java.io.Closeable;
import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.OutputStream;
import java.nio.ByteBuffer;
import java.nio.charset.StandardCharsets;
import java.util.HashMap;
import java.util.Map;

/**
 * Minimal writer for the PsiKit RLOG revision 2 format, the format
 * SolversScope reads for robot-code sim logs (.rlog). Pure java.io /
 * java.nio, no PsiKit dependency: the format is small enough to write
 * directly, and this VM has no Gradle to fetch PsiKit with.
 *
 * <p>Format (from PsiKit's RLOGEncoder and SolversScope's RLOGDecoder,
 * both big-endian -- Java's ByteBuffer default):
 *
 * <pre>
 *   [0x02]                                   file revision, once
 *   per cycle:
 *     [0x00][double timestamp]               cycle start
 *     per new key (first use only):
 *       [0x01][short keyId][short keyLen][key UTF-8]
 *             [short typeLen][type UTF-8]    key definition
 *     per value:
 *       [0x02][short keyId][short payloadLen][payload]
 * </pre>
 *
 * <p>Type strings are the WPILOG names SolversScope's decoder knows:
 * "double" (8-byte double), "string" (UTF-8 bytes), "struct:Pose2d"
 * (24 bytes: x, y, heading as doubles) and "structschema" (UTF-8
 * schema text, on keys of the form "/.schema/struct:&lt;Type&gt;").
 * A key definition must come after a cycle start -- call
 * {@link #cycle(double)} before any put.
 */
public final class RlogWriter implements Closeable {
    public static final byte LOG_REVISION = 2;

    private final OutputStream out;
    private final Map<String, Short> keyIds = new HashMap<>();
    private short nextKeyId = 0;
    private boolean seenCycle;
    private boolean closed;

    public RlogWriter(File file) throws IOException {
        File parent = file.getParentFile();
        if (parent != null) {
            parent.mkdirs();
        }
        out = new BufferedOutputStream(new FileOutputStream(file));
        out.write(LOG_REVISION);
    }

    /** Starts a cycle at the given timestamp (seconds). Timestamps must increase. */
    public void cycle(double timestampSec) throws IOException {
        ensureOpen();
        ByteBuffer buffer = ByteBuffer.allocate(1 + Double.BYTES);
        buffer.put((byte) 0);
        buffer.putDouble(timestampSec);
        out.write(buffer.array());
        seenCycle = true;
    }

    public void putDouble(String key, double value) throws IOException {
        ByteBuffer buffer = ByteBuffer.allocate(Double.BYTES);
        buffer.putDouble(value);
        put(key, "double", buffer.array());
    }

    public void putString(String key, String value) throws IOException {
        put(key, "string", value.getBytes(StandardCharsets.UTF_8));
    }

    /** A raw payload with an explicit type string (structs, struct schemas). */
    public void putRaw(String key, String type, byte[] payload) throws IOException {
        put(key, type, payload);
    }

    /** A Pose2d struct: x, y in meters, heading in radians, CCW positive. */
    public void putPose2d(String key, double xMeters, double yMeters, double headingRadians)
            throws IOException {
        ByteBuffer buffer = ByteBuffer.allocate(3 * Double.BYTES);
        buffer.putDouble(xMeters);
        buffer.putDouble(yMeters);
        buffer.putDouble(headingRadians);
        put(key, "struct:Pose2d", buffer.array());
    }

    @Override
    public void close() throws IOException {
        if (closed) {
            return;
        }
        closed = true;
        out.flush();
        out.close();
    }

    private void put(String key, String type, byte[] payload) throws IOException {
        ensureOpen();
        if (!seenCycle) {
            throw new IllegalStateException("call cycle() before any put");
        }
        Short id = keyIds.get(key);
        if (id == null) {
            id = nextKeyId++;
            keyIds.put(key, id);
            byte[] keyBytes = key.getBytes(StandardCharsets.UTF_8);
            byte[] typeBytes = type.getBytes(StandardCharsets.UTF_8);
            ByteBuffer definition = ByteBuffer.allocate(
                    1 + Short.BYTES + Short.BYTES + keyBytes.length + Short.BYTES + typeBytes.length);
            definition.put((byte) 1);
            definition.putShort(id);
            definition.putShort((short) keyBytes.length);
            definition.put(keyBytes);
            definition.putShort((short) typeBytes.length);
            definition.put(typeBytes);
            out.write(definition.array());
        }
        ByteBuffer head = ByteBuffer.allocate(1 + Short.BYTES + Short.BYTES);
        head.put((byte) 2);
        head.putShort(id);
        head.putShort((short) payload.length);
        out.write(head.array());
        out.write(payload);
    }

    private void ensureOpen() throws IOException {
        if (closed) {
            throw new IOException("RlogWriter is closed");
        }
    }
}
