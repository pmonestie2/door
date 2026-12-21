package com.pierre.catdoorcamera;

import java.nio.ByteBuffer;
import java.util.Arrays;

/** Standalone JVM checks for legacy mDNS replies. Run with java -ea. */
public final class PiDiscoveryTest {
    /** Check compressed and literal owners, truncated packets and mismatched replies. */
    public static void main(String[] args) {
        byte[] name = {5,'p','i','c','a','t',5,'l','o','c','a','l',0};
        short id = 123;
        for (byte[] owner : new byte[][] {name, {(byte) 0xc0,12}}) {
            ByteBuffer packet = ByteBuffer.allocate(64);
            packet.putShort(id).putShort((short) 0x8400).putShort((short) 1).putShort((short) 1);
            packet.position(12);
            packet.put(name).putInt(65537).put(owner).putInt(65537).putInt(10).putShort((short) 4);
            packet.putInt(0xc0000201);
            byte[] data = Arrays.copyOf(packet.array(), packet.position());
            assert "192.0.2.1".equals(PiDiscovery.answer(ByteBuffer.wrap(data), id));
            for (int i = 0; i < data.length; i++) {
                assert PiDiscovery.answer(ByteBuffer.wrap(data, 0, i), id) == null;
            }
            assert PiDiscovery.answer(ByteBuffer.wrap(data), (short) 456) == null;
            data[13] = 'x';
            assert PiDiscovery.answer(ByteBuffer.wrap(data), id) == null;
        }
    }
}
