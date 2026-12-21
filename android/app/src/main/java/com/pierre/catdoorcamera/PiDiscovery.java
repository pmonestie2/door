package com.pierre.catdoorcamera;

import java.util.concurrent.TimeUnit;
import java.io.IOException;
import java.net.DatagramPacket;
import java.net.DatagramSocket;
import java.net.InetAddress;
import java.net.SocketTimeoutException;
import java.nio.ByteBuffer;
import java.util.concurrent.ThreadLocalRandom;

/** Legacy unicast mDNS lets older Android versions look up the Pi without a multicast listener. */
final class PiDiscovery {
    private static final byte[] NAME = {5,'p','i','c','a','t',5,'l','o','c','a','l',0};

    /** Returns:
     *     String: Fresh IPv4 address advertised for picat.local.
     * Raises:
     *     IOException: The network is unavailable or no matching answer arrived.
     */
    static String lookup() throws IOException {
        short id = (short) ThreadLocalRandom.current().nextInt();
        ByteBuffer query = ByteBuffer.allocate(12 + NAME.length + 4);
        query.putShort(id).putShort((short) 0).putShort((short) 1).position(12);
        query.put(NAME).putShort((short) 1).putShort((short) 1);
        try (DatagramSocket socket = new DatagramSocket()) {
            DatagramPacket request = new DatagramPacket(query.array(), query.capacity(),
                    InetAddress.getByName("224.0.0.251"), 5353);
            byte[] data = new byte[1500];
            for (int attempt = 0; attempt < 2; attempt++) {
                socket.send(request);
                long deadline = System.nanoTime() + TimeUnit.SECONDS.toNanos(1);
                long remaining;
                while ((remaining = deadline - System.nanoTime()) > 0) {
                    socket.setSoTimeout((int) TimeUnit.NANOSECONDS.toMillis(remaining) + 1);
                    DatagramPacket reply = new DatagramPacket(data, data.length);
                    try { socket.receive(reply); }
                    catch (SocketTimeoutException timeout) { break; }
                    if (reply.getPort() != 5353) continue;
                    String address = answer(ByteBuffer.wrap(data, 0, reply.getLength()), id);
                    if (address != null) return address;
                }
            }
        }
        throw new SocketTimeoutException("No mDNS answer for picat.local");
    }

    /** Returns:
     *     boolean: Whether the next bytes contain the requested DNS name.
     */
    private static boolean nameMatches(ByteBuffer packet) {
        if (packet.remaining() < NAME.length) return false;
        for (byte expected : NAME) {
            if (Character.toLowerCase((char) packet.get()) != expected) return false;
        }
        return true;
    }

    /** Returns:
     *     String: IPv4 from a matching legacy response, or null for unrelated or malformed data.
     */
    static String answer(ByteBuffer packet, short id) {
        if (packet.remaining() < 12 || packet.getShort() != id
                || (packet.getShort() & 0xfa0f) != 0x8000
                || packet.getShort() != 1 || packet.getShort() == 0) return null;
        packet.position(12);
        if (!nameMatches(packet) || packet.remaining() < 6 || packet.getInt() != 0x00010001) return null;
        // The answer owner can point back to the question at byte 12.
        if (packet.getShort(packet.position()) == (short) 0xc00c) packet.getShort();
        else if (!nameMatches(packet)) return null;
        if (packet.remaining() < 14 || packet.getShort() != 1 || (packet.getShort() & 0x7fff) != 1
                || packet.getInt() == 0 || packet.getShort() != 4) return null;
        return (packet.get() & 255) + "." + (packet.get() & 255) + "."
                + (packet.get() & 255) + "." + (packet.get() & 255);
    }
}
