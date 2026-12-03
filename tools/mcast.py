#!/usr/bin/env python3
"""Create, delete and list multicast transmit flows on a device (ARC, port 4440).

  mcast.py <ip> create <flow id> <tx channel> [<tx channel> ...]   (0 = empty slot, at most 8)
  mcast.py <ip> delete <flow id>
  mcast.py <ip> list
  mcast.py <ip> listen <group> [seconds]      count the packets of a group (port 4321)

What Dante Controller sends for "Create multicast flow" (opcodes 0x2201 /
0x2202, layout from inferno arc_server.rs). A receiver subscribed to a channel
that is in such a flow joins the group instead of asking for its own flow.
"""
import socket, struct, sys, time

PORT, START, HDR = 4440, 0x1200, 10


def arc(ip, opcode, body=b""):
    pkt = struct.pack(">HHHHH", START, HDR + len(body), 1, opcode, 0) + body
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.settimeout(3)
    s.sendto(pkt, (ip, PORT))
    try:
        data, _ = s.recvfrom(2048)
    except socket.timeout:
        sys.exit("no reply")
    return struct.unpack(">H", data[8:10])[0], data


def main():
    ip, cmd = sys.argv[1], sys.argv[2]
    if cmd == "create":
        fid = int(sys.argv[3]); ch = [int(x) for x in sys.argv[4:]]
        desc = struct.pack(">HH10xH", fid, 2, len(ch)) + b"".join(struct.pack(">H", c) for c in ch) + struct.pack(">H", 0)
        body = struct.pack(">BBH", 1, 1, HDR + 4) + desc
        code, data = arc(ip, 0x2201, body)
        print("create flow %d: code 0x%04x, reply body %s" % (fid, code, data[HDR:].hex()))
    elif cmd == "delete":
        code, data = arc(ip, 0x2202, struct.pack(">HHH", 1, 0, int(sys.argv[3])))
        print("delete: code 0x%04x" % code)
    elif cmd == "list":
        code, data = arc(ip, 0x2200, struct.pack(">HHH", 1, 1, 0))
        n = data[HDR + 1]
        print("code 0x%04x, %d multicast flow(s)" % (code, n))
        for i in range(n):
            off = struct.unpack(">H", data[HDR + 2 + 2 * i:HDR + 4 + 2 * i])[0]
            fid, typ, rate, _, bits, _, nch, sock = struct.unpack(">HHIHHHHH", data[off:off + 18])
            chans = struct.unpack(">%dH" % nch, data[off + 18:off + 18 + 2 * nch])
            _, port, a, b, c, d = struct.unpack(">HHBBBB", data[sock:sock + 8])
            print("  flow %d type %d: %d Hz %d bit, channels %s -> %d.%d.%d.%d:%d" % (fid, typ, rate, bits, list(chans), a, b, c, d, port))
    elif cmd == "listen":
        group = sys.argv[3]; secs = float(sys.argv[4]) if len(sys.argv) > 4 else 3
        iface = sys.argv[5] if len(sys.argv) > 5 else "0.0.0.0"
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        s.bind(("", 4321))
        s.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, socket.inet_aton(group) + socket.inet_aton(iface))
        s.settimeout(0.5)
        n = 0; size = 0; src = None; end = time.time() + secs
        while time.time() < end:
            try:
                d, a = s.recvfrom(2048)
            except socket.timeout:
                continue
            n += 1; size = len(d); src = a
        print("%d packets in %.0f s = %.0f/s, %d bytes each, from %s" % (n, secs, n / secs, size, src))
    else:
        sys.exit(__doc__)


if __name__ == "__main__":
    main()
