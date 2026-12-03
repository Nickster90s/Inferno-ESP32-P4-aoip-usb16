#!/usr/bin/python3
"""Load test for many small flows: the PC asks the board for N flows of one
channel each ("one per loudspeaker") and checks that every packet comes.

  tx16.py <board ip> <my ip> <rate> <flows> <fpp> <seconds>

Needs the device latency at 1 ms or more for more than 4 flows (aoip_tx.h).
Prints, per flow, the reply code, the packet rate and timestamp steps that are
not exactly fpp (= lost or late-built packets).
"""
import socket, struct, sys, time, threading
BOARD, MYIP, RATE, NFLOWS, FPP, SECS = sys.argv[1], sys.argv[2], int(sys.argv[3]), int(sys.argv[4]), int(sys.argv[5]), float(sys.argv[6])


def request(sock, seq, chans, fpp, port, name=b"tx16"):
    host = b"tx16-pc"; nch = len(chans); so = 0x26 + nch * 2 + 10
    strings = host + b"\0"; fn_off = len(strings) + so; strings += name + b"\0"
    while (len(strings) + so) % 8: strings += b"\0"
    blob_off = len(strings) + so
    strings += struct.pack(">HH", 0x0802, port) + socket.inet_aton(MYIP)
    b = struct.pack(">HIIHHH", so, RATE, 24, 1, nch, blob_off) + b"".join(struct.pack(">H", c) for c in chans)
    b += struct.pack(">HHHHH", 0x1c + 2 * nch, 0x0a00, 2, fpp, fn_off) + bytes(12)
    pkt = struct.pack(">HHHHH", 0x1102, 10 + len(b + strings), seq, 0x0100, 0) + b + strings
    sock.sendto(pkt, (BOARD, 4455)); r = sock.recv(200)
    return struct.unpack(">H", r[8:10])[0], r[10:16]


ctl = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); ctl.bind((MYIP, 0)); ctl.settimeout(2)
socks = []; handles = []; ok = []
for i in range(NFLOWS):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 << 20)
    s.bind((MYIP, 15100 + i)); s.settimeout(0.5); socks.append(s)
for i in range(NFLOWS):
    code, h = request(ctl, 10 + i, [i % 16 + 1], FPP, 15100 + i)
    handles.append(h); ok.append(code == 1)
print("accepted %d of %d flows (codes: 1 = ok)" % (sum(ok), NFLOWS))
res = [None] * NFLOWS


def rx(i):
    s = socks[i]; ts = []; n = 0; t_end = time.time() + SECS; last_ka = 0; t0 = t1 = None
    while time.time() < t_end:
        try: d, a = s.recvfrom(2048)
        except socket.timeout: continue
        now = time.monotonic(); t0 = t0 or now; t1 = now; n += 1
        ts.append(struct.unpack(">II", d[1:9]))
        if time.time() - last_ka > 0.2: s.sendto(b"\x02\x00\x00\x00\x00\x00\x00\x00", a); last_ka = time.time()
    res[i] = (n, ts, t0, t1)


th = [threading.Thread(target=rx, args=(i,)) for i in range(NFLOWS) if ok[i]]
[t.start() for t in th]; [t.join() for t in th]
for i, h in enumerate(handles):
    if not ok[i]: continue
    ctl.sendto(struct.pack(">HHHHH", 0x1102, 16, 50 + i, 0x0101, 0) + h, (BOARD, 4455))
    try: ctl.recv(100)
    except Exception: pass
tot = 0; bad = 0
for i in range(NFLOWS):
    if not ok[i] or not res[i] or res[i][0] < 2: continue
    n, ts, t0, t1 = res[i]
    idx = [s * RATE + u for s, u in ts]
    steps = sum(1 for a, b in zip(idx, idx[1:]) if b - a != FPP)
    tot += n; bad += steps
    print("flow %2d: %6d packets, %5.0f/s, timestamp steps != fpp: %d" % (i, n, n / (t1 - t0), steps))
print("total %d packets, %d irregular steps" % (tot, bad))
