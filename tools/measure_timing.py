#!/usr/bin/env python3
"""Measures the beacon's timing against true UTC over its USB serial port.

The beacon prints a line for every position sentence it receives and for every
transmission, each stamped with its own millisecond counter (see "Diagnostic
output" in DEVELOPMENT.md). This script stamps the lines with the computer's
clock, corrects that clock by NTP, and reports

  * how long after the fix the GGA sentence is complete, which is what
    kSentenceLatencyMs in src/slot_clock.h assumes, and
  * where in the true UTC second each transmission started, against the slot
    it belongs in.

Runs on Windows and macOS. Needs pyserial. The beacon needs a fix: put it
where it sees the sky. Without a port it looks for the beacon itself; the
number is how many seconds to measure, 120 if left out.

    python measure_timing.py 240                         Windows
    python measure_timing.py COM15 240
    python3 measure_timing.py 240                        macOS
    python3 measure_timing.py /dev/cu.usbmodem1101 240
"""
import ctypes
import socket
import struct
import sys
import time

import serial
from serial.tools import list_ports

NTP_HOSTS = ("ptbtime1.ptb.de", "ptbtime2.ptb.de", "time.cloudflare.com", "time.google.com")
NTP_EPOCH = 2208988800

# What the firmware calls itself on USB: the first of "hwids" in
# boards/t1000e.json.
BEACON_USB_ID = (0x239A, 0x8029)

if sys.platform == "win32":
    _filetime = ctypes.c_uint64()

    def now():
        """UTC as unix seconds from the precise Windows clock. time.time() can
        be as coarse as 16 ms there, depending on the Python version."""
        ctypes.windll.kernel32.GetSystemTimePreciseAsFileTime(ctypes.byref(_filetime))
        return _filetime.value / 1e7 - 11644473600.0
else:
    def now():
        """UTC as unix seconds. Outside Windows time.time() is precise."""
        return time.time()


def find_port():
    """The serial port of the one beacon that is plugged in."""
    ports = sorted(list_ports.comports())
    found = [p.device for p in ports if (p.vid, p.pid) == BEACON_USB_ID]
    if len(found) == 1:
        return found[0]
    if found:
        sys.exit("more than one beacon found, name the port: " + ", ".join(found))
    sys.exit("no beacon found, name the port if it is one of these: "
             + (", ".join(p.device for p in ports) or "(no serial ports)"))


def ntp_query(host, timeout=1.0):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.settimeout(timeout)
    t1 = now()
    sock.sendto(b"\x23" + 47 * b"\0", (host, 123))
    data, _ = sock.recvfrom(64)
    t4 = now()
    sock.close()
    sec, frac = struct.unpack("!II", data[32:40])
    t2 = sec - NTP_EPOCH + frac / 2**32
    sec, frac = struct.unpack("!II", data[40:48])
    t3 = sec - NTP_EPOCH + frac / 2**32
    if data[1] == 0:
        raise OSError("server not synchronised")
    return ((t2 - t1) + (t3 - t4)) / 2, (t4 - t1) - (t3 - t2)


def ntp_offset(rounds=4):
    """Offset to add to this clock, from the exchange with the shortest round
    trip, and how far the servers disagree about it."""
    best = {}
    for _ in range(rounds):
        for host in NTP_HOSTS:
            try:
                offset, rtt = ntp_query(host)
            except OSError:
                continue
            if host not in best or rtt < best[host][0]:
                best[host] = (rtt, offset)
    if not best:
        sys.exit("no NTP server answered")
    rtt, offset = min(best.values())
    spread = max(o for _, o in best.values()) - min(o for _, o in best.values())
    return offset, rtt, spread


def percentile(values, p):
    values = sorted(values)
    return values[min(len(values) - 1, int(len(values) * p))]


# Slots in true UTC, milliseconds into the second: where a frame may start,
# and what has to be over when (src/slot_clock.h, spec C.5).
SLOTS = {
    "flarm6":     (400, 800),
    "flarm7":     (400, 800),
    "flarm6-upper": (800, 1200),     # due after the second, counted from it
    "flarm7-upper": (800, 1200),
    "adsl-upper": (450, 800),
    "adsl-lower": (800, 1000),
    "adsl-lower-early": (450, 800),  # swapped, see AdslSchedule
    "adsl-upper-late":  (800, 1000),
    "adsl-ldr":   (450, 1000),
    "fanet":      (0, 1000),
}


def main():
    args = sys.argv[1:]
    # A number on its own is the duration, anything else in front is the port.
    port = args.pop(0) if args and not args[0].isdigit() else find_port()
    seconds = float(args[0]) if args else 120.0
    print("beacon on", port)

    offset, rtt, spread = ntp_offset()
    print("computer clock is %+.1f ms from NTP (round trip %.1f ms, servers agree within %.1f ms)"
          % (-offset * 1e3, rtt * 1e3, spread * 1e3))

    link = serial.Serial(port, 115200, timeout=0.05)
    end = now() + seconds
    pending = b""
    base = []                # (pc time - beacon counter) of recent lines
    have_fix = False
    latency = {}             # fraction of the second -> [ms]
    tx = {}                  # kind -> [(true ms into second, own ms, took, result)]
    states = []

    while now() < end:
        chunk = link.read(1)
        if not chunk:
            continue
        chunk += link.read(link.in_waiting or 0)
        stamp = now() + offset
        pending += chunk
        *lines, pending = pending.split(b"\n")
        for raw in lines:
            parts = raw.decode("ascii", "replace").split()
            if len(parts) < 2 or not parts[0].isdigit():
                continue
            counter = int(parts[0]) / 1e3

            # The serial link delays a line by a millisecond or more, never by
            # less than nothing: the smallest difference of the last seconds
            # is the best estimate of where the beacon's counter stands in UTC.
            base.append(stamp - counter)
            del base[:-40]
            utc = counter + min(base)

            if parts[1] == "st":
                have_fix = parts[3] == "1"
                states.append(raw.decode("ascii", "replace").strip())
            elif parts[1] == "gga" and have_fix and len(parts) > 2:
                t = parts[2]
                fix = int(t[0:2]) * 3600 + int(t[2:4]) * 60 + float(t[4:])
                late = ((utc - fix + 43200) % 86400 - 43200) * 1e3
                frac = int(round((fix % 1) * 1000)) % 1000
                latency.setdefault(frac, []).append(late)
            elif parts[1] == "tx" and len(parts) >= 8:
                kind, result = parts[2], parts[3]
                own, took = int(parts[5]), int(parts[7])
                # Newer firmware says how the time was spent, in microseconds.
                lead = air = None
                if len(parts) >= 16:
                    lead = (int(parts[11]) + int(parts[13])) / 1e3
                    air = int(parts[15]) / 1e3
                start = (utc - took / 1e3) % 1 * 1e3
                tx.setdefault(kind, []).append((start, own, took, result, lead, air))
    link.close()

    offset2, rtt2, _ = ntp_offset(rounds=2)
    print("clock moved %.1f ms against NTP during the run" % abs((offset2 - offset) * 1e3))
    if states:
        print("last status:", states[-1])

    if not latency:
        print("no position sentences with a fix were seen: no latency measurement")
    for frac in sorted(latency):
        v = latency[frac]
        print("gga .%03d  n=%3d  earliest %6.1f  5%% %6.1f  median %6.1f  95%% %6.1f ms after the fix"
              % (frac, len(v), min(v), percentile(v, 0.05), percentile(v, 0.5), percentile(v, 0.95)))

    for kind in sorted(tx):
        rows = tx[kind]
        sent = [r for r in rows if r[3] == "sent"]
        lo, hi = SLOTS.get(kind, (0, 1000))
        line = "tx %-16s n=%3d sent=%3d" % (kind, len(rows), len(sent))
        if sent:
            calls = [r[0] if r[0] >= lo - 200 else r[0] + 1000 for r in sent]
            bias = sorted(((c - r[1] + 500) % 1000) - 500 for c, r in zip(calls, sent))
            # On the air between the end of the preparations and the end of
            # the transmit call; without the breakdown, somewhere in the call.
            starts = [c + (r[4] or 0) for c, r in zip(calls, sent)]
            ends = [s + r[5] if r[5] is not None else c + r[2]
                    for s, c, r in zip(starts, calls, sent)]
            outside = sum(1 for s, e in zip(starts, ends) if s < lo or e > hi)
            line += ("  on air %4.0f..%4.0f ms of the true second, slot %d..%d, outside %d"
                     % (min(starts), max(ends), lo, hi, outside))
            if sent[0][4] is not None:
                line += ("  (prepare %.0f..%.0f ms, transmit call %.0f..%.0f ms)"
                         % (min(r[4] for r in sent), max(r[4] for r in sent),
                            min(r[5] for r in sent), max(r[5] for r in sent)))
            line += "  own clock %+.0f ms from UTC" % bias[len(bias) // 2]
        others = sorted(set(r[3] for r in rows) - {"sent"})
        for o in others:
            line += "  %s=%d" % (o, sum(1 for r in rows if r[3] == o))
        print(line)


if __name__ == "__main__":
    main()
