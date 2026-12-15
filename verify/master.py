"""Capture verification probes on a 64-bit Linux Ethernet master."""
import argparse
import csv
import math
import secrets
import select
import socket
import struct
import time
from pathlib import Path

ETHERTYPE = 0x88B5
# Linux x86-64 SO_TIMESTAMPING_OLD ABI, native long seconds/nanoseconds
SO_TIMESTAMPING = 37
HW_FLAGS = (1 << 0) | (1 << 2) | (1 << 6)


def hardware_ns(controls):
    for level, kind, buf in controls:
        if level == socket.SOL_SOCKET and kind == SO_TIMESTAMPING and len(buf) >= 48:
            sec, ns = struct.unpack_from("=qq", buf, 32)
            if sec >= 0 and 0 <= ns < 10**9 and (sec or ns):
                return sec * 10**9 + ns
    return None


def exchange(sock, source, target, probe, timeout):
    request = target + source + b"\x88\xb5PTV\x01" + probe
    reply = source + target + b"\x88\xb5PTV\x02" + probe
    poller = select.poll()
    poller.register(sock, select.POLLIN | select.POLLERR)
    sock.send(request.ljust(60, b"\0"))
    stamps = [None, None]
    deadline = time.monotonic() + timeout
    while None in stamps:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            break
        for _, mask in poller.poll(math.ceil(remaining * 1000)):
            for index, flag, expected in ((0, select.POLLERR, request),
                                           (1, select.POLLIN, reply)):
                if mask & flag:
                    flags = socket.MSG_ERRQUEUE if index == 0 else 0
                    try:
                        frame, controls, _, _ = sock.recvmsg(2048, 512, flags)
                    except BlockingIOError:
                        continue
                    if frame.startswith(expected) and stamps[index] is None:
                        stamps[index] = hardware_ns(controls)
    return stamps


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("interface")
    p.add_argument("board_mac")
    p.add_argument("output")
    p.add_argument("--count", type=int, required=True)
    p.add_argument("--interval", type=float, default=1.0)
    p.add_argument("--timeout", type=float, default=0.5)
    a = p.parse_args()
    if struct.calcsize("l") != 8 or a.count < 1 or not 0 < a.timeout <= a.interval:
        p.error("requires 64-bit Linux, positive count and 0 < timeout <= interval")
    source = bytes.fromhex((Path("/sys/class/net") / a.interface / "address")
                           .read_text().strip().replace(":", ""))
    target = bytes.fromhex(a.board_mac.replace(":", ""))
    if len(target) != 6 or target[0] & 1:
        p.error("expected unicast board MAC")
    with socket.socket(socket.AF_PACKET, socket.SOCK_RAW, socket.htons(ETHERTYPE)) as sock:
        sock.bind((a.interface, ETHERTYPE))
        sock.setsockopt(socket.SOL_SOCKET, SO_TIMESTAMPING, HW_FLAGS)
        sock.setblocking(False)
        with open(a.output, "x", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["probe", "master_tx_ns", "master_rx_ns"])
            for i in range(a.count):
                start = time.monotonic()
                probe = secrets.token_bytes(16)
                writer.writerow([probe.hex(), *exchange(sock, source, target, probe, a.timeout)])
                f.flush()
                if i + 1 < a.count:
                    time.sleep(max(0, start + a.interval - time.monotonic()))


if __name__ == "__main__":
    main()
