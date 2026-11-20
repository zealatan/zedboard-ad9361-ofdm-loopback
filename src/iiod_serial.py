#!/usr/bin/env python3
"""Minimal tinyIIOD-over-UART client (Python stdlib only, no pyserial/libiio).

The ZedBoard no-OS AD9361 'iio' application serves the IIOD line protocol on
UART1 (the Cypress USB-UART bridge, /dev/ttyACM0). The distro libiio has no
serial backend, so we speak the protocol directly over a raw termios port.

Subcommands:
  probe              auto-detect baud, run VERSION + PRINT, dump raw replies
  info               VERSION + parsed device/channel list from PRINT XML
  xml                dump the full context XML

The protocol (tinyiiod): client sends '<CMD>\\r\\n'; server replies with an
ASCII decimal length line, then that many bytes (XML for PRINT), or a negative
value on error. VERSION returns 'maj.min.gittag'.
"""
import os, sys, termios, time, select

PORT = "/dev/ttyACM0"
BAUDS = {115200: termios.B115200, 921600: termios.B921600}


def open_raw(port, baud):
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    attrs = termios.tcgetattr(fd)
    iflag, oflag, cflag, lflag, ispeed, ospeed, cc = attrs
    cflag = termios.CS8 | termios.CLOCAL | termios.CREAD
    iflag = 0
    oflag = 0
    lflag = 0
    bconst = BAUDS[baud]
    termios.tcsetattr(fd, termios.TCSANOW,
                      [iflag, oflag, cflag, lflag, bconst, bconst, cc])
    termios.tcflush(fd, termios.TCIOFLUSH)
    return fd


def drain(fd, timeout=1.0):
    out = b""
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        r, _, _ = select.select([fd], [], [], max(0, end - time.monotonic()))
        if r:
            try:
                chunk = os.read(fd, 4096)
            except BlockingIOError:
                continue
            if chunk:
                out += chunk
                end = time.monotonic() + 0.3  # keep reading while data flows
    return out


def cmd(fd, line, timeout=1.5):
    os.write(fd, line.encode() + b"\r\n")
    return drain(fd, timeout)


def score_ascii(b):
    if not b:
        return 0
    printable = sum(1 for x in b if 9 <= x <= 13 or 32 <= x <= 126)
    return printable / len(b)


def probe():
    best = None
    for baud in BAUDS:
        try:
            fd = open_raw(PORT, baud)
        except OSError as e:
            print(f"[{baud}] open failed: {e}")
            continue
        drain(fd, 0.3)
        ver = cmd(fd, "VERSION", 1.0)
        pr = cmd(fd, "PRINT", 2.0)
        os.close(fd)
        s = score_ascii(ver + pr)
        print(f"\n===== baud {baud}  ascii-score {s:.2f} =====")
        print(f"VERSION -> {ver!r}")
        print(f"PRINT   -> {pr[:400]!r}{' ...' if len(pr) > 400 else ''}  (len={len(pr)})")
        if best is None or s > best[1]:
            best = (baud, s)
    if best:
        print(f"\nBest baud guess: {best[0]} (score {best[1]:.2f})")
    return best


def get_xml(baud):
    fd = open_raw(PORT, baud)
    drain(fd, 0.3)
    cmd(fd, "VERSION", 0.8)
    raw = cmd(fd, "PRINT", 3.0)
    os.close(fd)
    # strip a leading decimal length line if present
    nl = raw.find(b"\n")
    if nl != -1 and raw[:nl].strip().lstrip(b"-").isdigit():
        raw = raw[nl + 1:]
    start = raw.find(b"<?xml")
    return raw[start:] if start != -1 else raw


def info(baud):
    import re
    xml = get_xml(baud).decode("ascii", "replace")
    devs = re.findall(r'<device id="([^"]+)" name="([^"]*)"', xml)
    print(f"context XML: {len(xml)} bytes, {len(devs)} devices")
    for did, name in devs:
        print(f"  {did:28s} {name}")
    if not devs:
        print("  (no devices parsed -- raw head:)")
        print(xml[:600])


if __name__ == "__main__":
    sub = sys.argv[1] if len(sys.argv) > 1 else "probe"
    baud = int(sys.argv[2]) if len(sys.argv) > 2 else 115200
    if sub == "probe":
        probe()
    elif sub == "info":
        info(baud)
    elif sub == "xml":
        sys.stdout.write(get_xml(baud).decode("ascii", "replace"))
    else:
        print(__doc__)
