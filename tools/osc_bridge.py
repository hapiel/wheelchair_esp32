#!/usr/bin/env python3
"""OSC -> serial bridge: lets software that sends the chair's original OSC messages drive the dongle.

Requires pyserial:  pip install pyserial

    python tools/osc_bridge.py                       # find the dongle automatically, listen on 127.0.0.1:8000
    python tools/osc_bridge.py COM7                  # or name the port
    python tools/osc_bridge.py COM7 --udp-port 9000
    python tools/osc_bridge.py COM7 --listen 0.0.0.0 # accept OSC from other machines too

Point the OSC sender at this PC (127.0.0.1 if it runs on the same machine), port 8000.

    /car/drive <x> <y>                 ->  "D <x> <y>"   (floats -1..1; x = turn, y = forward)
    /car/heartbeat                     ->  "H"
    /heartwave <anything>              ->  "H"   (the value is ignored; any arrival is a heartbeat)
    /car/beep <ms>                     ->  "B <ms>"

Messages from the dongle are sent back as OSC to the sender's address, port --reply-port
(default 12000, Chataigne's default OSC input port):

    "error ..." lines, and the bridge's own "sender was silent" warnings  ->  /car/error <text>
    "info ..." lines (pairing, dropout diagnostics, INFO output)          ->  /car/info <text>

Every message is forwarded one-to-one, immediately. The bridge never invents heartbeats of its
own: if the OSC sender stalls, the dongle sees the silence and the chair stops, as it should.
Send /car/heartbeat, /heartwave or /car/drive at least every 200 ms; 25-50 Hz is a good rate.
"""

import argparse
import math
import socket
import struct
import time

from wheelchair_serial import Dongle

GAP_WARN_S = 0.2  # the dongle's laptop-heartbeat timeout
BEEP_MAX_MS = 5000


def read_padded_string(data, pos):
    end = data.index(b"\x00", pos)
    text = data[pos:end].decode("ascii", errors="replace")
    return text, (end + 4) & ~3  # strings are null-terminated and padded to 4 bytes


def parse_osc(data):
    """Yields (address, [args]) for an OSC message or every message in a bundle."""
    if data.startswith(b"#bundle\x00"):
        pos = 16  # "#bundle\0" + 8-byte timetag
        while pos + 4 <= len(data):
            (size,) = struct.unpack_from(">i", data, pos)
            pos += 4
            yield from parse_osc(data[pos : pos + size])
            pos += size
        return

    address, pos = read_padded_string(data, 0)
    args = []
    if pos < len(data):
        tags, pos = read_padded_string(data, pos)
        for tag in tags.lstrip(","):
            if tag == "f":
                args.append(struct.unpack_from(">f", data, pos)[0])
                pos += 4
            elif tag == "i":
                args.append(struct.unpack_from(">i", data, pos)[0])
                pos += 4
            elif tag == "d":
                args.append(struct.unpack_from(">d", data, pos)[0])
                pos += 8
            elif tag == "h":
                args.append(struct.unpack_from(">q", data, pos)[0])
                pos += 8
            elif tag == "s":
                text, pos = read_padded_string(data, pos)
                args.append(text)
            elif tag in "TF":
                args.append(tag == "T")
            elif tag in "NI":
                args.append(None)
            else:
                raise ValueError(f"unsupported OSC type '{tag}'")
    yield address, args


def osc_string(text):
    data = text.encode("ascii", errors="replace") + b"\x00"
    return data + b"\x00" * (-len(data) % 4)


def osc_text_message(address, text):
    """Builds an OSC message with one string argument."""
    return osc_string(address) + osc_string(",s") + osc_string(text)


def is_number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def to_serial(address, args):
    """Returns the serial line for an OSC message, or None if it isn't one of ours / is malformed."""
    if address == "/car/drive":
        if len(args) >= 2 and is_number(args[0]) and is_number(args[1]):
            x = max(-1.0, min(1.0, args[0]))
            y = max(-1.0, min(1.0, args[1]))
            return f"D {x:.3f} {y:.3f}"
    elif address in ("/car/heartbeat", "/heartwave"):
        # /heartwave carries a 0..1 float, but only its arrival matters here.
        return "H"
    elif address == "/car/beep":
        if len(args) >= 1 and is_number(args[0]):
            return f"B {int(max(0, min(BEEP_MAX_MS, args[0])))}"
    return None


def stamp():
    return time.strftime("%H:%M:%S")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("port", nargs="?", default=None, help="dongle serial port, e.g. COM7; found automatically if left out")
    parser.add_argument("--udp-port", type=int, default=8000, help="UDP port to listen on (default 8000)")
    parser.add_argument("--listen", default="127.0.0.1", help="address to listen on (default 127.0.0.1)")
    parser.add_argument("--reply-port", type=int, default=12000, help="UDP port errors are sent back to (default 12000)")
    parser.add_argument("--reply-host", default=None, help="where to send errors (default: whoever sent the last OSC message)")
    args = parser.parse_args()

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((args.listen, args.udp_port))
    sock.settimeout(0.1)

    reply_host = args.reply_host or "127.0.0.1"  # updated to the sender's address below

    def reply(address, text):
        try:
            sock.sendto(osc_text_message(address, text), (reply_host, args.reply_port))
        except OSError:
            pass  # nobody listening; never let feedback disturb the control path

    def on_dongle_message(line):
        print(f"\n{stamp()} dongle: {line}")
        kind, _, text = line.partition(" ")
        if kind == "error":
            reply("/car/error", text)
        elif kind == "info":
            reply("/car/info", text)

    dongle = Dongle(args.port)
    dongle.on_message = on_dongle_message
    print(f"Listening for OSC on {args.listen}:{args.udp_port}, forwarding to {dongle.port}. Ctrl+C stops.")

    last_osc = None  # time of the last forwarded message
    forwarded = 0
    ignored = 0
    longest_gap = 0.0
    window_start = time.monotonic()
    window_count = 0
    rate = 0.0
    next_status = time.monotonic()

    try:
        while True:
            try:
                data, sender = sock.recvfrom(4096)
                if args.reply_host is None:
                    reply_host = sender[0]
            except socket.timeout:
                data = None
            except ConnectionResetError:
                data = None  # Windows quirk on UDP sockets; harmless
            now = time.monotonic()

            if data:
                try:
                    messages = list(parse_osc(data))
                except (ValueError, struct.error, IndexError):
                    messages = []
                    ignored += 1
                for address, osc_args in messages:
                    line = to_serial(address, osc_args)
                    if line is None:
                        ignored += 1
                        continue
                    dongle.send(line)
                    forwarded += 1
                    window_count += 1
                    if line != "B" and not line.startswith("B "):
                        # Diagnostics: how long was the sender silent?
                        if last_osc is not None:
                            gap = now - last_osc
                            longest_gap = max(longest_gap, gap)
                            if gap > GAP_WARN_S:
                                print(f"\n{stamp()} OSC sender was silent for {gap * 1000:.0f} ms (chair stops after 200 ms)")
                                reply("/car/error", f"OSC sender was silent for {gap * 1000:.0f} ms")
                        last_osc = now

            if now >= next_status:
                next_status = now + 0.5
                if now - window_start >= 1.0:
                    rate = window_count / (now - window_start)
                    window_start = now
                    window_count = 0
                print(
                    f"\rOSC {rate:5.1f}/s  longest gap {longest_gap * 1000:4.0f} ms  ignored {ignored}   {dongle.status_text()}   ",
                    end="",
                    flush=True,
                )
    except KeyboardInterrupt:
        pass
    finally:
        try:
            dongle.drive(0, 0)
        except Exception:
            pass
        dongle.close()
        sock.close()
        print(f"\nForwarded {forwarded} messages, ignored {ignored}, longest gap {longest_gap * 1000:.0f} ms.")


if __name__ == "__main__":
    main()
