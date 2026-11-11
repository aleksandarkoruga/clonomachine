#!/usr/bin/env python3
"""OSC (UDP) -> SLIP event bridge to the ULX3S sampler over the USB console.

Stand-in for the ESP32-S3 relay: same OSC namespace, same 8-byte events.
SuperCollider (or TouchOSC, ...) sends to this host; the bridge forwards to the board.

  /bpm f                        tempo
  /midi/note  i chan i note i vel      (vel 0 = note off)
  /midi/noteoff i chan i note
  /midi/cc    i chan i cc i val
  /midi/pc    i chan i prog
  /midi/bend  i chan i val14    (0..16383)
  /slot/<n>/<param> [f]         BufGrainPlay names: bufNum pos rate pitch grainDur overlap
                                prob separation randPos randomPitch, plus bank trig envBars
                                envDur envHold gateOff repeats interval amp ... (sampler_events.h)
  /slot/<n>/trig
  /synth/<param> f              the wavetable synth's parameters in natural units (Hz, s,
                                semitones, 0..1, indices; include/synth_params.h, console
                                "synth params"), e.g. /synth/cutoff 800, /synth/scale 3
  /synth/note i note i vel      a note on the synth (vel 0 = off), as MIDI on its channel
  /synth/degree i deg i vel     a scale degree (0 = the root) through the synth's scale / tuning
  /synth/preset/save i n s name the board saves its patch as preset n (0..127) on the card
                                -> /synth/preset/saved i n s name
  /synth/preset/load i n        the board loads preset n (as A, morph 0) -> /synth/preset/loaded i n s name
  /synth/preset/delete i n      the board deletes preset n's file -> /synth/preset/deleted i n
  /synth/preset/list            -> /synth/preset/entry i n s name ..., /synth/preset/list/done
  /synth/dump                   -> /synth/param s name f value (every parameter), /synth/dump/done
  /synth/table s a|b s name     an oscillator's table by its name (the board's catalogue)
  /synth/watch i 1|0            follow the board: every parameter once, then each one that
                                changes (MIDI, presets, morph) -> /synth/param s name f value
                                (replies go to the sender's address and port)
  /transport/start, /transport/stop, /clock

MIDI channels are SuperCollider's 0-based numbers (slot 0 = chan 9, slot 1 = chan 10).

  host/osc_bridge.py [--osc-port 57130] [--port ftdi://ftdi:0x6015/1 | /dev/ttyUSB0] [-v]

The board's console output is printed; lines typed on stdin go to the board's shell.
"""
import argparse
import os
import re
import select
import socket
import struct
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
EVENTS_H = os.path.join(HERE, "..", "include", "sampler_events.h")
SYNTH_H = os.path.join(HERE, "..", "include", "synth_params.h")

EV_NOTE_ON, EV_NOTE_OFF, EV_CC, EV_PC, EV_BEND, EV_BPM, EV_CLOCK, EV_START, EV_STOP, EV_RAW_PARAM, EV_LOAD_BUF = range(11)
EV_SYN_NOTE, EV_SYN_PARAM = 14, 15
SYNTH_CHAN = 8   # MIDI channel 9 (midimap.json "synth")
SLIP_END, SLIP_ESC, SLIP_ESC_END, SLIP_ESC_ESC = 0xC0, 0xDB, 0xDC, 0xDD


def load_params(path=EVENTS_H):
    """{oscname_lower: (id, frac_bits)} from the SMP_PARAMS X() list (id = position)."""
    params = {}
    for i, m in enumerate(re.finditer(r"^\s*X\(\s*(\w+),\s*(\w+),\s*(\d+)\)", open(path).read(), re.M)):
        params[m.group(2).lower()] = (i, int(m.group(3)))
    return params


def load_synth_params(path=SYNTH_H):
    """{name_lower: id} from the SY() list (id = position)."""
    names = re.findall(r"^\s*SY\(\s*\w+,\s*(\w+),", open(path).read(), re.M)
    return {n.lower(): i for i, n in enumerate(names)}


def crc8(data):
    c = 0
    for b in data:
        c ^= b
        for _ in range(8):
            c = ((c << 1) ^ 0x07) & 0xFF if c & 0x80 else (c << 1) & 0xFF
    return c


def event(type_, chan=0, a=0, b=0, value=0):
    return struct.pack("<BBBBi", type_ & 0xFF, chan & 0xFF, a & 0xFF, b & 0xFF, int(value))


def slip_frame(events):
    payload = b"".join(events)
    payload += bytes([crc8(payload)])
    out = bytearray([SLIP_END])
    for c in payload:
        if c == SLIP_END:
            out += bytes([SLIP_ESC, SLIP_ESC_END])
        elif c == SLIP_ESC:
            out += bytes([SLIP_ESC, SLIP_ESC_ESC])
        else:
            out.append(c)
    out.append(SLIP_END)
    return bytes(out)


# ---- OSC decoding ------------------------------------------------------------------------
def _osc_string(data, i):
    j = data.index(b"\0", i)
    s = data[i:j].decode(errors="replace")
    return s, (j + 4) & ~3


def parse_osc(data):
    """Yields (address, [args]) for a message or (recursively) a bundle."""
    if data.startswith(b"#bundle\0"):
        i = 16
        while i + 4 <= len(data):
            n = struct.unpack(">i", data[i:i + 4])[0]
            yield from parse_osc(data[i + 4:i + 4 + n])
            i += 4 + n
        return
    addr, i = _osc_string(data, 0)
    if i >= len(data) or data[i:i + 1] != b",":
        yield addr, []
        return
    tags, i = _osc_string(data, i)
    args = []
    for t in tags[1:]:
        if t == "i":
            args.append(struct.unpack(">i", data[i:i + 4])[0]); i += 4
        elif t == "f":
            args.append(struct.unpack(">f", data[i:i + 4])[0]); i += 4
        elif t == "d":
            args.append(struct.unpack(">d", data[i:i + 8])[0]); i += 8
        elif t == "h":
            args.append(struct.unpack(">q", data[i:i + 8])[0]); i += 8
        elif t == "s":
            s, i = _osc_string(data, i); args.append(s)
        elif t == "b":
            n = struct.unpack(">i", data[i:i + 4])[0]; args.append(data[i + 4:i + 4 + n]); i = (i + 4 + n + 3) & ~3
        elif t == "T":
            args.append(1)
        elif t in "FN":
            args.append(0)
    yield addr, args


def osc_message(addr, *args):
    """An OSC message: ints, floats, strings."""
    def pad(b):
        return b + b"\0" * (4 - len(b) % 4)
    tags, data = ",", b""
    for a in args:
        if isinstance(a, int):
            tags += "i"; data += struct.pack(">i", a)
        elif isinstance(a, float):
            tags += "f"; data += struct.pack(">f", a)
        else:
            tags += "s"; data += pad(str(a).encode())
    return pad(addr.encode()) + pad(tags.encode()) + data


class Replies:
    """Synth preset / dump requests: a console line to the board, its answer lines back as OSC."""
    def __init__(self, sock):
        self.sock, self.waiting, self.buf = sock, [], ""
        self.watchers = set()  # addresses following the board's parameters (/synth/watch 1)

    def request(self, addr, args, src):
        """The console line for an OSC request (None: not one of these)."""
        n = [int(round(a)) for a in args if isinstance(a, (int, float))]
        s = [a for a in args if isinstance(a, str)]
        if addr == "/synth/preset/save" and n:
            name = re.sub(r"[^A-Za-z0-9_-]+", "_", s[0]) if s else "preset"
            line = f"synth save {n[0]} {name}"
        elif addr == "/synth/preset/load" and n:
            line = f"synth load {n[0]}"
        elif addr == "/synth/preset/delete" and n:
            line = f"synth delete {n[0]}"
        elif addr == "/synth/preset/list":
            line = "synth presets"
        elif addr == "/synth/dump":
            line = "synth dump"
        elif addr == "/synth/watch":  # no answer: the W lines follow
            if n and n[0]:
                self.watchers.add(src)
            else:
                self.watchers.discard(src)
            return f"synth watch {1 if self.watchers else 0}"
        elif addr == "/synth/table" and len(s) >= 2 and s[0].lower() in ("a", "b"):
            return f"synth table {s[0].lower()} " + re.sub(r"[^A-Za-z0-9_.-]+", "_", s[1])  # no answer
        else:
            return None
        self.waiting.append((line.split()[1], src, time.time() + 5.0))
        return line

    def feed(self, text):
        """The board's output in; returns the complete lines worth printing (not the answers to
        a dump or a preset list, not the watch's W lines)."""
        self.buf += text.replace("\r", "")
        shown = []
        while "\n" in self.buf:
            ln, self.buf = self.buf.split("\n", 1)
            if self.line(ln.strip()):
                shown.append(ln + "\n")
        self.waiting = [w for w in self.waiting if w[2] > time.time()]
        return "".join(shown)

    def send(self, src, addr, *args):
        try:
            self.sock.sendto(osc_message(addr, *args), src)
        except OSError:
            pass

    def line(self, ln):
        """One line of the board's output; False: not for the terminal."""
        while ln.startswith("smp> "):
            ln = ln[5:]
        w = ln.split()
        if len(w) == 3 and w[0] == "W":  # watch: a parameter that changed
            try:
                v = float(w[2])
            except ValueError:
                return True
            for dst in list(self.watchers):
                self.send(dst, "/synth/param", w[1], v)
            return False
        if not self.waiting:
            return True
        kind, src, _ = self.waiting[0]
        if kind == "presets" and len(w) >= 2 and w[0] == "PRESET":
            self.send(src, "/synth/preset/entry", int(w[1]), " ".join(w[2:]))
            return False
        elif kind == "presets" and ln == "PRESETS END":
            self.send(src, "/synth/preset/list/done")
            self.waiting.pop(0)
            return False
        elif kind == "dump" and len(w) == 3 and w[0] == "P":
            self.send(src, "/synth/param", w[1], float(w[2]))
            return False
        elif kind == "dump" and ln == "DUMP END":
            self.send(src, "/synth/dump/done")
            self.waiting.pop(0)
            return False
        elif kind == "save" and w[:1] == ["SAVED"] and len(w) >= 2:
            self.send(src, "/synth/preset/saved", int(w[1]), " ".join(w[2:]))
            self.waiting.pop(0)
        elif kind == "load" and w[:1] == ["LOADED"] and len(w) >= 2:
            self.send(src, "/synth/preset/loaded", int(w[1]), " ".join(w[2:]))
            self.waiting.pop(0)
        elif kind == "delete" and w[:1] == ["DELETED"] and len(w) >= 2:
            self.send(src, "/synth/preset/deleted", int(w[1]))
            self.waiting.pop(0)
        elif ln.startswith("PRESET ERROR") and kind in ("save", "load", "delete"):
            self.send(src, "/synth/preset/error", ln[len("PRESET ERROR "):])
            self.waiting.pop(0)
        return True


# ---- OSC -> events ---------------------------------------------------------------------------
class Mapper:
    def __init__(self, params, synth=None):
        self.params = params
        self.synth = synth if synth is not None else load_synth_params()

    def __call__(self, addr, args):
        n = [int(round(a)) if isinstance(a, (int, float)) else 0 for a in args]
        f = [float(a) if isinstance(a, (int, float)) else 0.0 for a in args]
        if addr == "/bpm" and f:
            return [event(EV_BPM, value=round(f[0] * 1000))]
        if addr == "/midi/note" and len(n) >= 3:
            return [event(EV_NOTE_ON if n[2] > 0 else EV_NOTE_OFF, n[0], n[1], n[2])]
        if addr == "/midi/noteoff" and len(n) >= 2:
            return [event(EV_NOTE_OFF, n[0], n[1])]
        if addr == "/midi/cc" and len(n) >= 3:
            return [event(EV_CC, n[0], n[1], n[2])]
        if addr == "/midi/pc" and len(n) >= 2:
            return [event(EV_PC, n[0], n[1])]
        if addr == "/midi/bend" and len(n) >= 2:
            return [event(EV_BEND, n[0], value=max(0, min(16383, n[1])))]
        if addr == "/transport/start":
            return [event(EV_START)]
        if addr == "/transport/stop":
            return [event(EV_STOP)]
        if addr == "/clock":
            return [event(EV_CLOCK)]
        if addr == "/synth/note" and len(n) >= 2:
            return [event(EV_NOTE_ON if n[1] > 0 else EV_NOTE_OFF, SYNTH_CHAN, n[0], n[1])]
        if addr == "/synth/degree" and len(n) >= 2:
            return [event(EV_SYN_NOTE, 0, max(0, min(127, 64 + n[0])), max(0, min(127, n[1])))]
        m = re.match(r"^/synth/(\w+)$", addr)
        if m and f and m.group(1).lower() in self.synth:
            return [event(EV_SYN_PARAM, 0, self.synth[m.group(1).lower()], 0, round(f[0] * 65536))]
        m = re.match(r"^/slot/(\d+)/(\w+)$", addr)
        if m:
            slot, name = int(m.group(1)), m.group(2).lower()
            if name not in self.params:
                return None
            pid, frac = self.params[name]
            x = f[0] if f else 0.0
            if name == "pos" and x < 0:   # BufGrainPlay: pos < 0 = run free
                return [event(EV_RAW_PARAM, 0, slot, pid, -1)]
            return [event(EV_RAW_PARAM, 0, slot, pid, round(x * (1 << frac)))]
        return None


# ---- link to the board -----------------------------------------------------------------------
class FtdiLink:
    def __init__(self, url, baud):
        sys.path.insert(0, HERE)
        from ftdi_console import open_console
        self.f = open_console(baud)
        self.lock = threading.Lock()

    def write(self, b):
        with self.lock:
            self.f.write_data(b)

    def read(self):
        with self.lock:
            return self.f.read_data(4096)


class SerialLink:
    def __init__(self, port, baud):
        import serial
        self.s = serial.Serial(port, baud, timeout=0)

    def write(self, b):
        self.s.write(b)

    def read(self):
        return self.s.read(4096)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--osc-port", type=int, default=57130)
    ap.add_argument("--bind", default="0.0.0.0")
    ap.add_argument("--port", default="ftdi://ftdi:0x6015/1", help="ftdi:// URL (default) or serial device")
    ap.add_argument("--baud", type=int, default=1000000)
    ap.add_argument("-v", "--verbose", action="store_true", help="print every OSC message and event")
    ap.add_argument("--batch-ms", type=float, default=2.0,
                    help="collect events this long into one frame; consecutive values of the same CC/param collapse")
    a = ap.parse_args()

    params = load_params()
    mapper = Mapper(params)
    link = FtdiLink(a.port, a.baud) if a.port.startswith("ftdi://") else SerialLink(a.port, a.baud)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((a.bind, a.osc_port))
    sock.setblocking(False)
    print(f"[osc_bridge] OSC udp://{a.bind}:{a.osc_port} -> {a.port}  ({len(params)} slot params)", flush=True)

    stats = {"osc": 0, "events": 0, "unknown": 0}
    replies = Replies(sock)
    link.write(b"synth watch 0\r")  # no follower yet (a watch an earlier bridge left on stops)
    pending, deadline = [], None

    def key(e):
        """events that may replace the previous one: same CC / bend / bpm / slot param"""
        t, ch, x, y = e[0], e[1], e[2], e[3]
        if t == EV_CC:
            return (t, ch, x)
        if t in (EV_BEND, EV_BPM):
            return (t, ch)
        if t == EV_RAW_PARAM and y not in strobes:
            return (t, x, y)
        return None

    strobes = {params[n][0] for n in ("trig", "gateoff", "kill") if n in params}

    def flush():
        nonlocal pending, deadline
        for k in range(0, len(pending), 16):  # firmware frames hold <= 16 events
            link.write(slip_frame(pending[k:k + 16]))
        stats["events"] += len(pending)
        pending, deadline = [], None

    while True:
        timeout = 0.005 if deadline is None else max(0.0, deadline - time.time())
        r, _, _ = select.select([sock, sys.stdin], [], [], timeout)
        if sock in r:
            try:
                while True:
                    data, src = sock.recvfrom(65536)
                    for addr, args in parse_osc(data):
                        stats["osc"] += 1
                        line = replies.request(addr, args, src)
                        if line is not None:  # a console command (the events so far go first)
                            if pending:
                                flush()
                            link.write(line.encode() + b"\r")
                            if a.verbose:
                                print(f"[osc_bridge] {addr} {args} -> '{line}'", flush=True)
                            continue
                        evs = mapper(addr, args)
                        if evs is None:
                            stats["unknown"] += 1
                            if a.verbose:
                                print(f"[osc_bridge] unmapped {addr} {args}", flush=True)
                            continue
                        if a.verbose:
                            print(f"[osc_bridge] {addr} {args} -> {' '.join(x.hex() for x in evs)}", flush=True)
                        for e in evs:
                            k = key(e)
                            if k is not None and pending and key(pending[-1]) == k:
                                pending[-1] = e      # knob sweep: only the latest value matters
                            else:
                                pending.append(e)
                        if deadline is None:
                            deadline = time.time() + a.batch_ms / 1000.0
            except BlockingIOError:
                pass
        if pending and (time.time() >= deadline or len(pending) >= 16):
            flush()
        if sys.stdin in r:
            line = sys.stdin.readline()
            if not line:
                break
            link.write(line.rstrip("\n").encode() + b"\r")
        d = link.read()
        if d:
            out = replies.feed(d.decode(errors="replace"))
            if out:
                sys.stdout.write(out)
                sys.stdout.flush()


if __name__ == "__main__":
    main()
