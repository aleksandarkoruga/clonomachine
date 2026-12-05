#!/usr/bin/env python3
"""Burn-in: hours of random control changes on every voice, the plate's shimmer and the synth,
sent through the board's console, with the board's health logged every 30 s.

  host/burnin.py [--hours 2] [--seed N] [--out build/burnin]

Voices 1 and 2 (the melody voices) get everything: grains / phase vocoder / Paulstretch, the
grain knobs, rate (slow ones too, for Paulstretch's "slow"), pitch, sends, notes, bank and buffer
changes. Voice 0 keeps its cutter (the ESP32 plays it); only its algorithm and a few grain knobs
move. The plate's shimmer and interval move, the synth plays notes, the tempo changes now and then.

Autosave is turned off before every change (so also right after a reboot): the playing state in
flash is left alone, and at the end the board is reset and comes back with it. The card is only
read (bank loads). Health: the sample counter (a drop = the board restarted), PV misses, request
drops, the engine's cycles, the ESP link, the synth's cycles and lag; an unanswered status is
logged as such. The bridge (osc_bridge.py) must not be running: only one program can hold the board.

Logs: <out>/burnin_<time>.log (actions, health, events) and .raw (the console's own output).
"""
import argparse
import math
import os
import random
import re
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ftdi_console import open_console


class Board:
    def __init__(self, raw):
        self.f = open_console()
        self.raw = raw

    def read(self, t):
        out, end = b"", time.time() + t
        while time.time() < end:
            d = self.f.read_data(4096)
            if d:
                out += d
            else:
                time.sleep(0.005)
        s = out.decode(errors="replace").replace("\r", "")
        if s:
            self.raw.write(s)
            self.raw.flush()
        return s

    def cmd(self, line, t=0.15):
        self.f.write_data(line.encode() + b"\r")
        return self.read(t)


def lograte(lo, hi):
    return math.exp(random.uniform(math.log(lo), math.log(hi)))


def fmt(v):
    return ("%.4f" % v).rstrip("0").rstrip(".") if isinstance(v, float) else str(v)


def voice_change(s, full):
    """One random parameter of voice s: (param, value)."""
    choices = [
        ("algo", lambda: random.choice([0, 1, 1])),
        ("paulstretch", lambda: random.choice([0, 1, 2])),
        ("overlap", lambda: lograte(0.5, 8.0)),
        ("grainDur", lambda: lograte(0.005, 0.5)),
        ("prob", lambda: random.uniform(0.3, 1.0)),
        ("separation", lambda: random.uniform(0.0, 1.0)),
        ("randPos", lambda: random.uniform(0.0, 0.5)),
        ("randomPitch", lambda: random.uniform(-0.5, 0.5)),
    ]
    if full:
        choices += [
            ("rate", lambda: random.choice([-1, 1]) * (lograte(0.02, 0.3) if random.random() < 0.5
                                                       else random.uniform(0.5, 1.5))),
            ("pitch", lambda: lograte(0.5, 2.0)),
            ("fxSend", lambda: random.uniform(0.0, 1.0)),
            ("pvTransient", lambda: random.choice([0, 1])),
        ]
    p, g = random.choice(choices)
    return p, g()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--hours", type=float, default=2.0)
    ap.add_argument("--seed", type=int, default=None)
    ap.add_argument("--out", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "build", "burnin"))
    a = ap.parse_args()
    random.seed(a.seed)
    os.makedirs(a.out, exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M")
    log = open(os.path.join(a.out, "burnin_%s.log" % stamp), "w")
    raw = open(os.path.join(a.out, "burnin_%s.raw" % stamp), "w")
    t0 = time.time()

    def L(msg):
        line = "%8.1f  %s" % (time.time() - t0, msg)
        log.write(line + "\n")
        log.flush()
        print(line, flush=True)

    b = Board(raw)
    b.read(0.3)
    banks = {}
    for lib in (0, 1):
        m = re.search(r"lib %d \(\w+\): \d+ samples, (\d+) banks" % lib, b.cmd("list %d" % lib, 2.0))
        banks[lib] = int(m.group(1)) if m else 1
    L("banks: drums %d, melody %d" % (banks[0], banks[1]))
    open(os.path.join(a.out, "state_before_%s.txt" % stamp), "w").write(b.cmd("state dump", 2.0))
    L("state before: " + " ".join(b.cmd("state off", 0.6).split("\n")[1:3]).strip())

    st = dict(samples=None, misses0=None, drops0=None, cyc=0, esp_down0=None, reboots=0, noresp=0,
              miss=0, drops=0, esp_down=0, sy_cyc=0, sy_lag=0, actions=0, polls=0)
    end = t0 + a.hours * 3600
    next_poll = time.time() + 30
    next_synth = time.time() + 300

    def poll():
        s = b.cmd("status", 1.2)
        m = re.search(r"cycles (\d+) \(max (\d+) / 1024\)\s+samples (\d+)\s+req drops (\d+)\s+pv misses (\d+)", s)
        if not m:
            s += b.read(1.5)
            m = re.search(r"cycles (\d+) \(max (\d+) / 1024\)\s+samples (\d+)\s+req drops (\d+)\s+pv misses (\d+)", s)
        if not m:
            st["noresp"] += 1
            L("NO STATUS (%d so far): %r" % (st["noresp"], s[-200:]))
            return
        st["polls"] += 1
        cyc, cmax, smp, drops, miss = (int(x) for x in m.groups())
        e = re.search(r"esp: link (\w+).*?up (\d+) times, down (\d+)", s, re.S)
        esp = e.group(1) if e else "?"
        down = int(e.group(3)) if e else 0
        if st["samples"] is not None and smp < st["samples"]:
            st["reboots"] += 1
            L("REBOOT: samples %d -> %d (counts restart)" % (st["samples"], smp))
            b.cmd("state off", 0.5)
            st["misses0"], st["drops0"], st["esp_down0"] = None, None, None
        if st["misses0"] is None:
            st["misses0"], st["drops0"], st["esp_down0"] = miss - st["miss"], drops - st["drops"], down - st["esp_down"]
        st["samples"] = smp
        st["miss"], st["drops"], st["esp_down"] = miss - st["misses0"], drops - st["drops0"], down - st["esp_down0"]
        st["cyc"] = max(st["cyc"], cmax)
        slots = re.findall(r"slot (\d): .*?gate (\d+).*?algo (\w+) \(pv (\w+)", s)
        L("health: up %.0f s  cycles %d (max %d)  pv misses %d  req drops %d  esp %s (down %d)  %s" % (
            smp / 48014.0, cyc, cmax, st["miss"], st["drops"], esp, st["esp_down"],
            " ".join("v%s:%s/%s" % (x[0], x[2], x[1]) for x in slots)))

    def synth_poll():
        s = b.cmd("synth", 1.2)
        m = re.search(r"oscillators (\d+), filter (\d+) \(of 1024\); lag (\d+)", s)
        if m:
            o, f, lag = (int(x) for x in m.groups())
            st["sy_cyc"] = max(st["sy_cyc"], f)
            st["sy_lag"] = max(st["sy_lag"], lag)
            L("synth: oscillators %d, filter %d of 1024, lag %d" % (o, f, lag))

    poll()
    synth_on = False
    while time.time() < end:
        b.cmd("state off", 0.05)
        r = random.random()
        if r < 0.40:
            s = random.choice([1, 2, 1, 2, 0])
            p, v = voice_change(s, s != 0)
            line = "set %d %s %s" % (s, p, fmt(v))
        elif r < 0.62:
            line = "note %d %d %d" % (random.choice([1, 2]), random.randint(36, 84), random.randint(60, 127))
        elif r < 0.64:
            s = random.choice([1, 2, 1, 2, 0])
            line = "bank %d %d" % (s, random.randrange(banks[1 if s else 0]))
        elif r < 0.67:
            line = "buf %d %d" % (random.choice([1, 2]), random.randint(0, 3))
        elif r < 0.75:
            if random.random() < 0.7:
                line = "rev shimmer %d" % random.choice([0, 0, random.randint(10, 100)])
            else:
                line = "rev shimInterval %d" % random.choice([0, 64, 127])
        elif r < 0.93:
            if synth_on and random.random() < 0.35:
                line, synth_on = "synth off", False
            else:
                line, synth_on = "synth note %d %d" % (random.randint(36, 72), random.randint(60, 120)), True
        elif r < 0.95:
            line = "bpm %d" % random.randint(90, 175)
        else:
            line = "trig %d" % random.choice([1, 2])
        b.cmd(line, 0.15)
        log.write("%8.1f  > %s\n" % (time.time() - t0, line))
        st["actions"] += 1
        if time.time() >= next_poll:
            poll()
            next_poll = time.time() + 30
        if time.time() >= next_synth:
            synth_poll()
            next_synth = time.time() + 300
        b.read(random.uniform(0.4, 3.5))

    poll()
    synth_poll()
    for line in ("synth off", "rev shimmer 0", "rev shimInterval 0"):
        b.cmd(line, 0.3)
    L("SUMMARY: %.2f h, %d actions, %d polls; reboots %d, unanswered status %d; pv misses %d, req drops %d, "
      "ESP link downs %d; engine cycles max %d / 1024; synth filter max %d / 1024, lag max %d" % (
          (time.time() - t0) / 3600, st["actions"], st["polls"], st["reboots"], st["noresp"], st["miss"],
          st["drops"], st["esp_down"], st["cyc"], st["sy_cyc"], st["sy_lag"]))
    b.cmd("reset", 0.5)
    b.read(12.0)
    s = b.cmd("state", 1.0) + b.cmd("status", 1.2)
    m = re.search(r"autosave (\w+).*?newest (\d+) \(record (\d+)\)", s, re.S)
    L("after reset: %s" % (("autosave %s, newest sector %s, record %s" % m.groups()) if m else repr(s[-300:])))
    b.f.close()


if __name__ == "__main__":
    main()
