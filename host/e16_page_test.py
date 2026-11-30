#!/usr/bin/env python3
"""The simulator's web page (host/e16_sim.html) in a real browser: headless Brave, driven over its
DevTools protocol, against a simulator of its own (host/e16_sim.py on another port). Mouse, wheel
and keyboard go in as the browser's own input events; the checks are the page's errors, whether it
keeps asking for the state, and what the stand-in board saw (its /debug: instrument, page, assign,
held encoders, Shift).

  host/e16_page_test.py [--card DIR] [-k name]

It starts and stops its own headless Brave with a throwaway profile (build/e16_page_test/); a
Brave you have open is left alone. Needs `websockets` in .venv.
"""
import argparse
import asyncio
import json
import os
import shutil
import socket
import subprocess
import sys
import time
import traceback
import urllib.request

import websockets

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WORK = os.path.join(ROOT, "build", "e16_page_test")
BRAVE = "/usr/bin/brave"
INST = {"drums": 0, "melody 1": 1, "melody 2": 2, "harmony": 3, "synth osc": 4, "synth filter+env": 5, "synth mod": 6,
        "synth routes": 7, "cutter": 8, "reverb": 9}
SHIFT_MOD = 8


def free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def get(url, timeout=2):
    return json.load(urllib.request.urlopen(url, timeout=timeout))


def wait_for(url, what, t=20):
    end = time.monotonic() + t
    while time.monotonic() < end:
        try:
            return get(url)
        except Exception:
            time.sleep(0.2)
    raise RuntimeError(f"{what} didn't start ({url})")


class Page:
    """one tab of the page, its events, and the simulator behind it"""

    def __init__(self, ws, sim_url):
        self.ws, self.sim = ws, sim_url
        self.pending, self.events, self.nid = {}, [], 0
        self.centres, self.shift_xy = [], None

    async def reader(self):
        async for raw in self.ws:
            m = json.loads(raw)
            if "id" in m and m["id"] in self.pending:
                self.pending.pop(m["id"]).set_result(m)
            else:
                self.events.append((time.monotonic(), m))

    async def send(self, method, **params):
        self.nid += 1
        f = asyncio.get_running_loop().create_future()
        self.pending[self.nid] = f
        await self.ws.send(json.dumps({"id": self.nid, "method": method, "params": params}))
        r = await asyncio.wait_for(f, 15)
        if "error" in r:
            raise RuntimeError(f"{method}: {r['error']}")
        return r

    async def js(self, expr):
        r = await self.send("Runtime.evaluate", expression=expr, returnByValue=True, awaitPromise=True)
        return r.get("result", {}).get("result", {}).get("value")

    async def load(self):
        await self.send("Page.navigate", url=self.sim)
        await asyncio.sleep(1.2)
        self.centres = json.loads(await self.js(
            "JSON.stringify([...document.querySelectorAll('canvas.enc')].map(c => {const r = c.getBoundingClientRect(); "
            "return [r.x + r.width / 2, r.y + r.height / 2]}))"))
        self.shift_xy = json.loads(await self.js(
            "JSON.stringify((r => [r.x + r.width / 2, r.y + r.height / 2])(document.getElementById('shift').getBoundingClientRect()))"))
        assert len(self.centres) == 16, self.centres

    def debug(self):
        return get(self.sim + "debug")

    # input as the browser gets it
    async def key(self, down):
        await self.send("Input.dispatchKeyEvent", type="keyDown" if down else "keyUp", key="Shift", code="ShiftLeft",
                        windowsVirtualKeyCode=16, nativeVirtualKeyCode=16, modifiers=SHIFT_MOD if down else 0)

    async def mouse(self, kind, x, y, mods=0, buttons=None):
        p = dict(type=kind, x=x, y=y, modifiers=mods)
        if kind in ("mousePressed", "mouseReleased"):
            p.update(button="left", clickCount=1)
        if buttons is not None:
            p["buttons"] = buttons
        await self.send("Input.dispatchMouseEvent", **p)

    async def click(self, i, hold=0.08, mods=0):
        x, y = self.centres[i]
        await self.mouse("mouseMoved", x, y, mods)
        await self.mouse("mousePressed", x, y, mods)
        await asyncio.sleep(hold)
        await self.mouse("mouseReleased", x, y, mods)
        await asyncio.sleep(0.05)

    async def wheel(self, i, dy=-100, dx=0, mods=0):
        x, y = self.centres[i]
        await self.send("Input.dispatchMouseEvent", type="mouseWheel", x=x, y=y, deltaX=dx, deltaY=dy, modifiers=mods)

    async def goto(self, inst, page=1):
        await self.key(True)
        await asyncio.sleep(0.08)
        await self.click(INST[inst], mods=SHIFT_MOD)
        if page > 1:
            await self.click(11 + page, mods=SHIFT_MOD)
        await self.key(False)
        await asyncio.sleep(0.3)
        d = self.debug()
        assert (d["inst"], d["page"]) == (inst, page), f"wanted {inst} {page}, the board is on {d['inst']} {d['page']}"

    # what to check
    def polls(self, since):
        return sum(1 for t, m in self.events if t >= since and m.get("method") == "Network.requestWillBeSent"
                   and "/state" in m["params"]["request"]["url"])

    def errors(self, since=0):
        out = []
        for t, m in self.events:
            if t < since:
                continue
            meth = m.get("method", "")
            if meth == "Runtime.exceptionThrown":
                d = m["params"]["exceptionDetails"]
                out.append(f"exception: {d.get('exception', {}).get('description', d.get('text'))}")
            elif meth == "Runtime.consoleAPICalled" and m["params"]["type"] == "error":
                out.append("console: " + " ".join(str(a.get("value", a.get("description"))) for a in m["params"]["args"]))
            elif meth == "Inspector.targetCrashed":
                out.append("the page crashed")
            elif meth == "Log.entryAdded" and m["params"]["entry"]["level"] == "error":
                e = m["params"]["entry"]
                if "favicon" not in e.get("url", ""):
                    out.append(f"log: {e['text']} {e.get('url', '')}")
        return out

    async def alive(self, why, secs=1.0, at_least=12):
        t = time.monotonic()
        await asyncio.sleep(secs)
        n = self.polls(t)
        assert n >= at_least, f"{why}: the page asked for the state {n} times in {secs} s"
        shown = await self.js("document.getElementById('err').textContent")
        assert not shown, f"{why}: the page shows an error: {shown}"


TESTS = []


def test(f):
    TESTS.append(f)
    return f


@test
async def loads_and_polls(p):
    await p.alive("after loading")


@test
async def shift_on_every_page(p):
    """Shift pressed, held and let go on every instrument's pages (the reported case: harmony)"""
    for inst in INST:
        await p.goto(inst)
        await p.key(True)
        await p.alive(f"Shift held on {inst}", 0.6, 6)
        assert p.debug()["shift"], "the board sees Shift"
        await p.key(False)
        await asyncio.sleep(0.15)
        assert not p.debug()["shift"], f"Shift let go on {inst}"


@test
async def harmony_pin_then_shift(p):
    """the reported moves: long push on harmony's encoder 7 twice (pin, unpin), Shift down, up, down"""
    await p.goto("harmony")
    await p.click(6, hold=0.8)
    await asyncio.sleep(0.3)
    assert p.debug()["pinned"] != 127, "pinned"
    await p.click(6, hold=0.8)
    await asyncio.sleep(0.3)
    assert p.debug()["pinned"] == 127, "unpinned"
    await p.key(True)
    await asyncio.sleep(0.15)
    await p.key(False)
    await asyncio.sleep(0.15)
    await p.key(True)
    await p.alive("Shift held after pin / unpin", 1.5, 18)
    await p.key(False)
    await p.alive("after")


@test
async def shift_button_with_the_mouse(p):
    x, y = p.shift_xy
    await p.mouse("mouseMoved", x, y)
    await p.mouse("mousePressed", x, y)
    await asyncio.sleep(0.3)
    assert p.debug()["shift"], "held"
    await p.mouse("mouseReleased", x, y)
    await asyncio.sleep(0.15)
    assert not p.debug()["shift"], "let go"


@test
async def shift_button_released_elsewhere(p):
    x, y = p.shift_xy
    await p.mouse("mouseMoved", x, y)
    await p.mouse("mousePressed", x, y)
    for k in range(1, 6):
        await p.mouse("mouseMoved", x + 60 * k, y + 50 * k, buttons=1)
    await p.mouse("mouseReleased", x + 300, y + 250)
    await asyncio.sleep(0.3)
    assert not p.debug()["shift"], "Shift let go"


@test
async def drag_off_keeps_turning(p):
    """push + turn by dragging: it keeps turning the held encoder off its circle"""
    await p.goto("synth filter+env")
    x, y = p.centres[1]
    await p.mouse("mouseMoved", x, y)
    await p.mouse("mousePressed", x, y)
    for k in range(1, 10):
        await p.mouse("mouseMoved", x + 150, y - 12 * k, buttons=1)  # off to the side, upwards
    await p.mouse("mouseReleased", x + 150, y - 108)
    await asyncio.sleep(0.3)
    log = p.debug()["log"]
    assert sum(1 for m in log if m.startswith("B0 01 41")) >= 4, f"turned up while held: {log}"
    eq_(p.debug()["pressed"], [], "let go")


@test
async def wheel_turns_also_sideways(p):
    """with Shift held the browser sends the wheel as deltaX"""
    await p.goto("synth filter+env")
    n0 = len([m for m in p.debug()["log"] if m.startswith("B0 01")])
    await p.wheel(1, dy=0, dx=-100)
    await asyncio.sleep(0.2)
    log = p.debug()["log"]
    assert any(m.startswith("B0 01 41") for m in log), f"a sideways wheel turned it up: {log}"
    await p.key(True)
    for _ in range(10):
        await p.wheel(1, dy=0, dx=100, mods=SHIFT_MOD)
    await p.key(False)
    await p.alive("wheel with Shift")


@test
async def release_outside_the_encoder(p):
    """dragged off the encoder and let go elsewhere on the page: the capture still sees it"""
    await p.goto("synth filter+env")
    x, y = p.centres[0]
    await p.mouse("mouseMoved", x, y)
    await p.mouse("mousePressed", x, y)
    for k in range(1, 8):
        await p.mouse("mouseMoved", x + 40 * k, y + 30 * k, buttons=1)
    await p.mouse("mouseReleased", x + 280, y + 210)
    await asyncio.sleep(0.3)
    eq_(p.debug()["pressed"], [], "nothing held after letting go elsewhere")


@test
async def release_never_delivered(p):
    """let go outside the window, where the browser may not see it: the next plain move lets go"""
    await p.goto("synth filter+env")
    x, y = p.centres[2]
    await p.mouse("mouseMoved", x, y)
    await p.mouse("mousePressed", x, y)
    await asyncio.sleep(0.2)
    eq_(p.debug()["pressed"], [2], "held")
    await p.mouse("mouseMoved", 20, 20, buttons=0)  # back in the window, no button down
    await asyncio.sleep(0.3)
    eq_(p.debug()["pressed"], [], "let go")


@test
async def window_blur_lets_go(p):
    x, y = p.centres[3]
    await p.mouse("mouseMoved", x, y)
    await p.mouse("mousePressed", x, y)
    await p.key(True)
    await asyncio.sleep(0.2)
    await p.js("window.dispatchEvent(new Event('blur')), 1")
    await asyncio.sleep(0.3)
    d = p.debug()
    eq_((d["pressed"], d["shift"]), ([], False), "a lost window lets go of everything")
    await p.key(False)
    await p.mouse("mouseReleased", x, y)


@test
async def reload_lets_go(p):
    x, y = p.centres[5]
    await p.mouse("mouseMoved", x, y)
    await p.mouse("mousePressed", x, y)
    await asyncio.sleep(0.2)
    assert p.debug()["pressed"] == [5], p.debug()["pressed"]
    await p.load()  # the page again, the button never let go
    await asyncio.sleep(0.3)
    eq_(p.debug()["pressed"], [], "the new page let go")
    await p.alive("after reloading")


@test
async def assign_through_the_page(p):
    await p.goto("synth mod")
    await p.click(1, hold=0.8)  # on LFO 1's rate: pins its view
    await asyncio.sleep(0.2)
    eq_(p.debug()["assign"], None, "a long push on the LFO itself pins")
    assert p.debug()["pinned"] != 127, "its view pinned"
    await p.click(8, hold=0.8)  # on its first destination slot: assign
    await asyncio.sleep(0.2)
    eq_(p.debug()["assign"], "lfo1", "assign by a long push on a slot")
    await p.goto("synth filter+env")
    for _ in range(6):
        await p.wheel(0, dy=-100)
        await asyncio.sleep(0.06)
    await p.key(True)
    await asyncio.sleep(0.1)
    await p.key(False)
    await asyncio.sleep(0.3)
    eq_(p.debug()["assign"], None, "Shift alone leaves")
    await p.alive("after assigning")


@test
async def transients_switch_buttons(p):
    for name in ("flux+kick", "flux"):
        sel = json.dumps(f"#onsets button[data-n='{name}']")
        await p.js(f"document.querySelector({sel}).click(), 1")
        await asyncio.sleep(0.4)
        eq_(p.debug()["onsets"], name, "the board's view follows the button")
        on = await p.js(f"document.querySelector({sel}).classList.contains('on')")
        assert on, f"{name}: the button shows it's chosen"
    await p.alive("after switching")


@test
async def many_quick_moves(p):
    """a burst of clicks, double clicks, drags and wheel turns: in order, nothing left held"""
    await p.goto("drums")
    for k in range(60):
        i = k % 16
        if k % 3 == 0:
            await p.click(i, hold=0.01)
        elif k % 3 == 1:
            await p.wheel(i, dy=-100 if k % 2 else 100)
        else:
            x, y = p.centres[i]
            await p.mouse("mousePressed", x, y)
            await p.mouse("mouseMoved", x, y - 20, buttons=1)
            await p.mouse("mouseReleased", x, y - 20)
    await asyncio.sleep(0.5)
    eq_(p.debug()["pressed"], [], "nothing held")
    await p.alive("after the burst")


def eq_(a, b, what):
    assert a == b, f"{what}: {a!r} != {b!r}"


async def run(args, sim_url, cdp_port):
    tabs = get(f"http://127.0.0.1:{cdp_port}/json")
    ws_url = [t for t in tabs if t["type"] == "page"][0]["webSocketDebuggerUrl"]
    failed = 0
    async with websockets.connect(ws_url, max_size=None) as ws:
        p = Page(ws, sim_url)
        rt = asyncio.create_task(p.reader())
        for d in ("Runtime", "Log", "Page", "Network", "Inspector"):
            await p.send(d + ".enable")
        for f in [f for f in TESTS if not args.k or args.k in f.__name__]:
            t0 = time.monotonic()
            try:
                await p.load()
                await f(p)
                errs = p.errors(t0)
                assert not errs, "; ".join(errs[:4])
                print(f"ok    {f.__name__}  ({time.monotonic() - t0:.1f} s)", flush=True)
            except Exception as e:
                failed += 1
                where = traceback.extract_tb(e.__traceback__)[-1]
                print(f"FAIL  {f.__name__}: {e}\n      at {os.path.basename(where.filename)}:{where.lineno}", flush=True)
                for err in p.errors(t0)[:6]:
                    print("      " + err)
        rt.cancel()
    return failed


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("-k", help="only the tests whose name has this")
    ap.add_argument("--card", help="a copy of the SD card for the simulator")
    args = ap.parse_args()
    os.makedirs(WORK, exist_ok=True)
    sim_port, cdp_port = free_port(), free_port()
    sim_log = open(os.path.join(WORK, "sim.log"), "w")
    cmd = [sys.executable, os.path.join(ROOT, "host", "e16_sim.py"), str(sim_port)] + (["--card", args.card] if args.card else [])
    sim = subprocess.Popen(cmd, stdout=sim_log, stderr=subprocess.STDOUT)
    profile = os.path.join(WORK, "profile")
    shutil.rmtree(profile, ignore_errors=True)
    brave = subprocess.Popen([BRAVE, "--headless=new", f"--remote-debugging-port={cdp_port}", f"--user-data-dir={profile}",
                              "--no-first-run", "--no-default-browser-check", "--disable-extensions", "--window-size=900,1100",
                              "about:blank"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        sim_url = f"http://127.0.0.1:{sim_port}/"
        wait_for(sim_url + "debug", "the simulator")
        wait_for(f"http://127.0.0.1:{cdp_port}/json/version", "headless Brave")
        failed = asyncio.run(run(args, sim_url, cdp_port))
    finally:
        brave.terminate()  # ours only
        sim.terminate()
        try:
            brave.wait(5)
        except subprocess.TimeoutExpired:
            brave.kill()
        sim.wait(5)
    sim_log.close()
    page_errs = [l for l in open(os.path.join(WORK, "sim.log")) if " page: " in l or "Traceback" in l]
    if page_errs:
        print("the simulator's log:\n  " + "  ".join(page_errs[:10]))
    print(f"{len([f for f in TESTS if not args.k or args.k in f.__name__]) - failed} passed, {failed} failed")
    sys.exit(1 if failed or page_errs else 0)


if __name__ == "__main__":
    main()
