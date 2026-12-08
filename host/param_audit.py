#!/usr/bin/env python3
"""Every control of every controller page (fw/e16_layout.h: the E16's pages = the Twister's banks),
as the stand-in (host/e16_sim.py) presents it: its kind, how many states it steps through (0:
continuous; "of n": the parameter's own range, when a turn stops earlier because there is no more
to pick, fw/ctl.c ctl_steps), its format and range, and what include/param_info.txt names for it.
With --check: the stepped ones whose names and states disagree, and the plain ones that look
stepped. With --card: the card's library and wavetables count (as on the board).

  python3 host/param_audit.py                  the table
  python3 host/param_audit.py --check          the doubtful ones only
  python3 host/param_audit.py --card <dir>     with a card's (a copy's) counts
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import e16_sim as es  # noqa: E402


def rows(card=None):
    b = es.Board(lambda m: None, card, None)
    for k, (iname, *_rest) in enumerate(b.insts):
        for p, page in enumerate(b.pages[k]):
            for i, c in enumerate(page):
                if not c.on or isinstance(c, es.RouteSlot):
                    continue
                items = c.items() if hasattr(c, "items") else None
                yield dict(inst=iname, page=p + 1, enc=i, name=c.sname, kind=c.kind, states=c.count, fmt=c.fmt,
                           sim=c.sim, items=len(items) if items else 0, raw=raw_count(c), c=c)


def raw_count(c):
    """the parameter's own states (a synth integer's range), 0 continuous"""
    if c.kind == "S" and c.skind == "SK_INT":
        return int(c.hi - c.lo) + 1
    return c._count


def main():
    a = sys.argv[1:]
    check = "--check" in a
    card = a[a.index("--card") + 1] if "--card" in a[:-1] else None
    for r in rows(card):
        doubt = ""
        if r["items"] and r["states"] and r["items"] != r["states"]:
            doubt = f"names {r['items']} != states {r['states']}"
        if not r["states"] and (r["fmt"] in ("n", "{}", "on/off", "@") or r["fmt"].startswith(("n(", "{", "@"))) \
                and r["fmt"] not in ("@shape",):
            doubt = "a list or count, turned continuously"
        if check and not doubt:
            continue
        of = f"of {r['raw']}" if r["raw"] and r["raw"] != r["states"] else ""
        print(f"{r['inst']:17s} p{r['page']} e{r['enc']:<2d} {str(r['name']):16s} {r['kind']:2s} "
              f"states {r['states']:<4d}{of:7s} {r['fmt'][:28]:28s} {str(r['sim'])[:40]:40s} {doubt}")


if __name__ == "__main__":
    main()
