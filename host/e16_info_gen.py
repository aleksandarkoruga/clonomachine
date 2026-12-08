#!/usr/bin/env python3
"""Write fw/e16_info.h from what the E16 stand-in shows (host/e16_sim.py, which reads
include/param_info.txt, include/synth_params.h, fw/e16_layout.h and the firmware's lists): every
control of every instrument's pages, as the board's E16 layer (fw/e16.c) presents it: its grid
label, its name, its description, how its value reads (the format, a list of names), whether its
ring pulses, its detents' names, its view, and the natural range of the controls whose curve the
board doesn't keep itself (the reverb's knobs, the cutter's CCs). The values themselves come from
the board.

  python3 host/e16_info_gen.py            write it
  python3 host/e16_info_gen.py --check    exit 1 if it isn't current (host/e16_test.py runs this)
"""
import math
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import e16_sim as es  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, "fw", "e16_info.h")

FMT = ["plain", "%", "+-%", "n", "n()", "{}", "@", "@shape", "@lfomode", "on/off", "beats", "Hz", "s", "st", "ct",
       "oct", "x", "dB", "q", "bars", "slotdst", "slotamt"]
FMT_ENUM = ["EF_PLAIN", "EF_PCT", "EF_PMPCT", "EF_N", "EF_NNAMED", "EF_CHOICE", "EF_LIST", "EF_SHAPE", "EF_LFOMODE",
            "EF_ONOFF", "EF_BEATS", "EF_HZ", "EF_S", "EF_ST", "EF_CT", "EF_OCT", "EF_X", "EF_DB", "EF_Q", "EF_BARS",
            "EF_SLOT_DST", "EF_SLOT_AMT"]
CURVES = {None: "EC_NONE", "lin": "EC_LIN", "exp": "EC_EXP", "cube": "EC_CUBE", "tri": "EC_TRI"}
FIXED_LISTS = ["warp", "src", "dst", "scale", "tuning", "note", "syssrc", "sysdst"]


def cstr(s):
    return '"' + s.replace("\\", "\\\\").replace('"', '\\"') + '"'


def fnum(x):
    if x is None or (isinstance(x, float) and math.isnan(x)):
        return "0"
    r = repr(float(x))
    return r + "f" if "e" in r or "." in r else r + ".0f"


def board():
    return es.Board(lambda m: None, None, None)


def text():
    b = board()
    L = b.X.L
    lists = []  # (name, items)
    index = {}

    def list_of(key, items):
        if key not in index:
            index[key] = len(lists)
            lists.append((key, list(items)))
        return index[key]

    for k in FIXED_LISTS:
        list_of("@" + k, L[k])
    for k in ("src", "syssrc"):  # the routes' lanes (E16_K_ROUTES)
        list_of("~" + k, [es.route_src_short(x) for x in L[k]])
    for k in ("dst", "sysdst"):
        list_of("~" + k, [es.route_dst_short(x) for x in L[k]])
    list_of("lfomode", es.LFO_MODES)
    for g in range(len(es.GENS)):
        list_of(f"gen{g}", es.gen_modes(g))
    list_of("gens", es.GENS)
    list_of("shapes", es.SHAPES)

    rows = []  # per instrument, 64 entries
    for k, (iname, r, g, bb, voice, lay) in enumerate(b.insts):
        lay_ctls = b.lays[lay]
        ents = []
        for e in range(64):
            p, i = divmod(e, 16)
            c = None
            # the stand-in's control at this spot (the pages without any control are left out)
            if lay_ctls[e] is not None:
                for pk, page in enumerate(b.pages[k]):
                    pass
                # the Board keeps the pages that have controls, in order: find this layout page's
                lp = [q for q in range(4) if any(x is not None for x in lay_ctls[16 * q:16 * q + 16])]
                if p in lp:
                    c = b.pages[k][lp.index(p)][i]
            if c is None or not c.on:
                ents.append(None)
                continue
            if isinstance(c, es.RouteSlot):
                fmt = "slotdst" if c.part == "dst" else "slotamt"
                ents.append(dict(label="", name=es.display_name(c.name), desc="", fmt=fmt, list=index["@dst"],
                                 flags=["EI_BIPOLAR"] if c.part == "amt" else [], view=c.view, curve=None, rng=None,
                                 sname=c.sname, dflt=0.0))
                continue
            f = c.fmt
            flags = []
            lst = 0
            if f.startswith("n("):
                code = "n()"
                lst = list_of(f, [kv.replace(":", "=", 1) for kv in f[2:-1].split(",")])
            elif f.startswith("{"):
                code = "{}"
                lst = list_of(f, f.strip("{}").split(","))
            elif f == "@shape":
                code = "@shape"
            elif f == "@lfomode":
                code = "@lfomode"
                lst = index["lfomode"]
            elif f.startswith("@"):
                code = "@"
                lst = index[f]
            elif f in FMT:
                code = f
            else:
                code = "plain"
            if c.pulse:
                flags.append("EI_PULSE")
            if c.bipolar:
                flags.append("EI_BIPOLAR")
            if c.can_neg():
                flags.append("EI_NEG")
            if c.det == "tempo":
                flags.append("EI_DET_TEMPO")
            elif c.det == "pow2" or (c.det is None and f == "bars"):
                flags.append("EI_DET_POW2")
            curve, rng = None, None
            dflt = c.nat_at(c.q / 65536) if c.kind == "V" and not c.count else 0.0  # the stand-in's default
            if c.sim and c.kind != "S":
                nums, cv = c.sim
                if len(nums) == 3:
                    curve, rng = "tri", nums
                else:
                    curve, rng = cv, [nums[0], float("nan"), nums[1]]
            desc = c.desc_raw  # a family's # as it is: one string for all (fw/e16.c desc_of fills it in)
            num = re.search(r"\d+", es.display_name(c.name))
            assert desc.replace("#", num.group(0) if num else "#") == c.desc, (c.name, desc, c.desc)
            ents.append(dict(label=es.grid_label(c.name), name=es.display_name(c.name), desc=desc, fmt=code,
                             list=lst, flags=flags, view=c.view, curve=curve, rng=rng, sname=c.sname, dflt=dflt))
        rows.append((iname, ents))

    out = [
        "/* Generated by host/e16_info_gen.py from what the E16 stand-in shows (host/e16_sim.py: include/",
        " * param_info.txt, include/synth_params.h, fw/e16_layout.h, the firmware's lists): do not edit, run it",
        " * after a change there (host/e16_test.py checks that this is current).",
        " *",
        " * Every control of every instrument's pages (g_e16_inst's order, 64 each as fw/e16_layout.h has",
        " * them) as fw/e16.c presents it: its grid label and name, its description, how its value reads",
        " * (the format, a list), its flags, its view, and the natural range the board doesn't keep itself",
        " * (the reverb's knobs, the cutter's CCs; the voices' for the PC's stand-in board), and a voice's",
        " * default where the board has none of its own (double tap). */",
        "#ifndef E16_INFO_H",
        "#define E16_INFO_H",
        "",
        "#include <stdint.h>",
        "",
        "enum { " + ", ".join(FMT_ENUM) + " };",
        "enum { EC_NONE, EC_LIN, EC_EXP, EC_CUBE, EC_TRI }; /* the natural range's curve (TRI: lo .. mid .. hi) */",
        "#define EI_PULSE 1      /* the ring pulses with the value */",
        "#define EI_BIPOLAR 2    /* the ring from the centre */",
        "#define EI_NEG 4        /* its natural range reaches below 0: a sign shows */",
        "#define EI_DET_TEMPO 8  /* its detents are note lengths at the tempo: named so */",
        "#define EI_DET_POW2 16  /* bars at powers of two: named as fractions */",
        "/* views (host/e16_sim.py V_*) */",
        "enum { E16V_SAMPLE, E16V_ENV, E16V_XY, E16V_TABLE, E16V_LFO, E16V_HARM, E16V_CUT, E16V_PLATE, E16V_ROUTES, E16V_NUM };",
        "",
        "struct e16_list {",
        "    const char* const* item;",
        "    uint8_t n;",
        "};",
    ]
    for j, (key, items) in enumerate(lists):
        out.append(f"static const char* const E16_L{j}[] = {{" + ", ".join(cstr(x) for x in items) + "}; /* " +
                   key.replace("*/", "* /") + " */")
    out.append("static const struct e16_list E16_LISTS[] = {")
    for j, (key, items) in enumerate(lists):
        out.append(f"    {{E16_L{j}, {len(items)}}},")
    out.append("};")
    names = {"@" + k: "EL_" + k.upper() for k in FIXED_LISTS}
    names.update({"lfomode": "EL_LFOMODE", "gens": "EL_GENS", "shapes": "EL_SHAPES", "gen0": "EL_GEN0"})
    names.update({"~" + k: "EL_" + k.upper() + "_SHORT" for k in ("src", "syssrc", "dst", "sysdst")})
    out.append("enum { " + ", ".join(f"{names[k]} = {index[k]}" for k in names) + " };")
    gd = es.gen_descs()
    out += ["/* an LFO's rate, sync, mode, phase and bounce while its shape is a generator (include/param_info.txt's",
            "   G lines), by generator (" + " ".join(es.GENS) + "); # its number */",
            "enum { " + ", ".join(f"EG_{p.upper()}" for p in es.GEN_PARTS) + ", EG_NUM };",
            f"static const char* const E16_GEN_DESC[EG_NUM][{len(es.GENS)}] = {{"]
    for part in es.GEN_PARTS:
        texts = [es.gen_desc(gd, part, g) for g in range(len(es.GENS))]
        assert all(texts), (part, texts)
        out.append("    {" + ", ".join(cstr(t) for t in texts) + "},")
    out.append("};")
    out += [
        "",
        "struct e16_cinfo {",
        "    const char *label, *name, *desc; /* NULL: no control there */",
        "    uint8_t fmt, list, flags, view, curve;",
        "    float lo, mid, hi;",
        "    float dflt; /* a voice's continuous control: its default, natural units (the stand-in's) */",
        "};",
        f"#define E16_INFO_INSTS {len(rows)}",
        "/* the controls there are, the first none; e16_info(inst, place) finds one (sparse: a third of",
        "   the places are empty, and the firmware's stack shares its 2 MB with this) */",
        "static const struct e16_cinfo E16_CINFO[] = {",
        "    {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0},",
    ]
    idx, n = [], 0
    for iname, ents in rows:
        out.append(f"    /* {iname} */")
        row = []
        for e, d in enumerate(ents):
            if d is None:
                row.append(0)
                continue
            rng = d["rng"] or [None, None, None]
            flags = " | ".join(d["flags"]) or "0"
            out.append(f"    {{{cstr(d['label'])}, {cstr(d['name'])}, {cstr(d['desc'])}, "
                       f"{FMT_ENUM[FMT.index(d['fmt'])]}, {d['list']}, {flags}, {d['view']}, {CURVES[d['curve']]}, "
                       f"{fnum(rng[0])}, {fnum(rng[1])}, {fnum(rng[2])}, {fnum(d['dflt'])}}}, /* {e}: {d['sname']} */")
            n += 1
            row.append(n)
        idx.append(row + [0] * (64 - len(row)))
    out.append("};")
    out.append("static const uint16_t E16_IDX[E16_INFO_INSTS][64] = { /* where each place's control is in E16_CINFO */")
    for (iname, _), row in zip(rows, idx):
        out.append(f"    {{{', '.join(str(x) for x in row)}}}, /* {iname} */")
    out += ["};",
            "static inline const struct e16_cinfo* e16_info(int inst, int place) {",
            "    return &E16_CINFO[inst >= 0 && inst < E16_INFO_INSTS && place >= 0 && place < 64 ? E16_IDX[inst][place] : 0];",
            "}", "", "#endif", ""]
    return "\n".join(out)


def main():
    t = text()
    if "--check" in sys.argv[1:]:
        cur = open(OUT).read() if os.path.exists(OUT) else ""
        if cur != t:
            print("fw/e16_info.h is out of date: python3 host/e16_info_gen.py")
            sys.exit(1)
        print("fw/e16_info.h is current")
        return
    with open(OUT, "w") as f:
        f.write(t)
    print(OUT, f"({t.count(chr(10) + '    {\"') } entries)")


if __name__ == "__main__":
    main()
