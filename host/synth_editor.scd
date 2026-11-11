// Preset editor for the wavetable synth: a SuperCollider window with every synth parameter,
// sent to host/osc_bridge.py as /synth/<name> <value> in natural units (Hz, s, semitones,
// 0..1, indices), presets as JSON files on this computer and on the board's SD card.
//
//   python host/osc_bridge.py          the bridge (OSC on 127.0.0.1:57130)
//   sclang host/synth_editor.scd       this editor (or open it in the IDE and evaluate the block)
//
// The parameter list is read from include/synth_params.h when the editor starts: a new SY()
// line appears by itself (in "Other" when no section claims it). Warp names, mod sources and
// the tooltips come from host/midimap_web.html. Slider position k (0..1) to value as the
// firmware's knob curves: linear lo + k (hi - lo), exponential lo (hi / lo)^k, cubic
// lo + (hi - lo) k^3 (times), integer round(lo + k (hi - lo)).
//
// Preset files, NNN_name.json (NNN = 000..127, name lower case [a-z0-9_-]):
//   { "preset": 5, "name": "reese", "a_table": "saw", "b_table": "reese",
//     "params": { "volume": 0.35, "mono": 1, "cutoff": 750, ... } }
// "params" holds the patch: every parameter except the live controls (modwheel, aftertouch,
// harmony and harm*, live*, preset*) and the table selection (aTable, bTable, aBank, bBank;
// the tables go by name in a_table / b_table, left out when empty). Missing parameters load as
// their defaults, unknown keys are ignored. Loading a file that names a table doesn't send that
// oscillator's table numbers (the board resolves names); without a name the editor's numbers go.
//
// The board's presets, through the bridge (the replies come back to this sclang's port):
//   /synth/preset/save i:number s:name  ->  /synth/preset/saved i s   (then: list)
//   /synth/preset/load i:number         ->  /synth/preset/loaded i s  (then: dump)
//   /synth/preset/delete i:number       ->  /synth/preset/deleted i   (then: list)
//   /synth/preset/list   ->  /synth/preset/entry i:number s:name ..., /synth/preset/list/done
//   /synth/dump          ->  /synth/param s:name f:value ..., /synth/dump/done
//   /synth/watch i:1|0   ->  /synth/param s:name f:value for every parameter, then each one that
//                            changes on the board (MIDI knobs, presets, the morph): "Follow the board"
//   failures             ->  /synth/preset/error s:message
// "Get from board" (/synth/dump) only sets the editor; it sends nothing back. The editor asks
// for the dump and the list when it opens, and follows the board while "Follow the board" is on
// (a parameter sent from here in the last half second keeps the editor's value: no tug of war
// with a slider being dragged).
//
// Dragging sends at most one message per parameter every 20 ms (and always the last value).
// Started from the command line (sclang without an IDE), closing the window quits sclang.
// When the editor can't tell where it lives (some editors don't set the path of the running
// file), set ~synthEditorRepo = "path/to/the/repo" before running it.

(
var here, repo, hdrPath, htmlPath, hdrText, htmlText;
var params, byName, byLower, sections, dstNames, sources, warps, descs;
var shapeMarks, shapeNames, noteNames, titles, pageDefs, kindNames, throttle = 0.02;
var trim, cleanComment, parseHeader, parseSources, jsScan, jsBlock;
var classify, subOf, enumItems, numItems, commentEnum, isSwitch, isShape, isPatch;
var tableParams, patchParams, tablesToSend;
var unitOf, unitText, decimalsOf, tipOf, sibling, fmtNum;
var k2v, v2k, constrain, fmtValue;
var bridgeHost = "127.0.0.1", bridgePort = 57130, bridgeAddr, bridge, setBridge, osc;
var sendNow, queueSend, sendList, setParam, refresh, linked;
var jsonString, presetJSON, currentJSON, writeText, readPreset, toNum, sanitize, fileName, numStr, numPrefix;
var presetNum = 0, presetName = "", presetDir, aName = "", bName = "";
var applyPreset, saveFile, loadFile, loadSelected, initPatch, sendAll, sendTableNames;
var boardSave, boardLoad, boardDelete, boardList, getFromBoard, onEntry, onParam;
var ui, guiOpen = false, ignoreSel = false, status, log, fileList, boardEntries, confirm;
var dumpCount = 0, dumpUnknown = 0, awaitSave = false, awaitLoad = false, awaitDelete = false;
var confirmDelete, exitOnClose, oscDefs, follow = true, nowText;
var fnt, fntB, fntS, rowH = 20, labelW = 92, numW = 64, unitW = 46;
var makeSlider, makeNumber, makeMenu, makeCheck, makeUnit, makeMarks, addRow, addNameRow;
var makeSection, buildMatrix, makePage, buildWindow;
var refreshFiles, refreshBoard, selectFile, showFields, syncFields, main;

// ---- where the repo is ----------------------------------------------------------------------
here = thisProcess.nowExecutingPath;
repo = ~synthEditorRepo ?? { if(here.notNil) { here.absolutePath.dirname +/+ ".." } { File.getcwd } };
repo = (try { File.realpath(repo.standardizePath) } { nil }) ? repo;
hdrPath = repo +/+ "include" +/+ "synth_params.h";
htmlPath = repo +/+ "host" +/+ "midimap_web.html";
presetDir = repo +/+ "build" +/+ "synth_presets";

shapeNames = #["sine", "tri", "saw dn", "saw up", "square", "S&H"];   // the readout
shapeMarks = #["sin", "tri", "dn", "up", "sq", "S&H"];               // under the slider
noteNames = #["C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B"];
kindNames = (lin: "linear", exp: "exponential", cube: "cubic", int: "integer");
titles = (global: "Global", scale: "Scale", other: "Other", filter: "Filter", oscA: "Oscillator A",
    oscB: "Oscillator B", subNoise: "Sub and noise", env: "Envelopes", lfo: "LFOs",
    modMatrix: "Mod matrix", perfCtl: "Controllers", perfLive: "Live / preset morph",
    perfHarm: "Harmony generator");
// pages: [tab name, columns (lists of sections), note]
pageDefs = [
    ["Main", [[\global], [\scale, \other], [\filter]]],
    ["Oscillators", [[\oscA], [\oscB], [\subNoise]]],
    ["Modulation", [[\env], [\lfo], [\modMatrix]]],
    ["Performance", [[\perfCtl, \perfLive], [\perfHarm], []],
        "Live controls: sent when changed, not part of preset files (Load, Send all and Init leave them alone)."]
];

// ---- small helpers --------------------------------------------------------------------------
trim = { |s|
    var a = 0, b;
    s = s.asString; b = s.size - 1;
    while { a <= b and: { s[a].isSpace } } { a = a + 1 };
    while { b >= a and: { s[b].isSpace } } { b = b - 1 };
    if(b < a) { "" } { s.copyRange(a, b) }
};
cleanComment = { |s|
    s.replace("/*", " ").replace("*/", " ").replace("\\", " ").replace("\t", " ")
        .split($ ).reject(_.isEmpty).join(" ")
};
fmtNum = { |v| if(v == v.round) { v.round.asInteger.asString } { v.asStringPrec(6) } };
numStr = { |n| (n.asInteger.clip(0, 999) + 1000).asString.drop(1) };

// ---- the parameter list: SY(ID, name, kind, lo, hi, def, mod) inside SYNTH_PARAMS -------------
parseHeader = { |text|
    var list = List.new, state = 0, section = "", pending;
    var re = "^\\s*SY\\(\\s*(\\w+)\\s*,\\s*(\\w+)\\s*,\\s*(SK_[A-Z]+)\\s*,\\s*([-+.0-9eE]+)\\s*,"
        ++ "\\s*([-+.0-9eE]+)\\s*,\\s*([-+.0-9eE]+)\\s*,\\s*([0-9]+)\\s*\\)(.*)$";
    text.split($\n).do { |line|
        var m, c;
        line = line.replace("\r", "");
        case
        { state == 0 } {
            if("^\\s*#\\s*define\\s+SYNTH_PARAMS\\s*\\(".matchRegexp(line)) { state = 1 }
        }
        { state == 1 } {
            case
            { pending.notNil } {    // a block comment over several lines
                pending = pending + line;
                if(line.contains("*/")) { section = cleanComment.(pending); pending = nil };
            }
            { (m = line.findRegexp(re)).size >= 9 } {
                c = m[8][1].findRegexp("/\\*\\s*(.*?)\\s*\\*/");
                list.add((
                    id: list.size, name: m[2][1],
                    kind: switch(m[3][1], "SK_EXP", { \exp }, "SK_CUBE", { \cube }, "SK_INT", { \int }, { \lin }),
                    lo: m[4][1].asFloat, hi: m[5][1].asFloat, def: m[6][1].asFloat,
                    mod: m[7][1].asInteger == 1,
                    comment: if(c.size >= 2) { cleanComment.(c[1][1]) } { "" },
                    section: section
                ));
            }
            { "^\\s*/\\*".matchRegexp(line) } {   // a comment heading a block of parameters
                if(line.contains("*/")) { section = cleanComment.(line) } { pending = line };
            }
            { "^\\s*$".matchRegexp(line) or: { "^\\s*#".matchRegexp(line) } } { state = 2 };
        };
    };
    list.asArray
};
// mod sources: the SYNTH_SOURCES macro, S(ID, name) in order
parseSources = { |text|
    var i = text.find("#define SYNTH_SOURCES"), j, m, out;
    if(i.isNil) { nil } {
        j = text.find("#define", false, i + 8) ? text.size;
        m = text.copyRange(i, j - 1).findRegexp("S\\(\\s*\\w+\\s*,\\s*(\\w+)\\s*\\)");
        out = m.select { |x, k| k.odd }.collect(_[1]);
        if(out.isEmpty) { nil } { out }
    }
};

// ---- the web UI's lists: string literals, "key: ..." pairs, "a" + "b" joined ----------------
jsScan = { |s|
    var out = List.new, i = 0, n = s.size, key, join = false, last, c, q, str, w, j;
    while { i < n } {
        c = s[i];
        case
        { #[34, 39, 96].includes(c.ascii) } {
            q = c; str = String.new; i = i + 1;
            while { i < n and: { s[i] != q } } {
                if(s[i].ascii == 92 and: { i + 1 < n }) {
                    i = i + 1;
                    str = str.add(switch(s[i], $n, { Char.nl }, $t, { Char.tab }, { s[i] }));
                } { str = str.add(s[i]) };
                i = i + 1;
            };
            i = i + 1;
            if(join and: { last.notNil }) { last[1] = last[1] ++ str } { last = [key, str]; out.add(last) };
            join = false;
        }
        { c == $+ } { join = true; i = i + 1 }
        { c == $, } { key = nil; join = false; i = i + 1 }
        { c.ascii > 0 and: { c.isAlpha or: { c == $_ } } } {
            w = String.new;
            while { i < n and: { s[i].ascii > 0 } and: { s[i].isAlphaNum or: { s[i] == $_ } } } {
                w = w.add(s[i]); i = i + 1
            };
            j = i;
            while { j < n and: { s[j].isSpace } } { j = j + 1 };
            if(j < n and: { s[j] == $: }) { key = w; i = j + 1 };
        }
        { i = i + 1 };
    };
    out
};
jsBlock = { |text, head, close|
    var i = text.find(head), j;
    if(i.isNil) { nil } {
        j = text.find(close, false, i);
        if(j.isNil) { nil } { text.copyRange(i + head.size, j) }
    }
};

// ---- sections, menus, units ----------------------------------------------------------------
classify = { |p|
    var n = p[\name], s = p[\section].toLower;
    case
    { "^(modwheel|aftertouch)$".matchRegexp(n) } { \perfCtl }
    { "^harm".matchRegexp(n) } { \perfHarm }
    { "^(live|preset)".matchRegexp(n) } { \perfLive }
    { "^(scale|tuning|root|scaleMap)$".matchRegexp(n) } { \scale }
    { "^macro[0-9]".matchRegexp(n) } { \global }
    { "^a[A-Z]".matchRegexp(n) } { \oscA }
    { "^b[A-Z]".matchRegexp(n) } { \oscB }
    { "^(sub|noise)[A-Z]".matchRegexp(n) } { \subNoise }
    { "^(filt[A-Z]|slot[0-9]|cutoff$|res$|drive$|morph[XY]$)".matchRegexp(n) } { \filter }
    { "^env[0-9]".matchRegexp(n) } { \env }
    { "^lfo[0-9]".matchRegexp(n) } { \lfo }
    { "^mod[0-9]+(Src|Dst|Amt)$".matchRegexp(n) } { \modMatrix }
    // otherwise by the comment heading the parameter's block in the header
    { "harmony".matchRegexp(s) } { \perfHarm }
    { "\\b(live|preset|performance)".matchRegexp(s) } { \perfLive }
    { "^oscillator a\\b".matchRegexp(s) } { \oscA }
    { "^oscillator b\\b".matchRegexp(s) } { \oscB }
    { "^filter".matchRegexp(s) } { \filter }
    { "^envelope".matchRegexp(s) } { \env }
    { "^lfo".matchRegexp(s) } { \lfo }
    { "^mod matrix".matchRegexp(s) } { \modMatrix }
    { "^(sub|noise)\\b".matchRegexp(s) } { \subNoise }
    { "^(voice|global)".matchRegexp(s) } { \global }
    { \other }
};
// in a preset file: not a live control, not a table number
isPatch = { |p|
    [\perfCtl, \perfHarm, \perfLive].includes(p[\group]).not
    and: { "^(modwheel|aftertouch|harm.*|live.*|preset.*|[ab](Table|Bank))$".matchRegexp(p[\name]).not }
};
tableParams = { |o| params.select { |p| ("^" ++ o ++ "(Table|Bank)$").matchRegexp(p[\name]) } };
tablesToSend = {
    (if(aName.isEmpty) { tableParams.("a") } { [] }) ++ (if(bName.isEmpty) { tableParams.("b") } { [] })
};
subOf = { |p|
    var n = p[\name], m;
    case
    { (m = n.findRegexp("^env([0-9]+)")).size >= 2 } {
        [m[1][1].asInteger, "Envelope " ++ m[1][1] ++ (if(m[1][1] == "1") { " (amplitude)" } { "" })]
    }
    { (m = n.findRegexp("^lfo([0-9]+)")).size >= 2 } { [m[1][1].asInteger, "LFO " ++ m[1][1]] }
    { (m = n.findRegexp("^slot([0-9]+)")).size >= 2 } { [m[1][1].asInteger, "Slot " ++ m[1][1]] }
    { [0, nil] }
};
// "0 off, 1 play, 2 offset" in a parameter's comment
commentEnum = { |p, cnt|
    var parts = p[\comment].split($,), out;
    if(p[\comment].isEmpty or: { parts.size != cnt }) { nil } {
        out = parts.collect { |s, i|
            var m = s.findRegexp("^\\s*([0-9]+)\\s+(.+?)\\s*$");
            if(m.size >= 3 and: { m[1][1].asInteger == i }) { m[2][1] } { nil }
        };
        if(out.includes(nil)) { nil } { out }
    }
};
numItems = { |p| ((p[\hi] - p[\lo]).round.asInteger + 1).collect { |i| (p[\lo] + i).asInteger.asString } };
enumItems = { |p|
    var n = p[\name], cnt = (p[\hi] - p[\lo]).round.asInteger + 1, names;
    if(p[\kind] != \int or: { cnt < 2 } or: { cnt > 512 }) { nil } {
        names = case
        { "^[ab]Warp[0-9]*$".matchRegexp(n) } { warps }
        { "^mod[0-9]+Src$".matchRegexp(n) } { sources }
        { "^mod[0-9]+Dst$".matchRegexp(n) } { dstNames }
        { "^slot[0-9]+$".matchRegexp(n) } { #["clean SVF", "Moog", "TB-303"] }
        { "^slot[0-9]+Type$".matchRegexp(n) } { #["LP", "BP", "HP", "notch"] }
        { "^lfo[0-9]+Mode$".matchRegexp(n) } { #["restart per note", "one cycle", "free"] }
        { n == "subShape" } { #["sine", "triangle"] }
        { commentEnum.(p, cnt) };
        if(names.isNil or: { p[\lo] != 0 }) { nil } {
            cnt.collect { |i| i.asString ++ (if(i < names.size) { " " ++ names[i] } { "" }) }
        }
    }
};
isSwitch = { |p| p[\kind] == \int and: { p[\lo] == 0 } and: { p[\hi] == 1 } };
isShape = { |p| "^lfo[0-9]+Shape$".matchRegexp(p[\name]) };
unitOf = { |p|
    var n = p[\name], c = p[\comment];
    case
    { "^lfo[0-9]+Rate$".matchRegexp(n) or: { n == "cutoff" } or: { c == "Hz" } } { "Hz" }
    { p[\kind] == \cube } { "s" }
    { "Fine$".matchRegexp(n) or: { c == "cents" } } { "ct" }
    { "(Semi$|^pitch$|^bendRange$|^noteOffset$)".matchRegexp(n) or: { c == "semitones" } } { "st" }
    { "Oct$".matchRegexp(n) or: { c == "octaves" } } { "oct" }
    { "" }
};
unitText = { |p|
    var n = p[\name], v = p[\value], m, sync;
    case
    { isShape.(p) } {
        (if(v.frac > 0.02 and: { v.frac < 0.98 }) { "~" } { "" }) ++ shapeNames.clipAt(v.round.asInteger)
    }
    { n == "root" } { noteNames.wrapAt(v.round.asInteger) }
    { (m = n.findRegexp("^lfo([0-9]+)Rate$")).size >= 2
        and: { (sync = byName["lfo" ++ m[1][1] ++ "Sync"]).notNil } and: { sync[\value] >= 0.5 } } { "/beat" }
    { p[\unit] }
};
decimalsOf = { |p|
    var span = p[\hi] - p[\lo];
    case
    { p[\kind] == \int } { 0 }
    { p[\kind] == \cube } { 4 }
    { p[\kind] == \exp } { if(p[\lo] < 1) { 3 } { 1 } }
    { span <= 2 } { 3 }
    { span <= 30 } { 2 }
    { 1 }
};
// a parameter without a comment of its own borrows the one of oscillator A / number 1
sibling = { |n|
    n = n.collect { |ch| if(ch.isDecDigit) { $1 } { ch } };
    if("^b[A-Z]".matchRegexp(n)) { "a" ++ n.drop(1) } { n }
};
tipOf = { |p|
    var n = p[\name], d = descs[n], c = p[\comment], sib, text;
    if(d.isNil and: { c.isEmpty }) {
        sib = byName[sibling.(n)];
        if(sib.notNil) { d = descs[sib[\name]]; c = sib[\comment] };
    };
    text = d ?? { c };
    "% (%, % .. %, default %)%%".format(n, kindNames[p[\kind]], fmtNum.(p[\lo]), fmtNum.(p[\hi]),
        fmtNum.(p[\def]), if(p[\mod]) { ", a mod destination" } { "" },
        if(text.isEmpty) { "" } { "\n" ++ text })
};

// ---- knob curves --------------------------------------------------------------------------
k2v = { |p, k|
    var lo = p[\lo], hi = p[\hi];
    k = k.clip(0, 1);
    switch(p[\kind],
        \exp, { if(lo > 0 and: { hi > 0 }) { lo * ((hi / lo) ** k) } { lo + (k * (hi - lo)) } },
        \cube, { lo + ((hi - lo) * k.cubed) },
        \int, { (lo + (k * (hi - lo))).round },
        { lo + (k * (hi - lo)) })
};
v2k = { |p, v|
    var lo = p[\lo], hi = p[\hi];
    if(hi == lo) { 0 } {
        switch(p[\kind],
            \exp, { if(lo > 0 and: { hi > 0 }) { if(v <= lo) { 0 } { (v / lo).log / (hi / lo).log } } { (v - lo) / (hi - lo) } },
            \cube, { if(v <= lo) { 0 } { ((v - lo) / (hi - lo)) ** (1/3) } },
            { (v - lo) / (hi - lo) }).clip(0, 1)
    }
};
constrain = { |p, v|
    v = (v ? p[\def]).asFloat;
    if(v.isNaN) { v = p[\def] };
    v = v.clip(min(p[\lo], p[\hi]), max(p[\lo], p[\hi]));
    if(p[\kind] == \int) { v.round } { v }
};
fmtValue = { |p, v| if(p[\kind] == \int) { v.round.asInteger.asString } { v.asFloat.asStringPrec(8) } };

// ---- OSC to the bridge: throttled per parameter, the last value always goes ----------------
bridge = {
    if(bridgeAddr.isNil) { bridgeAddr = try { NetAddr(bridgeHost, bridgePort.asInteger) } { nil } };
    bridgeAddr
};
setBridge = { |host, port| bridgeHost = trim.(host); bridgePort = port.asInteger; bridgeAddr = nil };
osc = { |...args|
    var a = bridge.();
    if(a.isNil) { status.("no bridge address (" ++ bridgeHost ++ ":" ++ bridgePort ++ ")") } {
        try { a.sendMsg(*args) } { |e| status.("send failed: " ++ e.errorString) }
    }
};
sendNow = { |p|
    p[\lastSent] = Main.elapsedTime;
    osc.("/synth/" ++ p[\name], p[\value].asFloat);
};
queueSend = { |p|
    var wait;
    if(p[\pending] != true) {
        wait = (p[\lastSent] ? -1) + throttle - Main.elapsedTime;
        if(wait <= 0) { sendNow.(p) } {
            p[\pending] = true;
            AppClock.sched(wait, { p[\pending] = false; sendNow.(p); nil });
        }
    }
};
// many parameters: in bursts of 16 (the bridge's frame size)
sendList = { |list|
    var ps = list.asArray;
    Routine {
        ps.do { |p, i| sendNow.(p); if(i % 16 == 15) { 0.005.wait } };
    }.play(AppClock);
    ps.size
};
setParam = { |p, v, send = true, from|
    p[\value] = constrain.(p, v);
    refresh.(p, from);
    linked.(p);
    if(send) { queueSend.(p) };
    p[\value]
};
refresh = { |p, from|
    var g = p[\gui], v = p[\value];
    if(guiOpen and: { g.notNil }) {
        g[\slider] !? { |w| if(from != \slider) { w.value = v2k.(p, v) } };
        g[\number] !? { |w| if(from != \number) { w.value = v } };
        g[\menu] !? { |w| if(from != \menu) { w.value = (v - p[\lo]).round.asInteger.clip(0, w.items.size - 1) } };
        g[\check] !? { |w| if(from != \check) { w.value = v >= 0.5 } };
        g[\unit] !? { |w| w.string = unitText.(p) };
    };
};
linked = { |p|   // lfoNSync switches lfoNRate between Hz and cycles per beat
    var m = p[\name].findRegexp("^lfo([0-9]+)Sync$");
    if(m.size >= 2) { byName["lfo" ++ m[1][1] ++ "Rate"] !? { |r| refresh.(r) } };
};

// ---- preset files ---------------------------------------------------------------------------
jsonString = { |s|
    var out = "\"";
    s.asString.do { |c|
        var a = c.ascii;
        out = out ++ case
        { a == 34 } { "\\\"" }
        { a == 92 } { "\\\\" }
        { a == 10 } { "\\n" }
        { a == 9 } { "\\t" }
        { a == 13 } { "\\r" }
        { a >= 0 and: { a < 32 } } { "\\u00" ++ a.asHexString(2) }
        { c.asString };
    };
    out ++ "\""
};
presetJSON = { |num, name, an, bn, pairs|
    var s = "{\n  \"preset\": " ++ num.asInteger.asString ++ ",\n  \"name\": " ++ jsonString.(name);
    if(an.size > 0) { s = s ++ ",\n  \"a_table\": " ++ jsonString.(an) };
    if(bn.size > 0) { s = s ++ ",\n  \"b_table\": " ++ jsonString.(bn) };
    s = s ++ ",\n  \"params\": {";
    pairs.do { |pr, i| s = s ++ (if(i > 0) { "," } { "" }) ++ "\n    " ++ jsonString.(pr[0]) ++ ": " ++ pr[1] };
    s ++ "\n  }\n}\n"
};
currentJSON = {
    presetJSON.(presetNum, presetName, aName, bName,
        patchParams.collect { |p| [p[\name], fmtValue.(p, p[\value])] })
};
writeText = { |path, text|
    var f = File(path, "w");
    if(f.isOpen) { f.write(text); f.close; true } { false }
};
toNum = { |x|
    case
    { x.isNumber } { x.asFloat }
    { x.isString and: { "^\\s*[-+]?([0-9]+\\.?[0-9]*|\\.[0-9]+)([eE][-+]?[0-9]+)?\\s*$".matchRegexp(x) } } { x.asFloat }
    { x == "true" } { 1.0 }
    { x == "false" } { 0.0 }
    { nil }
};
// -> (preset:, name:, aTable:, bTable:, params: Dictionary name -> value), or (error: "...")
readPreset = { |path|
    var text, d, ps = Dictionary.new, str = { |x| if(x.isString) { x } { nil } };
    text = try { File.readAllString(path) } { nil };
    d = if(text.notNil) { try { text.parseJSON } { nil } };
    if(d.isKindOf(Dictionary).not) { (error: "not a JSON preset: " ++ path.basename) } {
        if(d["params"].isKindOf(Dictionary)) {
            d["params"].keysValuesDo { |k, v| var x = toNum.(v); if(x.notNil) { ps[k.asString] = x } };
        };
        (preset: toNum.(d["preset"]) !? (_.asInteger), name: str.(d["name"]),
            aTable: str.(d["a_table"]), bTable: str.(d["b_table"]), params: ps)
    }
};
// as the bridge and the board name their files: lower case, a run of other characters -> "_"
sanitize = { |s|
    var out = String.new, run = false;
    trim.(s).do { |c|
        var a = c.ascii;
        if(a >= 65 and: { a <= 90 }) { a = a + 32; c = a.asAscii };
        if((a >= 97 and: { a <= 122 }) or: { a >= 48 and: { a <= 57 } } or: { a == 45 } or: { a == 95 }) {
            out = out.add(c); run = false
        } { if(run.not) { out = out.add($_); run = true } };
    };
    if(out.isEmpty) { "preset" } { out.keep(39) }
};
fileName = { |num, name| numStr.(num.asInteger.clip(0, 127)) ++ "_" ++ sanitize.(name) ++ ".json" };
numPrefix = { |base|
    var m = base.findRegexp("^([0-9]+)_(.*)\\.json$");
    if(m.size >= 3) { [m[1][1].asInteger, m[2][1]] } { nil }
};
// set the editor from a preset and send it: the patch (missing = default), and a table's numbers
// only when the file doesn't name it
applyPreset = { |pr, path|
    var lower = Dictionary.new, list = List.new, fromName = path !? { numPrefix.(path.basename) };
    pr[\params].keysValuesDo { |k, v| lower[k.toLower] = v };
    patchParams.do { |p|
        setParam.(p, pr[\params][p[\name]] ?? { lower[p[\name].toLower] } ?? { p[\def] }, false);
        list.add(p);
    };
    aName = trim.(pr[\aTable] ? "");
    bName = trim.(pr[\bTable] ? "");
    tablesToSend.().do { |p|
        (pr[\params][p[\name]] ?? { lower[p[\name].toLower] }) !? { |v| setParam.(p, v, false) };
        list.add(p);
    };
    presetNum = (pr[\preset] ?? { fromName !? { fromName[0] } } ?? { presetNum }).asInteger.clip(0, 127);
    presetName = (pr[\name] ?? { fromName !? { fromName[1] } } ?? { presetName }).asString;
    showFields.();
    sendList.(list) !? { |n| sendTableNames.(); n }
};
// the oscillators' tables by name: the board looks them up in its catalogue (/synth/table)
sendTableNames = {
    if(aName.size > 0) { osc.("/synth/table", "a", aName) };
    if(bName.size > 0) { osc.("/synth/table", "b", bName) };
};
loadFile = { |path|
    var pr = readPreset.(path), n;
    if(pr[\error].notNil) { status.(pr[\error]); nil } {
        n = applyPreset.(pr, path);
        status.("loaded " ++ path.basename ++ ", sent " ++ n.asString ++ " parameters"
            ++ (if(aName.size > 0 or: { bName.size > 0 }) { " and the tables by name" } { "" }));
        pr
    }
};
loadSelected = {
    var i = if(guiOpen) { ui[\files].value };
    if(i.isNil or: { fileList[i].isNil }) { status.("select a file first") } { loadFile.(fileList[i]) }
};
// a number another file already has: a second Save within 10 s replaces that file (kept as .bak)
saveFile = {
    var dir = presetDir.standardizePath, fname, path, clash, now = Main.elapsedTime;
    if(trim.(presetName).isEmpty) { presetName = "preset"; showFields.() };
    fname = fileName.(presetNum, presetName);
    path = dir +/+ fname;
    try { File.mkdir(dir) };
    clash = (dir +/+ numStr.(presetNum) ++ "_*.json").pathMatch.reject { |x| x.basename == fname };
    if(clash.notEmpty and: { confirm.isNil or: { confirm[0] != path } or: { now - confirm[1] > 10 } }) {
        confirm = [path, now];
        status.("number " ++ numStr.(presetNum) ++ " is already " ++ clash.collect(_.basename).join(", ")
            ++ ": Save file again to replace it (the old file is kept as .bak)");
        nil
    } {
        confirm = nil;
        clash.do { |x|
            var bak = x ++ ".bak";
            if(File.exists(bak)) { File.delete(bak) };
            File.copy(x, bak); File.delete(x);
        };
        if(writeText.(path, currentJSON.())) {
            status.("saved " ++ fname); refreshFiles.(fname); path
        } { status.("can't write " ++ path); nil }
    }
};
initPatch = {
    patchParams.do { |p| setParam.(p, p[\def], false) };
    status.("init: sent the " ++ sendList.(patchParams).asString ++ " patch parameters' defaults");
};
sendAll = {
    var list = patchParams ++ tablesToSend.();
    sendTableNames.();
    status.("sent " ++ sendList.(list).asString ++ " parameters"
        ++ (if(list.size > patchParams.size) { " (with table numbers)" } { "" }));
};

// ---- the board's presets --------------------------------------------------------------------
// after a save the list, after a load the parameters: on the bridge's answer
// (/synth/preset/saved, /loaded) or after 1.5 s without one
boardSave = {
    var nm = trim.(presetName);
    if(nm.isEmpty) { nm = "preset" };
    osc.("/synth/preset/save", presetNum.asInteger, nm);
    status.("board: save as preset " ++ presetNum.asString ++ " \"" ++ nm ++ "\"");
    awaitSave = true;
    AppClock.sched(1.5, { if(awaitSave) { awaitSave = false; boardList.() }; nil });
};
boardLoad = {
    osc.("/synth/preset/load", presetNum.asInteger);
    status.("board: load preset " ++ presetNum.asString);
    awaitLoad = true;
    AppClock.sched(1.5, { if(awaitLoad) { awaitLoad = false; getFromBoard.() }; nil });
};
// a second Delete on board within 10 s (same number) deletes the board's file
boardDelete = {
    var now = Main.elapsedTime, n = presetNum.asInteger;
    if(confirmDelete.isNil or: { confirmDelete[0] != n } or: { now - confirmDelete[1] > 10 }) {
        confirmDelete = [n, now];
        status.("Delete on board again to delete the board's preset " ++ n.asString)
    } {
        confirmDelete = nil;
        osc.("/synth/preset/delete", n);
        status.("board: delete preset " ++ n.asString);
        awaitDelete = true;
        AppClock.sched(1.5, { if(awaitDelete) { awaitDelete = false; boardList.() }; nil });
    }
};
boardList = { boardEntries = List.new; refreshBoard.(); osc.("/synth/preset/list") };
getFromBoard = { dumpCount = 0; dumpUnknown = 0; osc.("/synth/dump") };
onEntry = { |num, name|
    num = num.asInteger;
    boardEntries = boardEntries.reject { |e| e[0] == num }.add([num, name.asString]);
    refreshBoard.();
};
onParam = { |name, value|
    var p;
    name = name.asString;
    p = byName[name] ?? { byLower[name.toLower] };
    if(p.notNil and: { value.isNumber }) {
        // the board's report of a value sent from here just now: the editor's value stays
        if(Main.elapsedTime - (p[\lastSent] ? -10) > 0.5) { setParam.(p, value, false) };
        dumpCount = dumpCount + 1;
        if(#["presetA", "presetB", "presetMorph"].includesEqual(p[\name])) { nowText.() };
    } {
        dumpUnknown = dumpUnknown + 1
    };
};
// the board's presets A and B (names from its list) and the morph
nowText = {
    var nm = { |n| var e = boardEntries.detect { |e| e[0] == n }; if(e.notNil) { e[1] } { "-" } };
    var a = byName["presetA"], b = byName["presetB"], m = byName["presetMorph"];
    var na, nb;
    if(guiOpen and: { ui[\now].notNil } and: { a.notNil } and: { b.notNil } and: { m.notNil }) {
        na = a[\value].round.asInteger; nb = b[\value].round.asInteger;
        ui[\now].string = "A " ++ na ++ "  " ++ nm.(na) ++ "\nB " ++ nb ++ "  " ++ nm.(nb)
            ++ "\nmorph " ++ m[\value].round(0.01).asString;
    }
};

// ---- the window -----------------------------------------------------------------------------
status = { |msg|
    ("synth editor: " ++ msg).postln;
    log = ([msg] ++ log).keep(40);
    if(guiOpen) { ui[\log].string = log.join("\n") };
};
showFields = {
    if(guiOpen) {
        ui[\num].value = presetNum;
        ui[\name].string = presetName;
        ui[\aName] !? { |f| f.string = aName };
        ui[\bName] !? { |f| f.string = bName };
        ui[\dir].string = presetDir;
    };
};
syncFields = {
    if(guiOpen) {
        presetNum = ui[\num].value.asInteger.clip(0, 127);
        presetName = ui[\name].string;
        ui[\aName] !? { |f| aName = trim.(f.string) };
        ui[\bName] !? { |f| bName = trim.(f.string) };
        presetDir = trim.(ui[\dir].string);
        if(trim.(ui[\host].string) != bridgeHost or: { ui[\port].string.asInteger != bridgePort }) {
            setBridge.(ui[\host].string, ui[\port].string.asInteger)
        };
    };
};
refreshFiles = { |select|
    var i;
    fileList = (presetDir.standardizePath +/+ "*.json").pathMatch.sort { |a, b| a.basename < b.basename };
    if(guiOpen) {
        ignoreSel = true;
        ui[\files].items = fileList.collect(_.basename);
        i = select !? { fileList.detectIndex { |x| x.basename == select } };
        if(i.notNil) { ui[\files].value = i };
        ignoreSel = false;
    };
    fileList
};
refreshBoard = {
    boardEntries = boardEntries.asArray.sort { |a, b| a[0] < b[0] }.as(List);
    if(guiOpen) {
        ignoreSel = true;
        ui[\board].items = boardEntries.collect { |e| numStr.(e[0]) ++ "  " ++ e[1] }.asArray;
        ignoreSel = false;
    };
};
selectFile = { |i|   // a file in the list: its number and name into the fields
    var path = i !? { fileList[i] }, pr, fn;
    if(path.notNil) {
        pr = readPreset.(path); fn = numPrefix.(path.basename);
        presetNum = (pr[\preset] ?? { fn !? { fn[0] } } ?? { presetNum }).asInteger.clip(0, 127);
        presetName = (pr[\name] ?? { fn !? { fn[1] } } ?? { presetName }).asString;
        showFields.();
    };
};

makeSlider = { |p|
    var s = Slider().orientation_(\horizontal).fixedHeight_(rowH).minWidth_(80).toolTip_(tipOf.(p));
    if(p[\kind] == \int and: { p[\hi] > p[\lo] }) { s.step = 1 / (p[\hi] - p[\lo]) };
    s.action = { |w| setParam.(p, k2v.(p, w.value), true, \slider) };
    p[\gui][\slider] = s;
    s
};
makeNumber = { |p|
    var d = decimalsOf.(p), nb = NumberBox().fixedWidth_(numW).fixedHeight_(rowH).font_(fnt)
        .clipLo_(min(p[\lo], p[\hi])).clipHi_(max(p[\lo], p[\hi])).scroll_(false).toolTip_(tipOf.(p));
    if(d == 0) { nb.decimals = 0 } { nb.minDecimals = 0; nb.maxDecimals = d };
    nb.action = { |w| setParam.(p, w.value, true) };
    p[\gui][\number] = nb;
    nb
};
makeMenu = { |p, items|
    var m = PopUpMenu().items_(items).font_(fnt).fixedHeight_(rowH + 2).minWidth_(60).toolTip_(tipOf.(p));
    m.action = { |w| setParam.(p, p[\lo] + w.value, true, \menu) };
    p[\gui][\menu] = m;
    m
};
makeCheck = { |p|
    var c = CheckBox().fixedHeight_(rowH).toolTip_(tipOf.(p));
    c.action = { |w| setParam.(p, w.value.binaryValue, true, \check) };
    p[\gui][\check] = c;
    c
};
makeUnit = { |p|
    var u = StaticText().fixedWidth_(unitW).font_(fntS);
    p[\gui][\unit] = u;
    u
};
makeMarks = {   // the LFO shapes under the slider
    UserView().fixedHeight_(12).drawFunc_({ |v|
        var w = v.bounds.width, n = shapeMarks.size - 1;
        shapeMarks.do { |s, i|
            var x = 10 + (i / n * (w - 20));
            Pen.stringCenteredIn(s, Rect(x - 13, 0, 26, 12), fntS, Color.gray(0.5));
        };
    })
};
// one parameter: label | slider, menu or switch | number | unit; returns the grid rows it used
addRow = { |grid, row, p|
    var items = enumItems.(p), rows = 1;
    p[\gui] = ();
    grid.add(StaticText().string_(p[\name]).font_(fnt).fixedWidth_(labelW).toolTip_(tipOf.(p)), row, 0);
    case
    { items.notNil } { grid.addSpanning(makeMenu.(p, items), row, 1, 1, 3) }
    { isSwitch.(p) } { grid.add(makeCheck.(p), row, 1) }
    {
        grid.add(makeSlider.(p), row, 1);
        grid.add(makeNumber.(p), row, 2);
        grid.add(makeUnit.(p), row, 3);
        if(isShape.(p)) { grid.add(makeMarks.(), row + 1, 1); rows = 2 };
    };
    refresh.(p);
    rows
};
addNameRow = { |grid, row, o|
    var f = TextField().string_(if(o == "a") { aName } { bName }).font_(fnt).fixedHeight_(rowH + 2);
    var tip = o ++ "_table in preset files: the wavetable's name as the board's catalogue shows it "
        ++ "(the .wtl file name without its number); empty = not written.\nA loaded file that names "
        ++ "the table doesn't send " ++ o ++ "Table / " ++ o ++ "Bank: the board resolves the name.";
    f.toolTip = tip;
    f.action = { syncFields.() };
    f.keyUpAction = { syncFields.() };
    ui[(o ++ "Name").asSymbol] = f;
    grid.add(StaticText().string_(o ++ "_table").font_(fnt).fixedWidth_(labelW).toolTip_(tip), row, 0);
    grid.addSpanning(f, row, 1, 1, 3);
    1
};
// the mod matrix: per slot  source | destination  and  amount | value
buildMatrix = { |grid, list|
    var slots = Dictionary.new, extra = List.new, row = 0;
    list.do { |p|
        var m = p[\name].findRegexp("^mod([0-9]+)(Src|Dst|Amt)$"), k;
        if(m.size >= 3) {
            k = m[1][1].asInteger;
            if(slots[k].isNil) { slots[k] = () };
            slots[k][m[2][1].asSymbol] = p;
        } { extra.add(p) };
    };
    grid.setColumnStretch(1, 1);
    grid.setColumnStretch(2, 1);
    grid.add(StaticText().string_("source").font_(fntS), row, 1);
    grid.add(StaticText().string_("destination").font_(fntS), row, 2);
    grid.add(StaticText().string_("amount").font_(fntS), row, 3);
    row = row + 1;
    slots.keys.asArray.sort.do { |k|
        var e = slots[k];
        grid.addSpanning(StaticText().string_(k.asString).font_(fntB).fixedWidth_(18), row, 0, 2, 1);
        e[\Src] !? { |p| p[\gui] = (); grid.add(makeMenu.(p, enumItems.(p) ?? { numItems.(p) }), row, 1); refresh.(p) };
        e[\Dst] !? { |p| p[\gui] = (); grid.addSpanning(makeMenu.(p, enumItems.(p) ?? { numItems.(p) }), row, 2, 1, 2); refresh.(p) };
        e[\Amt] !? { |p|
            p[\gui] = ();
            grid.addSpanning(makeSlider.(p), row + 1, 1, 1, 2);
            grid.add(makeNumber.(p), row + 1, 3);
            refresh.(p);
        };
        row = row + 2;
    };
    extra.do { |p| row = row + addRow.(grid, row, p) };
    row
};
makeSection = { |key|
    var list = sections[key], grid, row = 0, lastSub, named = false, o;
    if(list.isNil or: { list.isEmpty }) { nil } {
        grid = GridLayout().hSpacing_(4).vSpacing_(2).margins_(0);
        if(key == \modMatrix) { buildMatrix.(grid, list) } {
            grid.setColumnStretch(1, 1);
            list.do { |p|
                var sub = subOf.(p);
                if(sub[1].notNil and: { sub[0] != lastSub }) {
                    grid.addSpanning(StaticText().string_(sub[1]).font_(fntB), row, 0, 1, 4);
                    row = row + 1; lastSub = sub[0];
                };
                row = row + addRow.(grid, row, p);
                if("^[ab]Table$".matchRegexp(p[\name])) {
                    row = row + addNameRow.(grid, row, p[\name][0].asString); named = true
                };
            };
            o = (oscA: "a", oscB: "b")[key];
            if(o.notNil and: { named.not }) { addNameRow.(grid, row, o) };
        };
        View().background_(Color.gray(0.5, 0.12)).layout_(VLayout(
            StaticText().string_(titles[key] ? key.asString).font_(fntB), grid).margins_(6).spacing_(4))
    }
};
makePage = { |cols, note|
    var canvas = View(), sv = ScrollView().hasBorder_(false), hl;
    hl = HLayout(*cols.collect { |keys|
        [VLayout(*(keys.collect { |k| makeSection.(k) }.reject(_.isNil) ++ [nil])).spacing_(8), stretch: 1]
    }).spacing_(10).margins_(2);
    canvas.layout = if(note.notNil) {
        VLayout(StaticText().string_(note).font_(fnt), hl).margins_(2).spacing_(6)
    } { hl };
    sv.canvas = canvas;
    sv
};
buildWindow = {
    var left, stack, tabBtns, selectTab, btn, head, label;
    fnt = Font.sansSerif(12); fntB = Font.sansSerif(12, true); fntS = Font.sansSerif(10);
    ui = ();
    guiOpen = true;   // the rows set their widgets as they are made
    ui[\win] = Window("Synth preset editor", Rect(20, 20, 1380, 840));
    btn = { |text, tip, func|
        Button().states_([[text]]).font_(fnt).toolTip_(tip).action_({ syncFields.(); func.() })
    };
    head = { |s| StaticText().string_(s).font_(fntB) };
    label = { |s| StaticText().string_(s).font_(fnt) };

    ui[\host] = TextField().string_(bridgeHost).font_(fnt).toolTip_("Address of host/osc_bridge.py");
    ui[\port] = TextField().string_(bridgePort.asString).font_(fnt).fixedWidth_(60).toolTip_("Its OSC port");
    [ui[\host], ui[\port]].do { |f| f.action = { syncFields.() }; f.keyUpAction = { syncFields.() } };
    ui[\num] = NumberBox().clipLo_(0).clipHi_(127).decimals_(0).step_(1).scroll_step_(1)
        .font_(fnt).fixedWidth_(52).value_(presetNum).toolTip_("Preset number, 0 .. 127 (files and board)");
    ui[\name] = TextField().string_(presetName).font_(fnt).toolTip_("Preset name");
    ui[\dir] = TextField().string_(presetDir).font_(fnt).toolTip_("Folder of the preset files (Enter: list it)");
    ui[\dir].action = { syncFields.(); refreshFiles.() };
    ui[\files] = ListView().font_(fnt).toolTip_("Preset files: double click or Enter loads one");
    ui[\files].action = { |v| if(ignoreSel.not) { selectFile.(v.value) } };
    ui[\files].enterKeyAction = { syncFields.(); loadSelected.() };
    ui[\files].mouseDownAction = { |v, x, y, mod, button, clicks|
        if(clicks == 2) { { syncFields.(); loadSelected.() }.defer(0.05) };
        nil
    };
    ui[\board] = ListView().font_(fnt).toolTip_("The board's presets (List): click one to pick its number");
    ui[\board].action = { |v|
        if(ignoreSel.not) {
            v.value !? { |i| boardEntries[i] !? { |e| presetNum = e[0]; presetName = e[1]; showFields.() } }
        }
    };
    ui[\log] = TextView().editable_(false).font_(fntS).fixedHeight_(120);
    ui[\follow] = CheckBox().string_("Follow the board").font_(fnt).value_(follow)
        .toolTip_("/synth/watch: the board reports each parameter that changes (MIDI knobs, presets, the morph)")
        .action_({ |c| follow = c.value; osc.("/synth/watch", follow.binaryValue) });
    ui[\now] = StaticText().font_(fnt).string_("").toolTip_("The board's presets A and B and the morph between them");

    left = View().fixedWidth_(300).layout_(VLayout(
        head.("Bridge"),
        HLayout(ui[\host], ui[\port]),
        head.("Preset"),
        HLayout(label.("number"), ui[\num], label.("name"), ui[\name]),
        head.("Files on this computer"),
        HLayout(ui[\dir], btn.("List", "List the folder's .json files", { refreshFiles.() })),
        [ui[\files], stretch: 3],
        HLayout(
            btn.("Save file", "Write the patch as NNN_name.json into the folder", { saveFile.() }),
            btn.("Load file", "Load the selected file: set the editor and send it to the board", { loadSelected.() })),
        head.("Board"),
        HLayout(
            btn.("List", "/synth/preset/list: the presets on the board's SD card", { boardList.() }),
            btn.("Get from board", "/synth/dump: set the editor from the board's patch (sends nothing)", { getFromBoard.() })),
        [ui[\board], stretch: 2],
        ui[\follow],
        ui[\now],
        HLayout(
            btn.("Save on board", "/synth/preset/save number name: the board stores its current patch", { boardSave.() }),
            btn.("Load on board", "/synth/preset/load number: the board loads it, then Get from board", { boardLoad.() }),
            btn.("Delete on board", "/synth/preset/delete number: the board deletes that preset's file (click twice)", { boardDelete.() })),
        HLayout(
            btn.("Send all", "Send the whole patch (table numbers only for an oscillator without a table name)", { sendAll.() }),
            btn.("Init patch", "Every patch parameter to its default, sent", { initPatch.() })),
        ui[\log]
    ).margins_(0).spacing_(4));

    stack = StackLayout(*pageDefs.collect { |pd| makePage.(pd[1], pd[2]) });
    tabBtns = pageDefs.collect { |pd, i|
        Button().states_([[pd[0]], [pd[0], Color.white, Color.new255(60, 100, 150)]]).font_(fnt)
            .action_({ selectTab.(i) })
    };
    selectTab = { |i| stack.index = i; tabBtns.do { |b, j| b.value = (i == j).binaryValue } };
    ui[\selectTab] = selectTab;
    ui[\win].layout = HLayout(left,
        VLayout(HLayout(*(tabBtns ++ [nil])).spacing_(4), stack).spacing_(4).margins_(0)
    ).margins_(8).spacing_(10);
    selectTab.(0);
    ui[\win].onClose = {
        guiOpen = false;
        osc.("/synth/watch", 0);
        oscDefs.do { |k| OSCdef(k).free };
        if(exitOnClose) { { 0.exit }.defer(0.2) };
    };
    ui[\win].front;
    refreshFiles.();
    status.(params.size.asString ++ " parameters from " ++ hdrPath.basename ++ ", bridge "
        ++ bridgeHost ++ ":" ++ bridgePort.asString);
};

// ---- start ----------------------------------------------------------------------------------
main = {
    hdrText = File.readAllString(hdrPath);
    htmlText = if(File.exists(htmlPath)) { File.readAllString(htmlPath) } { "" };
    params = parseHeader.(hdrText);
    byName = Dictionary.new; byLower = Dictionary.new;
    params.do { |p| byName[p[\name]] = p; byLower[p[\name].toLower] = p };
    sources = parseSources.(hdrText) ?? { jsBlock.(htmlText, "const SYN_SOURCES =", "];") !? { |b| jsScan.(b).collect(_[1]) } };
    warps = jsBlock.(htmlText, "const WARPS =", "];") !? { |b| jsScan.(b).collect(_[1]) };
    descs = Dictionary.new;
    jsBlock.(htmlText, "const SYN_DESC =", "\n};") !? { |b|
        jsScan.(b).do { |e| if(e[0].notNil) { descs[e[0]] = e[1] } }
    };
    dstNames = ["none"] ++ params.select { |p| p[\mod] }.collect { |p| p[\name] };
    sections = IdentityDictionary.new;
    params.do { |p|
        var g = classify.(p);
        p[\group] = g;
        p[\unit] = unitOf.(p);
        p[\value] = constrain.(p, p[\def]);
        if(sections[g].isNil) { sections[g] = List.new };
        sections[g].add(p);
    };
    sections.do { |list| list.sort { |a, b|
        var sa = subOf.(a)[0], sb = subOf.(b)[0];
        (sa < sb) or: { sa == sb and: { a[\id] <= b[\id] } }
    } };
    patchParams = params.select { |p| isPatch.(p) };
    boardEntries = List.new; log = []; fileList = [];
    exitOnClose = Platform.ideName == "none" and: { ~synthEditorNoExit != true };

    oscDefs = [\synthEditorEntry, \synthEditorListDone, \synthEditorParam, \synthEditorDumpDone,
        \synthEditorSaved, \synthEditorLoaded, \synthEditorDeleted, \synthEditorError];
    OSCdef(\synthEditorSaved, { |msg|
        { status.("board: saved preset " ++ msg[1].asString ++ " " ++ msg[2].asString);
            if(awaitSave) { awaitSave = false; boardList.() } }.defer
    }, '/synth/preset/saved');
    OSCdef(\synthEditorLoaded, { |msg|
        { status.("board: loaded preset " ++ msg[1].asString ++ " " ++ msg[2].asString);
            if(awaitLoad) { awaitLoad = false; getFromBoard.() } }.defer
    }, '/synth/preset/loaded');
    OSCdef(\synthEditorDeleted, { |msg|
        { status.("board: deleted preset " ++ msg[1].asString);
            if(awaitDelete) { awaitDelete = false; boardList.() } }.defer
    }, '/synth/preset/deleted');
    OSCdef(\synthEditorError, { |msg|
        { status.("board: " ++ msg[1].asString); awaitSave = false; awaitLoad = false; awaitDelete = false }.defer
    }, '/synth/preset/error');
    OSCdef(\synthEditorEntry, { |msg| { onEntry.(msg[1], msg[2]) }.defer }, '/synth/preset/entry');
    OSCdef(\synthEditorListDone, { |msg|
        { status.("board: " ++ boardEntries.size.asString ++ " presets"); nowText.() }.defer
    }, '/synth/preset/list/done');
    OSCdef(\synthEditorParam, { |msg| { onParam.(msg[1], msg[2]) }.defer }, '/synth/param');
    OSCdef(\synthEditorDumpDone, { |msg|
        { status.("board: got " ++ dumpCount.asString ++ " parameters"
            ++ (if(dumpUnknown > 0) { ", " ++ dumpUnknown.asString ++ " unknown" } { "" })) }.defer
    }, '/synth/dump/done');

    // a previous editor's window goes (without quitting sclang)
    ~synthEditor !? { |e| e[\keepRunning].value; e[\window] !? { |w| if(w.isClosed.not) { w.close } } };
    buildWindow.();
    ~synthEditor = (
        repo: repo, params: params, byName: byName, sections: sections, patchParams: patchParams,
        dstNames: dstNames, sources: sources, warps: warps, descs: descs,
        k2v: k2v, v2k: v2k, setParam: setParam, unitText: unitText, enumItems: enumItems, tipOf: tipOf,
        json: currentJSON, readPreset: readPreset, applyPreset: applyPreset, loadFile: loadFile,
        saveFile: saveFile, fileName: fileName, refreshFiles: refreshFiles, sendAll: sendAll,
        initPatch: initPatch, getFromBoard: getFromBoard, boardList: boardList,
        setBridge: { |host, port| setBridge.(host, port); if(guiOpen) { ui[\host].string = bridgeHost; ui[\port].string = bridgePort.asString } },
        setPreset: { |num, name, dir, an, bn|
            num !? { presetNum = num.asInteger.clip(0, 127) }; name !? { presetName = name.asString };
            dir !? { presetDir = dir.asString }; an !? { aName = an.asString }; bn !? { bName = bn.asString };
            showFields.()
        },
        state: { (num: presetNum, name: presetName, dir: presetDir, aName: aName, bName: bName,
            board: boardEntries.copy, files: fileList.copy, log: log.copy) },
        keepRunning: { exitOnClose = false },
        window: ui[\win], ui: ui
    );
    // start from the board's patch and list its presets (when the bridge answers), then follow it
    getFromBoard.();
    boardList.();
    if(follow) { osc.("/synth/watch", 1) };
};

if(File.exists(hdrPath)) { main.() } {
    ("synth editor: can't find " ++ hdrPath ++ "; set ~synthEditorRepo = \"path/to/the/repo\" and run it again").error
};
)
