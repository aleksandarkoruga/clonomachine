// Headless check of host/synth_editor.scd: it loads, reads the parameters, follows /synth/param
// (as host/osc_bridge.py sends them while it watches the board), keeps a value it has just sent,
// shows the presets line. No bridge or board needed:
//   QT_QPA_PLATFORM=offscreen sclang host/test_synth_editor.scd
(
var here = thisProcess.nowExecutingPath.dirname, fails = 0, check, e;
check = { |ok, what| ((if(ok) { "  ok    " } { fails = fails + 1; "  FAIL  " }) ++ what).postln };
~synthEditorNoExit = true;
~synthEditorRepo = here.dirname;
(here +/+ "synth_editor.scd").load;
e = ~synthEditor;
check.(e.notNil and: { e[\params].size > 150 }, "the editor loads its parameters");
AppClock.sched(0.5, {
    var me = NetAddr.localAddr;
    me.sendMsg("/synth/param", "cutoff", 1234.5);   // as the board reports a MIDI knob
    me.sendMsg("/synth/param", "presetA", 17);
    me.sendMsg("/synth/param", "presetMorph", 0.25);
    nil
});
AppClock.sched(1.0, {
    var cut = e[\byName]["cutoff"];
    check.((cut[\value] - 1234.5).abs < 1, "follows /synth/param (cutoff " ++ cut[\value].round(0.1) ++ ")");
    e[\setParam].(e[\byName]["res"], 2.0);                     // sent from the editor
    NetAddr.localAddr.sendMsg("/synth/param", "res", 0.9);     // the board's report from before it
    nil
});
AppClock.sched(1.5, {
    var res = e[\byName]["res"], now = e[\ui][\now].string;
    check.((res[\value] - 2.0).abs < 0.01, "a value just sent stays (res " ++ res[\value] ++ ")");
    check.(now.contains("A 17") and: { now.contains("morph 0.25") }, "the presets line: " ++ now.replace("\n", " / "));
    (if(fails == 0) { "ALL PASS" } { fails.asString ++ " FAILED" }).postln;
    e[\window].close;
    { fails.min(1).exit }.defer(0.3);
    nil
});
)
