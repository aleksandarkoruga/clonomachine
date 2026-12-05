// Out-of-context wrapper for rtl/sampler_engine.v with its PV unit and plate reverb (3 slots, as in
// the SoC; see ooc_osc.v).
`default_nettype none
module ooc_top (
    input  wire clk,
    input  wire din,
    output reg  dout
);
    reg [127:0] sh;
    always @(posedge clk) sh <= {sh[126:0], din};
    wire cr, rqv, ostb, tick, swe;
    wire [24:0] rqa;
    wire signed [23:0] ol, orr;
    wire [5:0] sa;
    wire [31:0] sd;
    sampler_engine #(.N_SLOTS(3), .SLOT_BITS(2), .HANN_HEX("../../../rtl/hann.hex"), .EXP2_HEX("../../../rtl/exp2.hex"),
                     .PV_SIN_HEX("../../../rtl/pv_sin.hex"), .PV_ATAN_HEX("../../../rtl/pv_atan.hex"),
                     .PV_WIN_HEX("../../../rtl/pv_win.hex"), .RV_T0_HEX("../../../rtl/rv_t0.hex"),
                     .RV_T1_HEX("../../../rtl/rv_t1.hex")) u (
        .clk(clk), .rst(sh[0]), .cmd_valid(sh[1]), .cmd_ready(cr), .cmd_addr(sh[9:2]), .cmd_data(sh[41:10]),
        .req_valid(rqv), .req_ready(sh[42]), .req_addr(rqa), .fill_valid(sh[43]), .fill_data(sh[59:44]),
        .synth_in(sh[83:60]), .out_stb(ostb), .out_l(ol), .out_r(orr), .tick_out(tick),
        .stat_we(swe), .stat_addr(sa), .stat_data(sd)
    );
    always @(posedge clk) dout <= ^{cr, rqv, rqa, ostb, ol, orr, tick, swe, sa, sd};
endmodule
