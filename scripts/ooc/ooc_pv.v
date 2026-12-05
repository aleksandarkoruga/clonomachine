// Out-of-context wrapper for rtl/pv_unit.v (3 slots, as in the SoC; see ooc_osc.v).
`default_nettype none
module ooc_top (
    input  wire clk,
    input  wire din,
    output reg  dout
);
    reg [399:0] sh;
    always @(posedge clk) sh <= {sh[398:0], din};
    wire jr, emack, rqv, busy;
    wire [2:0] cb;
    wire [24:0] rqa;
    wire signed [27:0] emq;
    wire [31:0] misses;
    pv_unit #(.NS(3), .SB(2), .SIN_HEX("../../../rtl/pv_sin.hex"), .ATAN_HEX("../../../rtl/pv_atan.hex"),
              .WIN_HEX("../../../rtl/pv_win.hex")) u (
        .clk(clk), .rst(sh[0]), .now(sh[32:1]),
        .job_valid(sh[33]), .job_ready(jr), .job_slot(sh[35:34]), .job_clear(sh[36]), .job_win(sh[38:37]),
        .job_reset(sh[39]), .job_notr(sh[40]), .job_c(sh[72:41]), .job_dl(sh[104:73]), .job_ph(sh[160:105]),
        .job_ahead(sh[176:161]), .job_inc(sh[208:177]), .job_rate(sh[235:209]), .job_base(sh[259:236]),
        .job_frames(sh[283:260]),
        .job_share(sh[300:284]), .job_wininc(sh[327:301]), .job_hop(sh[341:328]),
        .em_req(sh[342]), .em_slot(sh[344:343]), .em_addr(sh[356:345]), .em_ack(emack), .em_q(emq),
        .clr_busy(cb), .req_valid(rqv), .req_ready(sh[357]), .req_addr(rqa), .fill_valid(sh[358]),
        .fill_data(sh[374:359]), .misses(misses), .busy(busy)
    );
    always @(posedge clk) dout <= ^{jr, emack, emq, cb, rqv, rqa, misses, busy};
endmodule
