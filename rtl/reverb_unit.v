// Plate reverb: the PMWave UGen (github.com/aleksandarkoruga/pmwave) as a 2x2 plate, bit-exact with
// model/reverb_model.cpp (see there for the arithmetic). Runs beside the engine in the audio
// clock domain: start takes one input sample (the voices' send mix), out holds the plate's
// sample when busy drops, about 270 cycles later (of 1024 per sample).
//
//   16 rails, 2048 x s18 each, in one 32K x 18 block RAM (32 EBR) at {rail, slot}
//   rail r: length len (Q11.20) -> delay d, fraction k (10 bits) -> taps t0 t1 = T0/T1[k],
//           t2 t3 = T1/T0[1024-k] (0 for k = 0) -> x = taps . ring[w-d .. w-d-3] (s24 Q2.22)
//           -> y = gain x + pole y[n-1] -> wave = lp = y; len += inc
//   junctions p[J] = (4 arriving waves) / 2, p[0] += 0.4 in
//   ring writes at slot w-1: p - wave, 24 -> 18 bits with stochastic rounding (xorshift32)
//   out = (p[3] + p[1]) / 2
//
// Registers (from the soft core, fw/reverb_ctl.c), taken at a block start (every 256 samples)
// when start comes: page 0 (waddr[5] = 0): 0..15 next target length (Q11.20), 16..31 next gain
// (Q1.17); page 1: 0..15 next pole (Q1.17). Each rail then ramps to its target over the block.
//
// The one multiplier (25 x 18, split like the engine's) has 3 cycles of latency.
//
// Shimmer (model/reverb_model.h): a pitch shifter in the plate's loop on its own 18 x 18
// multiplier and a 2048 x 18 delay (2 EBR), run from the third cycle while the plate works (~50
// cycles); its feedback joins the next input. Page 1 regs 16..19: feedback gain (Q3.15, 0 off),
// shifter phase increments 1 and 2 ((ratio - 1) * 2^21), bit 0 both shifters.
module reverb_unit #(
    parameter T0_HEX = "rv_t0.hex",
    parameter T1_HEX = "rv_t1.hex"
) (
    input  wire               clk,
    input  wire               rst,
    input  wire               start,
    input  wire signed [23:0] in,
    output reg  signed [23:0] out,
    output wire               busy,
    input  wire               we,
    input  wire [5:0]         waddr,
    input  wire [31:0]        wdata
);
    // ------------------------------------------------------------------ helpers
    function signed [23:0] sat24;
        input signed [47:0] v;
        begin
            if (v > 48'sd8388607)       sat24 = 24'sd8388607;
            else if (v < -48'sd8388608) sat24 = -24'sd8388608;
            else                        sat24 = v[23:0];
        end
    endfunction
    function signed [17:0] sat18;
        input signed [31:0] v;
        begin
            if (v > 32'sd131071)       sat18 = 18'sd131071;
            else if (v < -32'sd131072) sat18 = -18'sd131072;
            else                       sat18 = v[17:0];
        end
    endfunction

    // ------------------------------------------------------------------ registers
    reg [30:0] nxt_tgt  [0:15];
    reg [16:0] nxt_gain [0:15];
    reg [16:0] nxt_pole [0:15];
    reg [30:0] tgt      [0:15];   // taken at the block start
    reg [16:0] gain     [0:15];
    reg [16:0] pole     [0:15];
    reg [31:0] len      [0:15];
    reg signed [31:0] inc [0:15];
    reg signed [23:0] lp   [0:15];
    reg signed [23:0] wave [0:15];
    reg signed [23:0] p    [0:3];
    integer i;

    always @(posedge clk)
        if (we) begin
            if (!waddr[5] && !waddr[4]) nxt_tgt[waddr[3:0]]  <= wdata[30:0];
            if (!waddr[5] &&  waddr[4]) nxt_gain[waddr[3:0]] <= wdata[16:0];
            if ( waddr[5] && !waddr[4]) nxt_pole[waddr[3:0]] <= wdata[16:0];
        end
    reg [16:0] sh_fbg;                   // shimmer: feedback gain, phase increments, both shifters
    reg [31:0] sh_inc0, sh_inc1;
    reg        sh_dual;
    always @(posedge clk)
        if (rst) begin
            sh_fbg  <= 17'd0;
            sh_inc0 <= 32'd0;
            sh_inc1 <= 32'd0;
            sh_dual <= 1'b0;
        end else if (we && waddr[5] && waddr[4])
            case (waddr[1:0])
            2'd0: sh_fbg  <= wdata[16:0];
            2'd1: sh_inc0 <= wdata;
            2'd2: sh_inc1 <= wdata;
            default: sh_dual <= wdata[0];
            endcase
    reg signed [17:0] sh_f;              // the shimmer's feedback (Q2.16), into the next input
    wire signed [23:0] ins = sat24($signed({{24{in[23]}}, in}) + ($signed({{30{sh_f[17]}}, sh_f}) <<< 6));

    // ------------------------------------------------------------------ DC blockers
    // One-pole high-pass on the input and the output, y = x - x1 + y1 - y1/1024 (~7.5 Hz), 8
    // fraction bits: the plate's gain at DC is large, so a DC offset in the send would pin the
    // return at a rail. Updated at each start (two stages): the plate takes last sample's input,
    // out is the output before last (model/reverb_model.cpp, bit-exact).
    reg signed [23:0] out_raw, hx_in, hx_out, hp_in;
    reg signed [24:0] hd_in, hd_out;
    reg signed [39:0] hy_in, hy_out, hl_in, hl_out;
    reg [1:0]         hp_s;
    reg               sh_go;             // out is this sample's: the shimmer starts
    wire              hp_go;
    always @(posedge clk) begin
        if (rst) begin
            hp_s <= 2'd0;
            sh_go <= 1'b0;
            hx_in <= 0; hx_out <= 0; hp_in <= 0; out <= 0;
            hy_in <= 0; hy_out <= 0;
        end else begin
            hp_s <= {hp_s[0], hp_go};
            sh_go <= hp_s[1];
            if (hp_go) begin
                hd_in  <= $signed({ins[23], ins}) - $signed({hx_in[23], hx_in});
                hd_out <= $signed({out_raw[23], out_raw}) - $signed({hx_out[23], hx_out});
                hx_in  <= ins;
                hx_out <= out_raw;
                hl_in  <= hy_in - (hy_in >>> 10);
                hl_out <= hy_out - (hy_out >>> 10);
            end
            if (hp_s[0]) begin
                hy_in  <= hl_in + ($signed({{15{hd_in[24]}}, hd_in}) <<< 8);
                hy_out <= hl_out + ($signed({{15{hd_out[24]}}, hd_out}) <<< 8);
            end
            if (hp_s[1]) begin
                hp_in <= sat24(hy_in >>> 8);
                out   <= sat24(hy_out >>> 8);
            end
        end
    end
    // ------------------------------------------------------------------ memories
    reg [17:0] ram [0:32767];
    reg [14:0] ram_ra, ram_wa;
    reg [17:0] ram_q, ram_wd;
    reg        ram_we;
    always @(posedge clk) begin
        ram_q <= ram[ram_ra];
        if (ram_we) ram[ram_wa] <= ram_wd;
    end
    integer k0;
    initial for (k0 = 0; k0 < 32768; k0 = k0 + 1) ram[k0] = 18'd0;

    reg [17:0] t0rom [0:1023];
    reg [17:0] t1rom [0:1023];
    initial begin
        $readmemh(T0_HEX, t0rom);
        $readmemh(T1_HEX, t1rom);
    end
    reg [9:0]  ta, tb;
    reg [17:0] t0a, t1a, t0b, t1b;
    always @(posedge clk) begin
        t0a <= t0rom[ta];
        t1a <= t1rom[ta];
        t0b <= t0rom[tb];
        t1b <= t1rom[tb];
    end

    // ------------------------------------------------------------------ multiplier
    // mp = ma * mb, 3-cycle latency (operands registered by the FSM)
    reg  signed [24:0] ma;
    reg  signed [17:0] mb;
    reg  signed [25:0] m_ph;   // ma[24:17] * mb
    reg  signed [35:0] m_pl;   // ma[16:0]  * mb
    reg  signed [42:0] mp;
    always @(posedge clk) begin
        m_ph <= $signed(ma[24:17]) * mb;
        m_pl <= $signed({1'b0, ma[16:0]}) * mb;
        mp   <= ($signed(m_ph) <<< 17) + m_pl;
    end

    // ------------------------------------------------------------------ FSM
    localparam S_IDLE = 3'd0, S_PRE = 3'd1, S_RAIL = 3'd2, S_JUNC = 3'd3, S_JIN = 3'd4, S_SCAT = 3'd5,
               S_SCAT0 = 3'd6;
    reg [2:0]  state;
    assign hp_go = start && state == S_IDLE;  // the FSM takes the sample now
    reg [3:0]  r;              // rail; in S_SCAT the write index
    reg [3:0]  rs;             // S_SCAT: the index whose value is formed (one ahead of r)
    reg [3:0]  st;             // cycle within a rail / the pre-roll
    reg [10:0] w;
    reg [7:0]  cnt;
    reg [31:0] rng;
    reg signed [23:0] in_r, inq;
    reg [10:0] dly;            // delay of the rail being read
    reg        kz;             // fraction 0: t2 = t3 = 0
    reg signed [17:0] tp0, tp1, tp2, tp3;
    reg signed [17:0] a0, a1, a2, a3;
    reg signed [42:0] acc;
    wire sh_busy;
    assign busy = (state != S_IDLE) || start || sh_busy;

    wire [3:0] wj = {rs[3:2], 2'b00};  // scatter: the junction's first rail
    wire [1:0] jj = rs[3:2];
    reg signed [24:0] sv, sv_q;        // scatter value p - wave (sv_q: registered, for r)
    reg [31:0] rn;
    always @(*) begin
        case (rs[1:0])
        2'd0: sv = $signed(p[jj ^ 2'd1]) - $signed(wave[wj + 4'd2]);
        2'd1: sv = $signed(p[jj ^ 2'd2]) - $signed(wave[wj + 4'd3]);
        2'd2: sv = $signed(p[jj])        - $signed(wave[wj + 4'd0]);
        default: sv = $signed(p[jj])     - $signed(wave[wj + 4'd1]);
        endcase
        rn = rng ^ (rng << 13);
        rn = rn ^ (rn >> 17);
        rn = rn ^ (rn << 5);
    end

    always @(posedge clk) begin
        ram_we <= 1'b0;
        if (rst) begin
            state <= S_IDLE;
            w     <= 11'd0;
            cnt   <= 8'd0;
            rng   <= 32'h2545F491;
            out_raw <= 24'sd0;
            for (i = 0; i < 16; i = i + 1) begin
                len[i]  <= 32'd1024 << 20;
                inc[i]  <= 32'sd0;
                gain[i] <= 17'd0;
                pole[i] <= 17'd0;
                lp[i]   <= 24'sd0;
                wave[i] <= 24'sd0;
                tgt[i]  <= 31'd1024 << 20;
                nxt_tgt[i] <= 31'd1024 << 20;
            end
        end else case (state)
        S_IDLE: if (start) begin
            in_r <= in;
            if (cnt == 8'd0)                   // block start: the soft core's registers
                for (i = 0; i < 16; i = i + 1) begin
                    tgt[i]  <= nxt_tgt[i];
                    gain[i] <= nxt_gain[i];
                    pole[i] <= nxt_pole[i];
                end
            ma    <= {hp_in[23], hp_in};       // 0.4 in (last sample's, DC blocked)
            mb    <= 18'sd52429;
            st    <= 4'd0;
            state <= S_PRE;
        end
        S_PRE: begin                           // the input product
            st <= st + 1'b1;
            if (st == 4'd2) begin
                inq   <= sat24((mp + 43'sd65536) >>> 17);
                r     <= 4'd0;
                st    <= 4'd0;
                state <= S_RAIL;
            end
        end
        S_RAIL: begin
            st <= st + 1'b1;
            case (st)
            4'd0: begin
                if (cnt == 8'd0)
                    inc[r] <= ($signed({1'b0, tgt[r]}) - $signed(len[r])) >>> 8;
                dly    <= len[r][30:20];
                kz     <= (len[r][19:10] == 10'd0);
                ta     <= len[r][19:10];
                tb     <= 10'd0 - len[r][19:10];   // 1024 - k (k = 0: unused)
                ram_ra <= {r, w - len[r][30:20]};
            end
            4'd1: ram_ra <= {r, w - dly - 11'd1};
            4'd2: begin
                ram_ra <= {r, w - dly - 11'd2};
                tp0 <= t0a;
                tp1 <= t1a;
                tp2 <= kz ? 18'sd0 : t1b;
                tp3 <= kz ? 18'sd0 : t0b;
                a0  <= ram_q;
            end
            4'd3: begin
                ram_ra <= {r, w - dly - 11'd3};
                a1 <= ram_q;
                ma <= {{7{a0[17]}}, a0};
                mb <= tp0;
            end
            4'd4: begin
                a2 <= ram_q;
                ma <= {{7{a1[17]}}, a1};
                mb <= tp1;
            end
            4'd5: begin
                a3 <= ram_q;
                ma <= {{7{a2[17]}}, a2};
                mb <= tp2;
            end
            4'd6: begin
                acc <= mp;
                ma  <= {{7{a3[17]}}, a3};
                mb  <= tp3;
            end
            4'd7: acc <= acc + mp;
            4'd8: acc <= acc + mp;
            4'd9: acc <= acc + mp;
            4'd10: begin : x_in                // x, then gain x
                reg signed [23:0] x;
                x  = sat24((acc + 43'sd256) >>> 9);
                ma <= {x[23], x};
                mb <= $signed({1'b0, gain[r]});
            end
            4'd11: begin
                ma <= {lp[r][23], lp[r]};
                mb <= $signed({1'b0, pole[r]});
            end
            4'd13: acc <= mp;
            4'd14: begin : y_out
                reg signed [23:0] y;
                y = sat24((acc + mp + 43'sd65536) >>> 17);
                lp[r]   <= y;
                wave[r] <= y;
                len[r]  <= len[r] + inc[r];
                st      <= 4'd0;
                if (r == 4'd15)
                    state <= S_JUNC;
                r <= r + 1'b1;
            end
            default: ;
            endcase
        end
        S_JUNC: begin                          // J = i*2 + j: E = J^1, S = J^2
            for (i = 0; i < 4; i = i + 1)
                p[i] <= sat24(($signed(wave[i * 4 + 0]) + $signed(wave[i * 4 + 1]) +
                               $signed(wave[(i ^ 1) * 4 + 2]) + $signed(wave[(i ^ 2) * 4 + 3]) + 48'sd1) >>> 1);
            state <= S_JIN;
        end
        S_JIN: begin
            p[0]  <= sat24($signed(p[0]) + $signed(inq));
            r     <= 4'd0;
            rs    <= 4'd0;
            state <= S_SCAT0;
        end
        S_SCAT0: begin                         // the first scatter value
            sv_q  <= sv;
            rs    <= rs + 1'b1;
            state <= S_SCAT;
        end
        S_SCAT: begin                          // ring writes, stochastic rounding 24 -> 18 bits
            sv_q   <= sv;
            rs     <= rs + 1'b1;
            rng    <= rn;
            ram_we <= 1'b1;
            ram_wa <= {r, w - 11'd1};
            ram_wd <= sat18(($signed({{7{sv_q[24]}}, sv_q}) + $signed({26'd0, rn[31:26]})) >>> 6);
            r      <= r + 1'b1;
            if (r == 4'd15) begin
                out_raw <= sat24(($signed(p[3]) + $signed(p[1]) + 48'sd1) >>> 1);
                w     <= w + 1'b1;
                cnt   <= cnt + 1'b1;
                state <= S_IDLE;
            end
        end
        default: state <= S_IDLE;
        endcase
    end

    // ------------------------------------------------------------------ shimmer
    reg [17:0] shd [0:2047];
    reg [10:0] shd_ra, shd_wa;
    reg [17:0] shd_q, shd_wd;
    reg        shd_we;
    always @(posedge clk) begin
        if (shd_we) shd[shd_wa] <= shd_wd;
        shd_q <= shd[shd_ra];
    end
    integer k1;
    initial for (k1 = 0; k1 < 2048; k1 = k1 + 1) shd[k1] = 18'd0;
    reg signed [17:0] sm_a, sm_b;        // its multiplier: the product two cycles after the operands
    reg signed [35:0] sm_p;
    always @(posedge clk)
        sm_p <= sm_a * sm_b;
    function signed [17:0] sat18w;
        input signed [19:0] v;
        begin
            if (v > 20'sd131071)       sat18w = 18'sd131071;
            else if (v < -20'sd131072) sat18w = -18'sd131072;
            else                       sat18w = v[17:0];
        end
    endfunction
    localparam SH_IDLE = 5'd0, SH_T0 = 5'd1, SH_T1 = 5'd2, SH_T2 = 5'd3, SH_T3 = 5'd4, SH_T4 = 5'd5,
               SH_T5 = 5'd6, SH_X0 = 5'd7, SH_X1 = 5'd8, SH_X2 = 5'd9, SH_L0 = 5'd10, SH_L2 = 5'd11,
               SH_C0 = 5'd12, SH_C2 = 5'd13, SH_C4 = 5'd14, SH_F2 = 5'd15, SH_G0 = 5'd16, SH_G1 = 5'd17,
               SH_G2 = 5'd18;
    reg [4:0]  sh_st;
    reg [16:0] g_x2, g_s;                // crossfade: the triangle squared, smoothstep 3x^2 - 2x^3
    reg        sh_wt;                    // a multiplier wait cycle (L1, C1, C3, F1)
    reg [10:0] sh_w, t_d;
    reg [31:0] sh_p0, sh_p1;
    reg        s1, tsel;                 // shifter, tap (0 A, 1 B: phase + 1/2)
    reg [15:0] t_fr;
    reg signed [17:0] sa0, tA, tB, y0, y1, sh_lp, sh_hx, sh_h, sh_c;
    reg signed [29:0] sh_hy;             // 8 fraction bits
    assign sh_busy = sh_go || sh_st != SH_IDLE;
    wire [31:0] sp = s1 ? sh_p1 : sh_p0;
    wire [32:0] tu = 33'h100000000 - {1'b0, sp ^ {tsel, 31'd0}};   // 2^32 - tap phase
    wire [16:0] ga = sp[31] ? 17'h20000 - {sp[31:16], 1'b0} : {sp[31:16], 1'b0};  // A's triangle, Q16
    always @(posedge clk) begin
        shd_we <= 1'b0;
        if (rst) begin
            sh_st <= SH_IDLE;
            sh_wt <= 1'b0;
            sh_w  <= 11'd0;
            sh_p0 <= 32'd0;
            sh_p1 <= 32'd0;
            sh_lp <= 18'sd0;
            sh_hx <= 18'sd0;
            sh_hy <= 30'sd0;
            sh_f  <= 18'sd0;
        end else if (sh_wt)
            sh_wt <= 1'b0;
        else case (sh_st)
        SH_IDLE: if (sh_go) begin             // this output into the delay
            shd_we <= 1'b1;
            shd_wa <= sh_w;
            shd_wd <= sat18w(($signed({out[23], out}) + 25'sd32) >>> 6);
            s1    <= 1'b0;
            tsel  <= 1'b0;
            sh_st <= SH_G0;
        end
        SH_G0: begin                          // the shifter's crossfade gain: smoothstep(triangle)
            sm_a  <= $signed({1'b0, ga});
            sm_b  <= $signed({1'b0, ga});
            sh_wt <= 1'b1;
            sh_st <= SH_G1;
        end
        SH_G1: begin
            g_x2  <= sm_p[32:16];
            sm_a  <= $signed({1'b0, sm_p[32:16]});
            sm_b  <= $signed({1'b0, ga});
            sh_wt <= 1'b1;
            sh_st <= SH_G2;
        end
        SH_G2: begin
            g_s   <= 3 * g_x2 - 2 * sm_p[32:16];
            sh_st <= SH_T0;
        end
        SH_T0: begin                          // delay 2048 (1 - p): D samples, fraction Q16
            t_d    <= tu[31:21];
            t_fr   <= tu[20:5];
            shd_ra <= sh_w - tu[31:21];
            sh_st  <= SH_T1;
        end
        SH_T1: begin
            shd_ra <= sh_w - t_d - 11'd1;
            sh_st  <= SH_T2;
        end
        SH_T2: begin
            sa0    <= shd_q;
            sh_st <= SH_T3;
        end
        SH_T3: begin
            sm_a  <= sat18w($signed({{2{shd_q[17]}}, shd_q}) - $signed({{2{sa0[17]}}, sa0}));
            sm_b  <= $signed({2'b00, t_fr});
            sh_st <= SH_T4;
        end
        SH_T4: sh_st <= SH_T5;
        SH_T5: begin : t5
            reg signed [17:0] v;
            v = sa0 + sm_p[33:16];
            if (!tsel) begin
                tA    <= v;
                tsel  <= 1'b1;
                sh_st <= SH_T0;
            end else begin
                tB    <= v;
                sh_st <= SH_X0;
            end
        end
        SH_X0: begin                          // crossfade: B + (A - B) ga
            sm_a  <= sat18w($signed({{2{tA[17]}}, tA}) - $signed({{2{tB[17]}}, tB}));
            sm_b  <= $signed({1'b0, g_s});
            sh_st <= SH_X1;
        end
        SH_X1: sh_st <= SH_X2;
        SH_X2: begin : x2
            reg signed [17:0] v;
            v = tB + sm_p[33:16];
            if (!s1) begin
                y0 <= v;
                if (sh_dual) begin
                    s1    <= 1'b1;
                    tsel  <= 1'b0;
                    sh_st <= SH_G0;
                end else
                    sh_st <= SH_L0;
            end else begin
                y1    <= v;
                sh_st <= SH_L0;
            end
        end
        SH_L0: begin : l0                     // low-pass (~5 kHz); both phases move on
            reg signed [18:0] v;
            v = sh_dual ? ($signed({y0[17], y0}) + $signed({y1[17], y1})) >>> 1 : $signed({y0[17], y0});
            sm_a  <= sat18w($signed({v[18], v}) - $signed({{2{sh_lp[17]}}, sh_lp}));
            sm_b  <= 18'sd62889;
            sh_p0 <= sh_p0 + sh_inc0;
            sh_p1 <= sh_p1 + sh_inc1;
            sh_wt <= 1'b1;
            sh_st <= SH_L2;
        end
        SH_L2: begin : l2                     // high-pass (~240 Hz)
            reg signed [17:0] l;
            reg signed [18:0] d;
            l = sh_lp + sm_p[34:17];
            d = $signed({l[17], l}) - $signed({sh_hx[17], sh_hx});
            sh_lp <= l;
            sh_hx <= l;
            sh_hy <= sh_hy - (sh_hy >>> 5) + ($signed({{11{d[18]}}, d}) <<< 8);
            sh_st <= SH_C0;
        end
        SH_C0: begin : c0                     // soft clip x - x^3 / 4, flat from 1.155
            reg signed [17:0] h;
            h = (sh_hy >>> 8) > 30'sd131071 ? 18'sd131071 : (sh_hy >>> 8) < -30'sd131072 ? -18'sd131072 : sh_hy[25:8];
            sh_h <= h;
            if (h >= 18'sd75674 || h <= -18'sd75674) begin
                sm_a  <= h[17] ? -18'sd50449 : 18'sd50449;
                sm_b  <= $signed({1'b0, sh_fbg});
                sh_wt <= 1'b1;
                sh_st <= SH_F2;
            end else begin
                sm_a  <= h;
                sm_b  <= h;
                sh_wt <= 1'b1;
                sh_st <= SH_C2;
            end
        end
        SH_C2: begin                          // h^2, then h^3
            sm_a  <= sm_p[33:16];
            sm_b  <= sh_h;
            sh_wt <= 1'b1;
            sh_st <= SH_C4;
        end
        SH_C4: begin : c4
            reg signed [17:0] c3;
            c3 = sm_p[33:16];
            sm_a  <= sh_h - (c3 >>> 2);
            sm_b  <= $signed({1'b0, sh_fbg});
            sh_wt <= 1'b1;
            sh_st <= SH_F2;
        end
        SH_F2: begin                          // x the feedback gain (Q3.15)
            sh_f  <= sat18w(sm_p[34:15]);
            sh_w  <= sh_w + 1'b1;
            sh_st <= SH_IDLE;
        end
        default: sh_st <= SH_IDLE;
        endcase
    end
endmodule
