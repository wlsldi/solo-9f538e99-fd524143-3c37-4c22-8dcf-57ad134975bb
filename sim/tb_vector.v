//==============================================================================
// tb_vector.v -- generic cycle-vector testbench for arbiter.v used by the
// simulation API / differential runner (sim/run_api.py).
//
// It reads `scenario.mem` (32-bit hex words, format documented in
// sim/run_api.py) from the simulation working directory:
//   word 0      : magic 0x5AA50001
//   word 1      : N (input cycles, <= 512)
//   word 2      : B (total arrival-tagged beats)
//   words 3..3+N-1 : ctl[t] = {30'b0, m_ready[t], rst[t]}  (bit0 rst, bit1 ready)
//   then B records of 3 words:
//     rec0 = {4'b0, ch[3:0], 16'b0, cycle[9:0]}  (arrival cycle, 1-based)
//     rec1 = data[31:0]
//     rec2 = {30'b0, urg, tail}
//
// Timing convention (must match sim/golden_rtl.py):
//   * first posedge (cycle tag cyc=1) uses power-up inputs rst=1/ready=1;
//   * the negedge driver applies ctl row cyc-1 before posedge cyc+1;
//   * the reactive source driver runs at posedge and accounts handshakes with
//     the pre-edge s_ready, then presents the next arrival-eligible beat;
//   * events.txt logs TRUE egress/ingress handshakes at the posedge using
//     pre-edge values (the DUT drives outputs with NBA);
//   * trace.txt logs a stable negedge snapshot per cycle.
//==============================================================================
`timescale 1ns/1ps
module tb_vector;
    localparam integer DW = 32;
    localparam integer CH = 4;
    localparam integer MEM_W = 8192;
    localparam integer BMAX = 1024;

    reg clk = 1'b0;
    always #5 clk = ~clk;

    // DUT inputs
    reg               rst = 1'b1;
    reg               m_ready = 1'b1;
    reg  [CH*DW-1:0]  s_data = {CH*DW{1'b0}};
    reg  [CH-1:0]     s_valid = 4'b0000;
    reg  [CH-1:0]     s_tail  = 4'b0000;
    reg  [CH-1:0]     s_urg   = 4'b0000;

    // DUT outputs
    wire [CH-1:0]     s_ready;
    wire              m_valid, m_tail, m_urg;
    wire [DW-1:0]     m_data;
    wire [1:0]        m_ch;

    arbiter #(.DATA_W(DW), .CH_N(CH)) dut (
        .clk(clk), .rst(rst),
        .s_data(s_data), .s_valid(s_valid), .s_ready(s_ready),
        .s_tail(s_tail), .s_urg(s_urg),
        .m_valid(m_valid), .m_data(m_data), .m_tail(m_tail),
        .m_urg(m_urg), .m_ch(m_ch), .m_ready(m_ready)
    );

    // ---- scenario memory ----------------------------------------------------
    reg [31:0] mem [0:MEM_W-1];
    integer    N, B;
    integer    ctl_base, rec_base;

    // per-channel beat schedules
    integer    b_n   [0:CH-1];
    integer    b_cyc [0:CH-1][0:BMAX-1];
    reg [31:0] b_dat [0:CH-1][0:BMAX-1];
    reg        b_tail[0:CH-1][0:BMAX-1];
    reg        b_urg [0:CH-1][0:BMAX-1];
    integer    idx   [0:CH-1];
    integer    c, k, w;

    integer evf, inf, trf;

    initial begin
        for (c = 0; c < CH; c = c + 1) begin
            b_n[c] = 0; idx[c] = 0;
        end
        $readmemh("scenario.mem", mem);
        if (mem[0] !== 32'h5AA50001) begin
            $display("TBV_FATAL: bad scenario magic %h", mem[0]);
            $finish;
        end
        N = mem[1];
        B = mem[2];
        ctl_base = 3;
        rec_base = 3 + N;
        for (k = 0; k < B; k = k + 1) begin
            w = rec_base + 3*k;
            c = mem[w][27:24];
            if (c > 3) c = 3;
            b_cyc[c][b_n[c]]  = mem[w][9:0];
            b_dat[c][b_n[c]]  = mem[w+1];
            b_tail[c][b_n[c]] = mem[w+2][0];
            b_urg[c][b_n[c]]  = mem[w+2][1];
            b_n[c] = b_n[c] + 1;
        end
        evf = $fopen("events.txt", "w");
        inf = $fopen("in_events.txt", "w");
        trf = $fopen("trace.txt", "w");
        $display("TBV_LOADED N=%0d B=%0d counts=%0d%0d%0d%0d",
                 N, B, b_n[0], b_n[1], b_n[2], b_n[3]);
    end

    // ---- cycle tag counter (owned by source driver block below) -------------
    integer cyc = 0;

    // ---- rst / ready driver on negedge (row cyc-1) -------------------------
    always @(negedge clk) begin
        if (cyc >= 1 && cyc <= N) begin
            rst     = mem[ctl_base + (cyc-1)][0];
            m_ready = mem[ctl_base + (cyc-1)][1];
        end else if (cyc > N) begin
            rst     = 1'b0;
            m_ready = 1'b1;   // drain window: always ready
        end
    end

    // ---- reactive source driver at posedge ----------------------------------
    always @(posedge clk) begin
        cyc = cyc + 1;
        if (rst) begin
            s_valid <= 4'b0000;
            for (c = 0; c < CH; c = c + 1) idx[c] = 0;
        end else begin
            for (c = 0; c < CH; c = c + 1) begin
                if (s_ready[c] && s_valid[c])
                    idx[c] = idx[c] + 1;
                if (idx[c] < b_n[c] && b_cyc[c][idx[c]] <= cyc) begin
                    s_data[c*DW +: DW] <= b_dat[c][idx[c]];
                    s_tail[c]           <= b_tail[c][idx[c]];
                    s_urg[c]            <= b_urg[c][idx[c]];
                    s_valid[c]          <= 1'b1;
                end else begin
                    s_valid[c] <= 1'b0;
                end
            end
        end
    end

    // ---- true handshake event loggers (pre-edge values, active region) ------
    integer mc = 0;
    always @(posedge clk) begin
        mc = mc + 1;
        if (m_valid && m_ready) begin
            $fdisplay(evf, "%0d %0d %08X %0d %0d",
                      mc, m_ch, m_data, m_tail, m_urg);
        end
        for (c = 0; c < CH; c = c + 1) begin
            if (s_ready[c] && s_valid[c]) begin
                $fdisplay(inf, "%0d %0d %08X %0d %0d", mc, c,
                          s_data[c*DW +: DW], s_tail[c], s_urg[c]);
            end
        end
    end

    // ---- stable per-cycle snapshot at negedge -------------------------------
    always @(negedge clk) begin
        if (cyc >= 1 && trf != 0) begin
            $fdisplay(trf, "%0d %0d %08X %0d %0d %0d %04X %04X",
                      cyc, m_valid, m_data, m_tail, m_urg, m_ch,
                      s_ready, s_valid);
        end
    end

    // ---- run duration: N input cycles + drain margin ------------------------
    initial begin
        wait (mem[0] === 32'h5AA50001);
        repeat (N + 120) @(posedge clk);
        $fclose(evf); $fclose(inf); $fclose(trf);
        $display("TBV_DONE");
        $finish;
    end

    initial begin
        #((N + 200) * 10 + 5000);
        $display("TBV_TIMEOUT");
        $finish;
    end
endmodule
