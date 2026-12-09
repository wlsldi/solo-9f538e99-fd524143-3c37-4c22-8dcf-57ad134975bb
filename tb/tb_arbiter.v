//==============================================================================
// tb_arbiter.v -- short directed self-checking testbench for arbiter.v
//
// Covers:
//   T1 reset clears state/buffers and no valid output after reset
//   T2 four channels simultaneously arrive with 4-beat normal packets,
//      continuous ready: RR order 0->1->2->3, 1 beat/cycle inside packet,
//      all four finished within 24 cycles of arrival
//   T3 same with all packets urgent (cap does not block when no normal waits)
//   T4 arbitrary lengths / backpressure stall pattern: order + per-packet
//      payload integrity (no loss/dup/cross-channel/reorder)
//   T5 urgent priority + two-urgent fairness cap + per-class RR continuity
//
// Payload encoding per beat: {8'hA5, ch[7:0], pid[7:0], bidx[7:0]}
//==============================================================================
`timescale 1ns/1ps
module tb_arbiter;

    localparam integer DW = 32;
    localparam integer CH = 4;
    localparam integer QD = 64;
    localparam integer MO = 1024;

    reg               clk = 1'b0;
    reg               rst = 1'b1;
    always #5 clk = ~clk;                 // 10 ns period

    // DUT interface
    reg  [CH*DW-1:0] s_data = {CH*DW{1'b0}};
    reg  [CH-1:0]    s_valid = 4'b0000;
    wire [CH-1:0]    s_ready;
    reg  [CH-1:0]    s_tail = 4'b0000;
    reg  [CH-1:0]    s_urg  = 4'b0000;

    wire             m_valid;
    wire [DW-1:0]    m_data;
    wire             m_tail;
    wire             m_urg;
    wire [1:0]       m_ch;
    reg              m_ready = 1'b1;

    arbiter #(.DATA_W(DW), .CH_N(CH)) dut (
        .clk(clk), .rst(rst),
        .s_data(s_data), .s_valid(s_valid), .s_ready(s_ready),
        .s_tail(s_tail), .s_urg(s_urg),
        .m_valid(m_valid), .m_data(m_data), .m_tail(m_tail),
        .m_urg(m_urg), .m_ch(m_ch), .m_ready(m_ready)
    );

    integer cyc = 0;
    always @(posedge clk) cyc = cyc + 1;

    integer errors = 0;
    integer phase  = 0;

    //--------------------------------------------------------------------------
    // Per-channel source beat queues (source model: present head, hold until
    // s_ready handshake, then advance).
    //--------------------------------------------------------------------------
    reg [31:0] q_data [0:CH-1][0:QD-1];
    reg        q_tail[0:CH-1][0:QD-1];
    reg        q_urg [0:CH-1][0:QD-1];
    integer    q_head [0:CH-1];
    integer    q_wr   [0:CH-1];
    integer    q_cnt  [0:CH-1];
    integer    c;
    initial begin
        for (c = 0; c < CH; c = c + 1) begin
            q_head[c] = 0; q_wr[c] = 0; q_cnt[c] = 0;
        end
    end

    task inject;
        input [1:0] ch;
        input [7:0] len;
        input       urg;
        input [7:0] pid;
        integer     b;
        integer     idx;
        begin
            for (b = 0; b < len; b = b + 1) begin
                idx = q_wr[ch];
                q_data[ch][idx] = {8'hA5, {6'b0, ch}, pid, b[7:0]};
                q_tail[ch][idx] = (b == len-1);
                q_urg[ch][idx]  = urg;
                q_wr[ch] = q_wr[ch] + 1;
                q_cnt[ch] = q_cnt[ch] + 1;
            end
        end
    endtask

    task clear_queues;
        integer k;
        begin
            for (k = 0; k < CH; k = k + 1) begin
                q_head[k] = 0; q_wr[k] = 0; q_cnt[k] = 0;
            end
            s_valid = 4'b0000; s_tail = 4'b0000; s_urg = 4'b0000;
            s_data  = {CH*DW{1'b0}};
        end
    endtask

    // Source driver: synchronous, updates presentation at posedge via NBA and
    // accounts the handshake on the same edge using the pre-edge interface
    // values (which is exactly what the DUT samples at this clock edge).
    always @(posedge clk) begin
        if (rst) begin
            s_valid <= 4'b0000;
        end else begin
            for (c = 0; c < CH; c = c + 1) begin
                // Account for the beat currently presented if it handshakes now.
                if (s_ready[c] && s_valid[c]) begin
                    q_head[c] = q_head[c] + 1;
                    q_cnt[c]  = q_cnt[c] - 1;
                end
                // Present the queue head (holds the same beat when no handshake).
                if (q_cnt[c] > 0) begin
                    s_data[c*DW +: DW] <= q_data[c][q_head[c]];
                    s_tail[c]           <= q_tail[c][q_head[c]];
                    s_urg[c]            <= q_urg[c][q_head[c]];
                    s_valid[c]          <= 1'b1;
                end else begin
                    s_valid[c] <= 1'b0;
                end
            end
        end
    end

    //--------------------------------------------------------------------------
    // Downstream ready patterns (driven on negedge).
    // rdy_mode: 0 = always ready; 1 = periodic stalls; 2 = LFSR-ish pattern
    //--------------------------------------------------------------------------
    reg [1:0] rdy_mode = 2'd0;
    reg [7:0] lfsr = 8'hA5;
    always @(negedge clk) begin
        if (rdy_mode == 2'd0)
            m_ready <= 1'b1;
        else if (rdy_mode == 2'd1)
            m_ready <= ((cyc % 7) < 5);          // 5 ready / 2 stall per 7
        else begin
            lfsr <= {lfsr[6:0], lfsr[7] ^ lfsr[5] ^ lfsr[4] ^ lfsr[3]};
            m_ready <= lfsr[0];
        end
    end

    //--------------------------------------------------------------------------
    // Output monitor: record every egress handshake beat.
    //--------------------------------------------------------------------------
    integer    mo_n;
    integer    mo_cyc [0:MO-1];
    reg [31:0] mo_data[0:MO-1];
    reg        mo_tail[0:MO-1];
    reg        mo_urg [0:MO-1];
    reg [1:0]  mo_ch  [0:MO-1];
    initial mo_n = 0;

    always @(posedge clk) begin
        #1;
        if (m_valid && m_ready) begin
            if (mo_n < MO) begin
                mo_cyc[mo_n]  = cyc;
                mo_data[mo_n] = m_data;
                mo_tail[mo_n] = m_tail;
                mo_urg[mo_n]  = m_urg;
                mo_ch[mo_n]   = m_ch;
                mo_n = mo_n + 1;
            end else begin
                $display("TB_ERROR: monitor overflow"); errors = errors + 1;
            end
        end
    end

    // Wait until all source queues drained and egress idle for 2 cycles.
    task wait_drain;
        integer guard;
        begin
            guard = 0;
            while ((q_cnt[0] + q_cnt[1] + q_cnt[2] + q_cnt[3] != 0) ||
                   (m_valid !== 1'b0) || (s_valid !== 4'b0000)) begin
                @(posedge clk);
                guard = guard + 1;
                if (guard > 2000) begin
                    $display("TB_ERROR: wait_drain timeout phase %0d", phase);
                    errors = errors + 1;
                    disable wait_drain;
                end
            end
            repeat (3) @(posedge clk);
        end
    endtask

    //--------------------------------------------------------------------------
    // Check recorded output for one phase.
    // Expected packet order encoded as strings via parallel arrays:
    //   exp_ch[e], exp_urg[e], exp_pid[e], exp_len[e]
    // Also verifies per-beat tags, contiguity (inside packet 1 beat/cycle when
    // ready always), and returns last-tail cycle through last_end.
    //--------------------------------------------------------------------------
    task check_phase;
        input integer        exp_n;
        input integer        t_arrive;
        input integer        contig;   // 1: assert adjacent beats consecutive
        output integer       last_end;
        integer i, p;
        integer start_i, beat_cnt;
        reg [1:0]  got_ch;
        reg        got_urg;
        reg [7:0]  got_pid;
        reg [7:0]  got_bidx;
        integer    pkt_end_cyc;
        reg        pkt_done;
        begin
            last_end = -1;
            i = 0; p = 0;
            while (i < mo_n) begin
                start_i = i;
                beat_cnt = 0;
                got_ch  = mo_ch[i];
                got_urg = mo_urg[i];
                got_pid = mo_data[i][15:8];
                // walk one packet up to and including its tail
                pkt_done = 1'b0;
                while ((i < mo_n) && !pkt_done) begin
                    // tag integrity on every beat
                    if (mo_data[i][31:24] !== 8'hA5) begin
                        $display("TB_ERROR: bad magic at out beat %0d", i); errors=errors+1;
                    end
                    if (mo_ch[i] !== mo_data[i][23:16]) begin
                        $display("TB_ERROR: ch field mismatch beat %0d out_ch=%0d tag_ch=%0d",
                                 i, mo_ch[i], mo_data[i][23:16]); errors=errors+1;
                    end
                    got_bidx = mo_data[i][7:0];
                    if (got_bidx !== beat_cnt[7:0]) begin
                        $display("TB_ERROR: beat order broken pkt#%0d beat %0d got idx %0d",
                                 p, beat_cnt, got_bidx); errors=errors+1;
                    end
                    if (mo_urg[i] !== got_urg) begin
                        $display("TB_ERROR: urgent bit not constant in pkt#%0d", p); errors=errors+1;
                    end
                    if (mo_data[i][15:8] !== got_pid) begin
                        $display("TB_ERROR: pid changed inside pkt#%0d", p); errors=errors+1;
                    end
                    if (contig &&
                        mo_cyc[i] - (i == start_i ? mo_cyc[i] : mo_cyc[i-1]) > 1) begin
                        // with continuous ready adjacent beats of a packet must
                        // appear on consecutive cycles (first beat of packet is
                        // excluded by the start_i self-compare)
                        $display("TB_ERROR: beat gap under continuous ready at out %0d cyc %0d",
                                 i, mo_cyc[i]); errors=errors+1;
                    end
                    beat_cnt = beat_cnt + 1;
                    if (mo_tail[i] === 1'b1) begin
                        pkt_end_cyc = mo_cyc[i];
                        pkt_done = 1'b1;
                    end
                    i = i + 1;
                end
                // compare against expected packet p
                if (p >= exp_n) begin
                    $display("TB_ERROR: extra output packet #%0d ch=%0d pid=%0d",
                             p, got_ch, got_pid); errors=errors+1;
                end else begin
                    if (got_ch !== e_ch[p]) begin
                        $display("TB_ERROR: order pkt#%0d expected ch%0d got ch%0d",
                                 p, e_ch[p], got_ch); errors=errors+1;
                    end
                    if (got_urg !== e_urg[p]) begin
                        $display("TB_ERROR: pkt#%0d expected urg%0d got urg%0d",
                                 p, e_urg[p], got_urg); errors=errors+1;
                    end
                    if (got_pid !== e_pid[p]) begin
                        $display("TB_ERROR: pkt#%0d expected pid=%0d got=%0d",
                                 p, e_pid[p], got_pid); errors=errors+1;
                    end
                    if (beat_cnt !== e_len[p]) begin
                        $display("TB_ERROR: pkt#%0d len expected %0d got %0d",
                                 p, e_len[p], beat_cnt); errors=errors+1;
                    end
                    // tail must be exactly on the last counted beat (checked by walk)
                    if (pkt_end_cyc > last_end) last_end = pkt_end_cyc;
                    if (t_arrive >= 0 && (pkt_end_cyc - t_arrive) > 24) begin
                        $display("TB_ERROR: deadline miss pkt#%0d end=%0d arr=%0d span=%0d",
                                 p, pkt_end_cyc, t_arrive, pkt_end_cyc-t_arrive);
                        errors = errors + 1;
                    end
                    $display("  PKT[%0d] ch=%0d urg=%0d pid=%0d len=%0d end_cyc=%0d",
                             p, got_ch, got_urg, got_pid, beat_cnt, pkt_end_cyc);
                end
                p = p + 1;
            end
            if (p !== exp_n) begin
                $display("TB_ERROR: packet count expected %0d got %0d", exp_n, p);
                errors = errors + 1;
            end
        end
    endtask

    // expected arrays (module-level for task arguments)
    reg [1:0]  e_ch  [0:31];
    reg        e_urg [0:31];
    reg [7:0]  e_pid [0:31];
    reg [7:0]  e_len [0:31];
    integer    last_end;
    integer    t_arr;
    integer    k;

    //--------------------------------------------------------------------------
    // Test sequence
    //--------------------------------------------------------------------------
    initial begin
        $dumpfile("/tmp/gsb/build/tb_arbiter.vcd");
        $dumpvars(0, tb_arbiter);

        // ---- T1: reset behaviour -------------------------------------------
        rst = 1'b1; rdy_mode = 2'd0; m_ready = 1'b1;
        clear_queues(); mo_n = 0;
        repeat (4) @(posedge clk);
        @(negedge clk);
        if (m_valid !== 1'b0 || s_ready !== 4'b0000) begin
            $display("TB_ERROR T1: outputs not cleared after reset m_valid=%b s_ready=%b",
                     m_valid, s_ready); errors = errors + 1;
        end
        rst = 1'b0;
        repeat (2) @(posedge clk);
        if (m_valid !== 1'b0) begin
            $display("TB_ERROR T1: m_valid asserted in first cycles after reset"); errors=errors+1;
        end
        $display("T1 reset check done (cyc=%0d)", cyc);

        // ---- T2: four x 4-beat normal, simultaneous, ready always ----------
        phase = 2;
        // fresh reset to put RR pointers at 0
        rst = 1'b1; repeat(3) @(posedge clk); rst = 1'b0; repeat(2) @(posedge clk);
        clear_queues(); mo_n = 0; rdy_mode = 2'd0;
        @(posedge clk); t_arr = cyc;           // arrival cycle tag
        inject(2'd0, 8'd4, 1'b0, 8'd10);
        inject(2'd1, 8'd4, 1'b0, 8'd11);
        inject(2'd2, 8'd4, 1'b0, 8'd12);
        inject(2'd3, 8'd4, 1'b0, 8'd13);
        wait_drain();
        e_ch[0]=0; e_ch[1]=1; e_ch[2]=2; e_ch[3]=3;
        e_urg[0]=0; e_urg[1]=0; e_urg[2]=0; e_urg[3]=0;
        e_pid[0]=10; e_pid[1]=11; e_pid[2]=12; e_pid[3]=13;
        e_len[0]=4; e_len[1]=4; e_len[2]=4; e_len[3]=4;
        check_phase(4, t_arr, 1, last_end);
        $display("T2 deadline span from arrival %0d -> last end %0d = %0d cycles (limit 24)",
                 t_arr, last_end, last_end - t_arr);

        // ---- T3: four x 4-beat ALL urgent, simultaneous --------------------
        phase = 3;
        rst = 1'b1; repeat(3) @(posedge clk); rst = 1'b0; repeat(2) @(posedge clk);
        clear_queues(); mo_n = 0; rdy_mode = 2'd0;
        @(posedge clk); t_arr = cyc;
        inject(2'd0, 8'd4, 1'b1, 8'd20);
        inject(2'd1, 8'd4, 1'b1, 8'd21);
        inject(2'd2, 8'd4, 1'b1, 8'd22);
        inject(2'd3, 8'd4, 1'b1, 8'd23);
        wait_drain();
        e_ch[0]=0; e_ch[1]=1; e_ch[2]=2; e_ch[3]=3;
        e_urg[0]=1; e_urg[1]=1; e_urg[2]=1; e_urg[3]=1;
        e_pid[0]=20; e_pid[1]=21; e_pid[2]=22; e_pid[3]=23;
        e_len[0]=4; e_len[1]=4; e_len[2]=4; e_len[3]=4;
        check_phase(4, t_arr, 1, last_end);
        $display("T3 all-urgent span = %0d cycles", last_end - t_arr);

        // ---- T4: mixed lengths + periodic backpressure -----------------------
        phase = 4;
        rst = 1'b1; repeat(3) @(posedge clk); rst = 1'b0; repeat(2) @(posedge clk);
        clear_queues(); mo_n = 0; rdy_mode = 2'd1;
        @(posedge clk);
        // RR from 0, all normal here: order must be 0(len1),1(len4),2(len2),3(len3)
        inject(2'd0, 8'd1, 1'b0, 8'd30);
        inject(2'd1, 8'd4, 1'b0, 8'd31);
        inject(2'd2, 8'd2, 1'b0, 8'd32);
        inject(2'd3, 8'd3, 1'b0, 8'd33);
        wait_drain();
        rdy_mode = 2'd0; repeat(5) @(posedge clk);
        e_ch[0]=0; e_ch[1]=1; e_ch[2]=2; e_ch[3]=3;
        e_urg[0]=0; e_urg[1]=0; e_urg[2]=0; e_urg[3]=0;
        e_pid[0]=30; e_pid[1]=31; e_pid[2]=32; e_pid[3]=33;
        e_len[0]=1; e_len[1]=4; e_len[2]=2; e_len[3]=3;
        check_phase(4, -1, 0, last_end);
        $display("T4 backpressure mixed-length check done");

        // ---- T5: urgent priority + 2-urgent cap + RR continuity ------------
        phase = 5;
        rst = 1'b1; repeat(3) @(posedge clk); rst = 1'b0; repeat(2) @(posedge clk);
        clear_queues(); mo_n = 0; rdy_mode = 2'd0;
        @(posedge clk);
        // Wave 1: U on ch0,ch1 ; normal on ch2,ch3 (all simultaneous)
        inject(2'd0, 8'd1, 1'b1, 8'd40);  // U0
        inject(2'd1, 8'd1, 1'b1, 8'd41);  // U1
        inject(2'd2, 8'd1, 1'b0, 8'd42);  // N2
        inject(2'd3, 8'd1, 1'b0, 8'd43);  // N3
        wait_drain();
        // Wave 2: after wave1, urgent ptr=2, normal ptr=0 (advanced by forced N ch2)
        // Arrive: urgent ch3 only ; normal ch0 and ch1.
        inject(2'd3, 8'd2, 1'b1, 8'd44);  // U3 (urg RR from ptr2 -> ch3)
        inject(2'd0, 8'd1, 1'b0, 8'd45);  // N0
        inject(2'd1, 8'd1, 1'b0, 8'd46);  // N1
        wait_drain();
        // Wave 3: two more urgents then a normal, to re-check cap after reset
        inject(2'd0, 8'd1, 1'b1, 8'd47);  // U0
        inject(2'd1, 8'd1, 1'b1, 8'd48);  // U1
        inject(2'd2, 8'd1, 1'b0, 8'd49);  // N2
        wait_drain();

        // Expected full order across the three waves:
        //  wave1: U0(ch0) U1(ch1) -> cap -> N2(ch2) -> N3(ch3)
        //  wave2: streak reset by N2/N3 normals; urgent has U3 -> U3(ch3)
        //         then normals RR from nptr=3 (N3 advanced 3->0 at wave1? check):
        //         wave1 forced normal picked ch2 with n_ptr=0 -> n_ptr<=3;
        //         then N3 picked via n_ptr=3 -> n_ptr<=0.
        //         wave2 normals ch0,ch1 waiting; nptr=0 -> ch0 then ch1.
        //  wave3: urgent ptr after U3: u_ptr was 2 after U1 (ch1+1=2); U3 pick
        //         scans from 2 -> ch3, u_ptr<=0. Wave3 U ch0,ch1 from uptr=0:
        //         U0 then U1; streak=2 -> N2 forced (nptr after wave2: N0 picked
        //         from 0 ->1; N1 from 1 ->2; so nptr=2 -> ch2).
        e_ch[0]=0;  e_urg[0]=1; e_pid[0]=40; e_len[0]=1;
        e_ch[1]=1;  e_urg[1]=1; e_pid[1]=41; e_len[1]=1;
        e_ch[2]=2;  e_urg[2]=0; e_pid[2]=42; e_len[2]=1;
        e_ch[3]=3;  e_urg[3]=0; e_pid[3]=43; e_len[3]=1;
        e_ch[4]=3;  e_urg[4]=1; e_pid[4]=44; e_len[4]=2;
        e_ch[5]=0;  e_urg[5]=0; e_pid[5]=45; e_len[5]=1;
        e_ch[6]=1;  e_urg[6]=0; e_pid[6]=46; e_len[6]=1;
        e_ch[7]=0;  e_urg[7]=1; e_pid[7]=47; e_len[7]=1;
        e_ch[8]=1;  e_urg[8]=1; e_pid[8]=48; e_len[8]=1;
        e_ch[9]=2;  e_urg[9]=0; e_pid[9]=49; e_len[9]=1;
        check_phase(10, -1, 0, last_end);
        $display("T5 arbitration-policy check done");

        // ---- summary --------------------------------------------------------
        repeat (10) @(posedge clk);
        if (errors == 0)
            $display("TB_PASS: all directed checks passed");
        else
            $display("TB_FAIL: %0d error(s)", errors);
        $finish;
    end

    // Global timeout watchdog
    initial begin
        #200000;
        $display("TB_ERROR: global timeout");
        $finish;
    end

endmodule
