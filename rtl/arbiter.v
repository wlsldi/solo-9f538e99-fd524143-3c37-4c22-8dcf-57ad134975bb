//==============================================================================
`timescale 1ns/1ps
// arbiter.v
// 4-channel (0..3) 32-bit short-packet merge arbiter for the acquisition board.
//
//  - Single clock (clk), synchronous active-high reset (rst).
//  - Four source channels, each a beat-valid stream with per-beat payload,
//    packet-tail marker (s_tail) and a packet-constant urgent bit (s_urg).
//    A source presents a beat as soon as it has one and holds it stable until
//    its channel ready (s_ready) handshakes (valid && ready).
//  - Merged upstream line: m_valid/m_ready handshake, registered payload with
//    packet tail, urgent attribute and 2-bit channel number.
//  - Packet length is 1..4 beats; arbitration / preemption granularity is the
//    packet boundary (an urgent packet jumps the queue only between packets,
//    never inside one).
//  - Two traffic classes (urgent / normal), each with its own round-robin
//    pointer that starts at channel 0 and advances 0->1->2->3.
//  - At a packet boundary urgent has priority; after TWO consecutively sent
//    urgent packets, if any normal packet is waiting, one normal packet is
//    served first (urgent streak saturates at 2 and resets on a normal send).
//  - Backpressure safe: a 2-word skid buffer between the (registered) ingress
//    ready side and the registered egress side preserves in-packet order;
//    no beat is lost, duplicated or routed to another channel.
//  - Every module output is driven directly by a flip-flop (all *_ready /
//    m_* are `reg` updated in the clocked block).  The design is fully
//    synchronous and contains no combinational feedback and no latches.
//
//  Flip-flop budget: well under 240 bits (output beat 37 + skid beat 37 +
//  occupancy/counters/arbitration state ~20 + registered s_ready 4).
//==============================================================================
module arbiter #(
    parameter integer DATA_W = 32,   // beat payload width
    parameter integer CH_N   = 4      // number of source channels
) (
    input  wire               clk,
    input  wire               rst,       // synchronous, active high

    //---- ingress: four channels packed into flat vectors --------------------
    // Channel i payload occupies s_data[i*DATA_W +: DATA_W].
    input  wire [CH_N*DATA_W-1:0] s_data,
    input  wire [CH_N-1:0]        s_valid, // beat present (held to handshake)
    output reg  [CH_N-1:0]        s_ready, // per-channel beat accept (FF out)
    input  wire [CH_N-1:0]        s_tail,  // 1 on the last beat of a packet
    input  wire [CH_N-1:0]        s_urg,   // constant urgent bit of the packet

    //---- merged upstream line -------------------------------------------------
    output reg                    m_valid,
    output reg  [DATA_W-1:0]      m_data,
    output reg                    m_tail,
    output reg                    m_urg,
    output reg  [1:0]             m_ch,      // source channel number 0..3
    input  wire                   m_ready    // downstream backpressure
);

    //--------------------------------------------------------------------------
    // Round-robin pick: scan req from ptr in order ptr, ptr+1, ... wrap.
    // Returns the first requesting channel; defaults to ptr when req is empty
    // (caller only invokes it with a non-empty request).
    //--------------------------------------------------------------------------
    function [1:0] rr_pick;
        input [1:0] ptr;
        input [3:0] req;
        integer     k;
        reg         found;
        begin
            rr_pick = ptr[1:0];
            found   = 1'b0;
            for (k = 0; k < 4; k = k + 1) begin
                if ((!found) && req[(ptr + k[1:0]) & 2'b11]) begin
                    rr_pick = (ptr + k[1:0]) & 2'b11;
                    found   = 1'b1;
                end
            end
        end
    endfunction

    //--------------------------------------------------------------------------
    // Skid buffer: head word is the registered egress (m_*); one backup word
    // absorbs the registered ingress-ready timing under backpressure.
    //--------------------------------------------------------------------------
    reg               b_valid;
    reg [DATA_W-1:0]  b_data;
    reg               b_tail;
    reg               b_urg;
    reg [1:0]         b_ch;

    reg [1:0]         cnt;        // buffered beats, 0..2

    //--------------------------------------------------------------------------
    // Packet / arbitration state
    //--------------------------------------------------------------------------
    reg [1:0]         g_ch;        // channel whose packet is being streamed
    reg               active;     // a granted packet is in flight
    reg               tail_ing;  // tail beat of current packet accepted at ingress

    reg [1:0]         u_ptr;      // urgent-class RR pointer (reset 0)
    reg [1:0]         n_ptr;      // normal-class RR pointer (reset 0)
    reg [1:0]         u_streak;  // consecutive urgent grants, saturated at 2

    //--------------------------------------------------------------------------
    // Combinational arbitration request sets (a held first beat = waiting pkt)
    //--------------------------------------------------------------------------
    wire [3:0] wait_u = s_valid & s_urg;
    wire [3:0] wait_n = s_valid & ~s_urg;
    wire       has_u  = |wait_u;
    wire       has_n  = |wait_n;

    // The tail beat is on the egress register and is being handed downstream.
    wire       tail_out_hs = m_valid & m_ready & m_tail;

    // One packet-boundary decision is made either while idle or on the cycle
    // the current packet's tail completes its downstream handshake.
    reg               do_sel;
    reg [1:0]         sel;
    reg               sel_urg;
    always @* begin
        do_sel  = 1'b0;
        sel     = g_ch;
        sel_urg = 1'b0;
        if (!active) begin
            if (has_u || has_n) begin
                if ((u_streak >= 2'd2) && has_n) begin
                    // Fairness cap: two urgents in a row -> one normal first.
                    sel     = rr_pick(n_ptr, wait_n);
                    sel_urg = 1'b0;
                end else if (has_u) begin
                    sel     = rr_pick(u_ptr, wait_u);
                    sel_urg = 1'b1;
                end else begin
                    sel     = rr_pick(n_ptr, wait_n);
                    sel_urg = 1'b0;
                end
                do_sel = 1'b1;
            end
        end else if (tail_out_hs) begin
            if (has_u || has_n) begin
                if ((u_streak >= 2'd2) && has_n) begin
                    sel     = rr_pick(n_ptr, wait_n);
                    sel_urg = 1'b0;
                end else if (has_u) begin
                    sel     = rr_pick(u_ptr, wait_u);
                    sel_urg = 1'b1;
                end else begin
                    sel     = rr_pick(n_ptr, wait_n);
                    sel_urg = 1'b0;
                end
                do_sel = 1'b1;
            end
        end
    end

    //--------------------------------------------------------------------------
    // Ingress handshake events.  s_ready is a FF output; only the granted
    // channel's bit is ever asserted.
    //--------------------------------------------------------------------------
    wire        push      = |(s_ready & s_valid);
    wire [1:0]  push_ch   = g_ch;
    wire [DATA_W-1:0] push_data = s_data[push_ch*DATA_W +: DATA_W];
    wire        push_tail = s_tail[push_ch];
    wire        push_urg  = s_urg[push_ch];

    wire        pop       = m_valid & m_ready;

    // Occupancy after this edge's push/pop (used to grow the registered ready).
    reg [1:0]   cnt_after;
    always @* begin
        cnt_after = cnt;
        if (push && !pop)      cnt_after = cnt + 2'd1;
        else if (!push && pop) cnt_after = cnt - 2'd1;
        // push && pop or neither -> unchanged
    end

    //--------------------------------------------------------------------------
    // Sequential core: reset, skid update, registered ingress ready and the
    // packet arbitration FSM.  Every output here is a flip-flop.
    //--------------------------------------------------------------------------
    always @(posedge clk) begin
        if (rst) begin
            m_valid   <= 1'b0;
            m_data    <= {DATA_W{1'b0}};
            m_tail    <= 1'b0;
            m_urg     <= 1'b0;
            m_ch      <= 2'd0;

            b_valid   <= 1'b0;
            b_data    <= {DATA_W{1'b0}};
            b_tail    <= 1'b0;
            b_urg     <= 1'b0;
            b_ch      <= 2'd0;

            cnt       <= 2'd0;
            g_ch      <= 2'd0;
            active    <= 1'b0;
            tail_ing  <= 1'b0;
            u_ptr     <= 2'd0;
            n_ptr     <= 2'd0;
            u_streak  <= 2'd0;
            s_ready   <= 4'b0000;
        end else begin
            //------------------------------------------------------------------
            // Skid buffer update (strict FIFO, head = m_*, backup = b_*).
            // Event combinations handled explicitly:
            //   pop only / push only / pop+push with occupancy 1 or 2.
            //------------------------------------------------------------------
            if (pop && push) begin
                if (b_valid) begin
                    // Occupancy was 2: [H, B]; H leaves, P enters -> [B, P].
                    m_valid <= 1'b1;
                    m_data  <= b_data;
                    m_tail  <= b_tail;
                    m_urg   <= b_urg;
                    m_ch    <= b_ch;
                    b_valid <= 1'b1;
                    b_data  <= push_data;
                    b_tail  <= push_tail;
                    b_urg   <= push_urg;
                    b_ch    <= push_ch;
                end else begin
                    // Occupancy was 1: [H]; H leaves, P enters -> [P].
                    m_valid <= 1'b1;
                    m_data  <= push_data;
                    m_tail  <= push_tail;
                    m_urg   <= push_urg;
                    m_ch    <= push_ch;
                    b_valid <= 1'b0;
                end
            end else if (pop) begin
                if (b_valid) begin
                    // [H, B] -> [B].
                    m_valid <= 1'b1;
                    m_data  <= b_data;
                    m_tail  <= b_tail;
                    m_urg   <= b_urg;
                    m_ch    <= b_ch;
                    b_valid <= 1'b0;
                end else begin
                    // [H] -> empty.
                    m_valid <= 1'b0;
                end
            end else if (push) begin
                if (!m_valid) begin
                    // empty -> [P] in head.
                    m_valid <= 1'b1;
                    m_data  <= push_data;
                    m_tail  <= push_tail;
                    m_urg   <= push_urg;
                    m_ch    <= push_ch;
                end else begin
                    // head occupied, no pop -> P into backup.
                    b_valid <= 1'b1;
                    b_data  <= push_data;
                    b_tail  <= push_tail;
                    b_urg   <= push_urg;
                    b_ch    <= push_ch;
                end
            end
            // else: no event -> all skid registers hold.

            // Occupancy counter.
            if (push && !pop)      cnt <= cnt + 2'd1;
            else if (!push && pop) cnt <= cnt - 2'd1;

            //------------------------------------------------------------------
            // Packet arbitration FSM and registered ingress ready.
            //------------------------------------------------------------------
            if (do_sel) begin
                // New packet grant at a boundary (or wake from idle).
                active   <= 1'b1;
                g_ch     <= sel;
                tail_ing <= 1'b0;
                s_ready  <= (4'b0001 << sel); // present ready next cycle

                if (sel_urg) begin
                    u_ptr    <= sel + 2'd1;
                    u_streak <= (u_streak >= 2'd2) ? 2'd2 : (u_streak + 2'd1);
                end else begin
                    n_ptr    <= sel + 2'd1;
                    u_streak <= 2'd0;
                end
            end else if (active && tail_out_hs) begin
                // Current packet completed and nobody is waiting: go idle.
                active  <= 1'b0;
                s_ready <= 4'b0000;
            end else if (active) begin
                // Streaming the granted packet's beats.
                if (push && push_tail) begin
                    // Last ingress beat of this packet accepted: stop feeding.
                    tail_ing <= 1'b1;
                    s_ready[g_ch] <= 1'b0;
                end else if (!tail_ing) begin
                    // Conservative registered-ready rule: assert only when the
                    // skid will have a free slot after this edge, so the ready
                    // presented next cycle can never overflow the 2-word skid
                    // even if downstream deasserts ready for a whole cycle.
                    if (cnt_after <= 2'd1)
                        s_ready[g_ch] <= 1'b1;
                    else
                        s_ready[g_ch] <= 1'b0;
                end else begin
                    s_ready[g_ch] <= 1'b0;
                end
            end else begin
                // Idle with no selection this cycle.
                s_ready <= 4'b0000;
            end
        end
    end

endmodule
