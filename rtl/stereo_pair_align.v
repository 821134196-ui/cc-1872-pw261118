// -----------------------------------------------------------------------------
// stereo_pair_align
//
// Re-frames two independent mono sample streams (left/right) by integer sample
// number.  A frame is emitted only when both sides present the same id; a
// sample is never paired with a sample of a different id.
//
// Each channel has a small elastic holding buffer (DEPTH samples).  The input
// side has no ready/back-pressure: every valid sample is accepted.  Bounded
// storage is maintained by discarding the oldest sample of a channel when its
// holding buffer overflows, and by discarding a head sample whose id is below
// the other channel's head id (it can never be matched by a monotonic stream).
// Both cases are counted as orphans.
//
// A matched pair is presented on a one-cycle strobe.  The pair is always
// removed from the holding buffers even if the downstream frame store is full;
// the frame store is responsible for dropping the whole frame and counting it.
// -----------------------------------------------------------------------------
`timescale 1ns/1ps
`default_nettype none

module stereo_pair_align #(
    parameter integer DATA_W = 16,
    parameter integer ID_W   = 16,
    parameter integer DEPTH  = 4
) (
    input  wire                    clk,
    input  wire                    rst_n,

    input  wire                    l_valid,
    input  wire [ID_W-1:0]         l_id,
    input  wire signed [DATA_W-1:0] l_data,
    input  wire                    l_silence,

    input  wire                    r_valid,
    input  wire [ID_W-1:0]         r_id,
    input  wire signed [DATA_W-1:0] r_data,
    input  wire                    r_silence,

    output reg                     pair_valid,
    output reg  [ID_W-1:0]         pair_l_id,
    output reg  [ID_W-1:0]         pair_r_id,
    output reg  signed [DATA_W-1:0] pair_l_data,
    output reg  signed [DATA_W-1:0] pair_r_data,
    output reg                     pair_l_silence,
    output reg                     pair_r_silence,
    output reg  [1:0]              pair_tag,

    output reg  [31:0]             stat_pairs,
    output reg  [31:0]             stat_orphan_l,
    output reg  [31:0]             stat_orphan_r
);

    localparam integer PTR_W   = (DEPTH <= 1) ? 1 : $clog2(DEPTH);
    localparam integer CNT_W   = $clog2(DEPTH + 1);
    localparam [1:0]   TAG_NORMAL  = 2'd0;
    localparam [1:0]   TAG_ZERO    = 2'd1;
    localparam [1:0]   TAG_SILENCE = 2'd2;

    // -------------------------------------------------------------------------
    // Left holding buffer
    // -------------------------------------------------------------------------
    reg [ID_W-1:0]          l_id_mem  [0:DEPTH-1];
    reg signed [DATA_W-1:0] l_dat_mem [0:DEPTH-1];
    reg                     l_sil_mem [0:DEPTH-1];
    reg [PTR_W-1:0]         l_head;
    reg [CNT_W-1:0]         l_cnt;

    // Right holding buffer
    reg [ID_W-1:0]          r_id_mem  [0:DEPTH-1];
    reg signed [DATA_W-1:0] r_dat_mem [0:DEPTH-1];
    reg                     r_sil_mem [0:DEPTH-1];
    reg [PTR_W-1:0]         r_head;
    reg [CNT_W-1:0]         r_cnt;

    // Effective heads: with an empty buffer an arriving sample is already the
    // head of the queue for this cycle (allows one pair per cycle in steady
    // state).  With a non-empty buffer the stored head is used; an arriving
    // sample is appended behind it.
    wire             l_eff_valid = (l_cnt != 0) || l_valid;
    wire             r_eff_valid = (r_cnt != 0) || r_valid;
    wire [ID_W-1:0]  l_eff_id    = (l_cnt != 0) ? l_id_mem[l_head] : l_id;
    wire [ID_W-1:0]  r_eff_id    = (r_cnt != 0) ? r_id_mem[r_head] : r_id;
    wire signed [DATA_W-1:0] l_eff_data =
        (l_cnt != 0) ? l_dat_mem[l_head] : l_data;
    wire signed [DATA_W-1:0] r_eff_data =
        (r_cnt != 0) ? r_dat_mem[r_head] : r_data;
    wire             l_eff_sil   = (l_cnt != 0) ? l_sil_mem[l_head] : l_silence;
    wire             r_eff_sil   = (r_cnt != 0) ? r_sil_mem[r_head] : r_silence;

    wire both_heads     = l_eff_valid && r_eff_valid;
    wire ids_match      = both_heads && (l_eff_id == r_eff_id);
    wire ids_differ     = both_heads && (l_eff_id != r_eff_id);
    wire l_head_older   = ids_differ && (l_eff_id < r_eff_id);
    wire r_head_older   = ids_differ && (r_eff_id < l_eff_id);

    // A side pops its effective head when the pair matches, or when its head
    // is an orphan that can no longer be matched.
    wire l_pop          = ids_match || l_head_older;
    wire r_pop          = ids_match || r_head_older;

    // Append only when the arriving sample was not itself consumed as the
    // effective head (that happens when the buffer was empty and it matched).
    wire l_take_in      = l_valid && !(l_pop && (l_cnt == 0));
    wire r_take_in      = r_valid && !(r_pop && (r_cnt == 0));

    // Append slot before the pop, in a DEPTH-entry ring.  CNT_W == PTR_W+1
    // for any power-of-two DEPTH, so both operands are PTR_W+1 bits.
    wire [PTR_W:0] l_sum = {1'b0, l_head} + l_cnt;
    wire [PTR_W:0] r_sum = {1'b0, r_head} + r_cnt;
    wire [PTR_W-1:0] l_app_idx =
        (l_sum >= DEPTH) ? (l_sum - DEPTH) : l_sum[PTR_W-1:0];
    wire [PTR_W-1:0] r_app_idx =
        (r_sum >= DEPTH) ? (r_sum - DEPTH) : r_sum[PTR_W-1:0];

    wire [PTR_W-1:0] l_head_next =
        (l_head == DEPTH-1) ? {PTR_W{1'b0}} : (l_head + 1'b1);
    wire [PTR_W-1:0] r_head_next =
        (r_head == DEPTH-1) ? {PTR_W{1'b0}} : (r_head + 1'b1);

    // Overflow append with no pop (head not consumed): oldest slot is
    // overwritten and the head advances; count stays full.
    wire l_overflow = l_take_in && !l_pop && (l_cnt == DEPTH);
    wire r_overflow = r_take_in && !r_pop && (r_cnt == DEPTH);
    wire l_orphan_ev = l_head_older || l_overflow;
    wire r_orphan_ev = r_head_older || r_overflow;

    wire pair_is_zero   = (l_eff_data == {DATA_W{1'b0}}) &&
                          (r_eff_data == {DATA_W{1'b0}});
    wire pair_has_sil   = l_eff_sil || r_eff_sil;
    wire [1:0] tag_now  = pair_has_sil ? TAG_SILENCE :
                          (pair_is_zero ? TAG_ZERO : TAG_NORMAL);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            l_head          <= {PTR_W{1'b0}};
            l_cnt           <= {CNT_W{1'b0}};
            r_head          <= {PTR_W{1'b0}};
            r_cnt           <= {CNT_W{1'b0}};
            pair_valid      <= 1'b0;
            pair_l_id       <= {ID_W{1'b0}};
            pair_r_id       <= {ID_W{1'b0}};
            pair_l_data     <= {DATA_W{1'b0}};
            pair_r_data     <= {DATA_W{1'b0}};
            pair_l_silence  <= 1'b0;
            pair_r_silence  <= 1'b0;
            pair_tag        <= TAG_NORMAL;
            stat_pairs      <= 32'd0;
            stat_orphan_l   <= 32'd0;
            stat_orphan_r   <= 32'd0;
        end else begin
            pair_valid <= 1'b0;

            // ---------------- left append / pop -----------------------------
            if (l_take_in) begin
                l_id_mem[l_app_idx]  <= l_id;
                l_dat_mem[l_app_idx] <= l_data;
                l_sil_mem[l_app_idx] <= l_silence;
            end

            if (l_pop) begin
                if (l_cnt != 0) begin
                    l_head <= l_head_next;
                    l_cnt  <= l_take_in ? l_cnt : (l_cnt - 1'b1);
                end
                // l_cnt == 0: the arriving sample was the head and was
                // consumed by the pair/orphan decision; nothing is stored.
            end else if (l_overflow) begin
                l_head <= l_head_next;
                l_cnt  <= l_cnt;              // drop oldest, append new
            end else if (l_take_in) begin
                l_cnt <= l_cnt + 1'b1;
            end

            // ---------------- right append / pop ----------------------------
            if (r_take_in) begin
                r_id_mem[r_app_idx]  <= r_id;
                r_dat_mem[r_app_idx] <= r_data;
                r_sil_mem[r_app_idx] <= r_silence;
            end

            if (r_pop) begin
                if (r_cnt != 0) begin
                    r_head <= r_head_next;
                    r_cnt  <= r_take_in ? r_cnt : (r_cnt - 1'b1);
                end
            end else if (r_overflow) begin
                r_head <= r_head_next;
                r_cnt  <= r_cnt;
            end else if (r_take_in) begin
                r_cnt <= r_cnt + 1'b1;
            end

            // ---------------- output / statistics ---------------------------
            if (ids_match) begin
                pair_valid     <= 1'b1;
                pair_l_id      <= l_eff_id;
                pair_r_id      <= r_eff_id;
                pair_l_data    <= l_eff_data;
                pair_r_data    <= r_eff_data;
                pair_l_silence <= l_eff_sil;
                pair_r_silence <= r_eff_sil;
                pair_tag       <= tag_now;
                stat_pairs     <= stat_pairs + 32'd1;
            end

            if (l_orphan_ev)
                stat_orphan_l <= stat_orphan_l + 32'd1;
            if (r_orphan_ev)
                stat_orphan_r <= stat_orphan_r + 32'd1;
        end
    end

endmodule

`default_nettype wire
