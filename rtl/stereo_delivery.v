// -----------------------------------------------------------------------------
// stereo_delivery
//
// Top-level pointwise stereo delivery block.
//
//   mono left  ---\
//                  >-- stereo_pair_align -- frame_store -- out (frame handshake)
//   mono right ---/
//
// Contract
//   * The two mono inputs are always accepted; there is no ready/back-pressure
//     on them, so throttling downstream never hides itself by simply stalling
//     the sources.  What the block cannot store is dropped and counted.
//   * Samples are matched strictly by integer sample number, so a late side
//     can never be glued to an old sample of the other side.
//   * Frames leave one at a time on out_valid/out_ready with the per-channel
//     sample numbers and the tag still coherent.  A throttle input inhibits
//     new handshakes; a frame is only removed from the store on a real
//     handshake, so a throttle that arrives together with a dequeue cannot
//     separate left, right and tag.
//   * Total frame storage is bounded to 128 frames by default: ALIGN_DEPTH
//     frames held in the aligner, one frame in the aligner's output register,
//     and STORE_FRAMES = 128 - ALIGN_DEPTH - 1 in the store.
//   * When the throttle drops and a frame is buffered, out_valid is asserted
//     combinationally from the store occupancy, i.e. recovery is immediate
//     (well inside the four-cycle bound).
//
// Reporting
//   out_tag distinguishes a normal non-zero frame (TAG_NORMAL), a frame that
//   is all-zero but not marked silent (TAG_ZERO) and an explicit silence
//   frame (TAG_SILENCE, either channel flagged).  dropped_count counts whole
//   frames discarded because the store was full; delivered_* counters give
//   the per-class delivery split.
// -----------------------------------------------------------------------------
`timescale 1ns/1ps
`default_nettype none

module stereo_delivery #(
    parameter integer DATA_W      = 16,
    parameter integer ID_W        = 16,
    parameter integer ALIGN_DEPTH = 2,
    // Total frame storage budget: ALIGN_DEPTH frames in the aligner, one
    // frame in the aligner output register, STORE_FRAMES in the store.
    parameter integer STORE_FRAMES = 128 - ALIGN_DEPTH - 1
) (
    input  wire                     clk,
    input  wire                     rst_n,

    // mono sample sources (always accepted)
    input  wire                     l_valid,
    input  wire [ID_W-1:0]          l_id,
    input  wire signed [DATA_W-1:0] l_data,
    input  wire                     l_silence,

    input  wire                     r_valid,
    input  wire [ID_W-1:0]          r_id,
    input  wire signed [DATA_W-1:0] r_data,
    input  wire                     r_silence,

    // downstream frame interface
    output wire                     out_valid,
    output wire [ID_W-1:0]          out_l_id,
    output wire [ID_W-1:0]          out_r_id,
    output wire signed [DATA_W-1:0] out_l_data,
    output wire signed [DATA_W-1:0] out_r_data,
    output wire                     out_l_silence,
    output wire                     out_r_silence,
    output wire [1:0]               out_tag,
    input  wire                     out_ready,

    // throttle: high = downstream cannot accept a frame this cycle.
    // A frame leaves the store only on a real handshake.
    input  wire                     throttle,

    output wire [31:0]              aligned_count,
    output wire [31:0]              accepted_count,
    output wire [31:0]              dropped_count,
    output wire [31:0]              dropped_normal_count,
    output wire [31:0]              dropped_zero_count,
    output wire [31:0]              dropped_silence_count,
    output wire [31:0]              delivered_count,
    output wire [31:0]              delivered_normal_count,
    output wire [31:0]              delivered_zero_count,
    output wire [31:0]              delivered_silence_count,
    output wire [31:0]              occupancy
);

    localparam [1:0] TAG_NORMAL  = 2'd0;
    localparam [1:0] TAG_ZERO    = 2'd1;
    localparam [1:0] TAG_SILENCE = 2'd2;

    wire                    pair_valid;
    wire [ID_W-1:0]         pair_l_id;
    wire [ID_W-1:0]         pair_r_id;
    wire signed [DATA_W-1:0] pair_l_data;
    wire signed [DATA_W-1:0] pair_r_data;
    wire                    pair_l_silence;
    wire                    pair_r_silence;
    wire [1:0]              pair_tag;
    wire [31:0]             stat_pairs;
    wire [31:0]             stat_orphan_l;
    wire [31:0]             stat_orphan_r;

    stereo_pair_align #(
        .DATA_W (DATA_W),
        .ID_W   (ID_W),
        .DEPTH  (ALIGN_DEPTH)
    ) u_align (
        .clk            (clk),
        .rst_n          (rst_n),
        .l_valid        (l_valid),
        .l_id           (l_id),
        .l_data         (l_data),
        .l_silence      (l_silence),
        .r_valid        (r_valid),
        .r_id           (r_id),
        .r_data         (r_data),
        .r_silence      (r_silence),
        .pair_valid     (pair_valid),
        .pair_l_id      (pair_l_id),
        .pair_r_id      (pair_r_id),
        .pair_l_data    (pair_l_data),
        .pair_r_data    (pair_r_data),
        .pair_l_silence (pair_l_silence),
        .pair_r_silence (pair_r_silence),
        .pair_tag       (pair_tag),
        .stat_pairs     (stat_pairs),
        .stat_orphan_l  (stat_orphan_l),
        .stat_orphan_r  (stat_orphan_r)
    );

    wire                    store_valid;
    wire [ID_W-1:0]         store_l_id;
    wire [ID_W-1:0]         store_r_id;
    wire signed [DATA_W-1:0] store_l_data;
    wire signed [DATA_W-1:0] store_r_data;
    wire                    store_l_silence;
    wire                    store_r_silence;
    wire [1:0]              store_tag;
    wire [31:0]             store_delivered;

    // Whole-frame handshake: valid from the store and ready from downstream,
    // but a throttle command masks the handshake for this cycle.  The store
    // keeps the frame and all its fields intact.
    wire consume = store_valid && out_ready && !throttle;

    assign out_valid     = store_valid;
    assign out_l_id      = store_l_id;
    assign out_r_id      = store_r_id;
    assign out_l_data    = store_l_data;
    assign out_r_data    = store_r_data;
    assign out_l_silence = store_l_silence;
    assign out_r_silence = store_r_silence;
    assign out_tag       = store_tag;

    frame_store #(
        .DATA_W (DATA_W),
        .ID_W   (ID_W),
        .FRAMES (STORE_FRAMES)
    ) u_store (
        .clk             (clk),
        .rst_n           (rst_n),
        .in_valid        (pair_valid),
        .in_l_id         (pair_l_id),
        .in_r_id         (pair_r_id),
        .in_l_data       (pair_l_data),
        .in_r_data       (pair_r_data),
        .in_l_silence    (pair_l_silence),
        .in_r_silence    (pair_r_silence),
        .in_tag          (pair_tag),
        .out_valid       (store_valid),
        .out_l_id        (store_l_id),
        .out_r_id        (store_r_id),
        .out_l_data      (store_l_data),
        .out_r_data      (store_r_data),
        .out_l_silence   (store_l_silence),
        .out_r_silence   (store_r_silence),
        .out_tag         (store_tag),
        .out_ready       (consume),
        .accepted_count  (accepted_count),
        .dropped_count         (dropped_count),
        .dropped_normal_count  (dropped_normal_count),
        .dropped_zero_count    (dropped_zero_count),
        .dropped_silence_count (dropped_silence_count),
        .delivered_count (store_delivered),
        .occupancy       (occupancy)
    );

    assign aligned_count   = stat_pairs;
    assign delivered_count = store_delivered;

    // Per-class delivery split for reporting.  Counted from the same
    // handshake that moves the store read pointer, so it always matches
    // delivered_count.
    reg [31:0] dly_normal;
    reg [31:0] dly_zero;
    reg [31:0] dly_silence;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            dly_normal  <= 32'd0;
            dly_zero    <= 32'd0;
            dly_silence <= 32'd0;
        end else if (consume) begin
            case (store_tag)
                TAG_ZERO:    dly_zero    <= dly_zero + 32'd1;
                TAG_SILENCE: dly_silence <= dly_silence + 32'd1;
                default:     dly_normal  <= dly_normal + 32'd1;
            endcase
        end
    end

    assign delivered_normal_count  = dly_normal;
    assign delivered_zero_count    = dly_zero;
    assign delivered_silence_count = dly_silence;

endmodule

`default_nettype wire
