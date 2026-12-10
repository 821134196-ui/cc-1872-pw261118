// -----------------------------------------------------------------------------
// frame_store
//
// Small synchronous FIFO of aligned stereo frames.  Capacity is FRAMES
// entries (default 128), one frame per entry.  When the FIFO is full an
// arriving frame is dropped whole - both channels and the tag disappear
// together - and drop_count is incremented.  The upstream side is never
// back-pressured; it fills only while the downstream consumer is slow.
//
// The stored record keeps the per-channel sample numbers so the delivered
// frame proves that left and right still correspond to one another at the
// moment it leaves the FIFO.
// -----------------------------------------------------------------------------
`timescale 1ns/1ps
`default_nettype none

module frame_store #(
    parameter integer DATA_W = 16,
    parameter integer ID_W   = 16,
    parameter integer FRAMES = 128
) (
    input  wire                     clk,
    input  wire                     rst_n,

    input  wire                     in_valid,
    input  wire [ID_W-1:0]          in_l_id,
    input  wire [ID_W-1:0]          in_r_id,
    input  wire signed [DATA_W-1:0] in_l_data,
    input  wire signed [DATA_W-1:0] in_r_data,
    input  wire                     in_l_silence,
    input  wire                     in_r_silence,
    input  wire [1:0]               in_tag,

    output wire                     out_valid,
    output wire [ID_W-1:0]          out_l_id,
    output wire [ID_W-1:0]          out_r_id,
    output wire signed [DATA_W-1:0] out_l_data,
    output wire signed [DATA_W-1:0] out_r_data,
    output wire                     out_l_silence,
    output wire                     out_r_silence,
    output wire [1:0]               out_tag,
    input  wire                     out_ready,

    output reg  [31:0]              accepted_count,
    output reg  [31:0]              dropped_count,
    output reg  [31:0]              dropped_normal_count,
    output reg  [31:0]              dropped_zero_count,
    output reg  [31:0]              dropped_silence_count,
    output reg  [31:0]              delivered_count,
    output wire [31:0]              occupancy
);

    localparam integer PTR_W = $clog2(FRAMES);

    // Show-ahead output: out_* always describes the frame at rd_ptr, which
    // moves only on a handshake.  Frame state is held in distributed
    // registers (registers, not an inferred RAM, so the output is available
    // in the same cycle without an output-register bubble); 128 frames x 68
    // bits is the hard storage bound and the count never exceeds FRAMES.
    (* ram_style = "distributed" *) reg [ID_W-1:0]          mem_l_id    [0:FRAMES-1];
    (* ram_style = "distributed" *) reg [ID_W-1:0]          mem_r_id    [0:FRAMES-1];
    (* ram_style = "distributed" *) reg signed [DATA_W-1:0] mem_l_data  [0:FRAMES-1];
    (* ram_style = "distributed" *) reg signed [DATA_W-1:0] mem_r_data  [0:FRAMES-1];
    (* ram_style = "distributed" *) reg                     mem_l_sil   [0:FRAMES-1];
    (* ram_style = "distributed" *) reg                     mem_r_sil   [0:FRAMES-1];
    (* ram_style = "distributed" *) reg [1:0]               mem_tag     [0:FRAMES-1];

    reg [PTR_W-1:0]  wr_ptr;
    reg [PTR_W-1:0]  rd_ptr;
    reg [PTR_W:0]    count;

    assign out_valid     = (count != 0);
    assign occupancy     = {{(32-PTR_W-1){1'b0}}, count};

    assign out_l_id      = mem_l_id[rd_ptr];
    assign out_r_id      = mem_r_id[rd_ptr];
    assign out_l_data    = mem_l_data[rd_ptr];
    assign out_r_data    = mem_r_data[rd_ptr];
    assign out_l_silence = mem_l_sil[rd_ptr];
    assign out_r_silence = mem_r_sil[rd_ptr];
    assign out_tag       = mem_tag[rd_ptr];

    wire do_read  = (count != 0) && out_ready;
    // A frame is stored if there is a free entry, or if this same cycle hands
    // one entry to the consumer.  Only a frame that finds no entry at all is
    // dropped, and then it is dropped as a whole.
    wire do_write = in_valid && ((count != FRAMES) || do_read);
    wire do_drop  = in_valid && !do_write;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wr_ptr          <= {PTR_W{1'b0}};
            rd_ptr          <= {PTR_W{1'b0}};
            count           <= {(PTR_W+1){1'b0}};
            accepted_count        <= 32'd0;
            dropped_count         <= 32'd0;
            dropped_normal_count  <= 32'd0;
            dropped_zero_count    <= 32'd0;
            dropped_silence_count <= 32'd0;
            delivered_count       <= 32'd0;
        end else begin
            if (do_write) begin
                mem_l_id[wr_ptr]   <= in_l_id;
                mem_r_id[wr_ptr]   <= in_r_id;
                mem_l_data[wr_ptr] <= in_l_data;
                mem_r_data[wr_ptr] <= in_r_data;
                mem_l_sil[wr_ptr]  <= in_l_silence;
                mem_r_sil[wr_ptr]  <= in_r_silence;
                mem_tag[wr_ptr]    <= in_tag;
                wr_ptr <= (wr_ptr == FRAMES-1) ? {PTR_W{1'b0}} : (wr_ptr + 1'b1);
            end

            if (do_read) begin
                rd_ptr <= (rd_ptr == FRAMES-1) ? {PTR_W{1'b0}} : (rd_ptr + 1'b1);
                delivered_count <= delivered_count + 32'd1;
            end

            case ({do_write, do_read})
                2'b10: count <= count + 1'b1;
                2'b01: count <= count - 1'b1;
                default: count <= count;
            endcase

            if (do_write)
                accepted_count <= accepted_count + 32'd1;

            if (do_drop) begin
                dropped_count <= dropped_count + 32'd1;
                case (in_tag)
                    2'd1: dropped_zero_count    <= dropped_zero_count + 32'd1;
                    2'd2: dropped_silence_count <= dropped_silence_count + 32'd1;
                    default: dropped_normal_count <= dropped_normal_count + 32'd1;
                endcase
            end
        end
    end

endmodule

`default_nettype wire
