// Copyright 2026 ETH Zurich and University of Bologna.
// Solderpad Hardware License, Version 0.51, see LICENSE for details.
// SPDX-License-Identifier: SHL-0.51

// Convert unaligned wide VLSU beats request to aligned beat and reassemble responses
// Blocks are then grouped into aligned burst
// Little-endian is assumed

`include "common_cells/assertions.svh"

module spatz_beat_realign #(
    parameter int unsigned DataWidth     = 512,
    parameter int unsigned AddrWidth     = 48,
    parameter int unsigned MaxBurstBeats = 8,
    parameter int unsigned BytesWidth    = 10,
    parameter int unsigned Depth         = 32,
    localparam int unsigned LenBeatsWidth = cc_pkg::cnt_width(MaxBurstBeats),
    parameter type wide_req_t = logic,
    parameter type wide_rsp_t = logic
) (
    input  logic clk_i,
    input  logic rst_ni,
    // Upstream: unaligned wide beat from the lane join.
    input  wide_req_t up_req_i,
    output logic up_req_ready_o,
    input  logic [BytesWidth-1:0] up_len_bytes_i,
    input  logic up_contiguous_i,
    input  logic up_last_i,
    // Upstream response to the lane join.
    output wide_rsp_t up_rsp_o,
    input  logic up_rsp_ready_i,
    // Downstream: aligned blocks to the converter.
    output wide_req_t dn_req_o,
    output logic [LenBeatsWidth-1:0] dn_len_beats_o,
    input  wide_rsp_t dn_rsp_i,
    input  logic dn_write_busy_i,
    output logic dn_rsp_ready_o,
    output logic busy_o
);

  // Wide block size and byte offset within a block.
  localparam int unsigned StrbWidth = DataWidth / 8;
  localparam int unsigned OffWidth = $clog2(StrbWidth);

  // One entry per downstream block, tagged for the response join.
  typedef struct packed {
    logic                extra_beat;  // appended tail block
    logic                first;  // first block of the instruction
    logic                last;   // last block of the instruction
    logic [OffWidth-1:0] offset; // byte offset of the upstream beat
  } block_desc_t;

  block_desc_t desc_in, desc_out;
  logic desc_valid_in, desc_ready_in;
  logic desc_valid_out, desc_ready_out;

  ////////////////////
  //  Request path  //
  ////////////////////

  logic                 aligning_burst_d, aligning_burst_q;
  logic                 block_valid, block_ready, block_accept;
  logic [OffWidth-1:0]  block_off;
  wide_req_t            block_req;
  logic                 block_first, block_last;
  logic [LenBeatsWidth-1:0] block_beats;

  // write req only
  logic [DataWidth-1:0] prev_beat_data_d, prev_beat_data_q;
  logic [StrbWidth-1:0] prev_beat_strb_d, prev_beat_strb_q;
  logic                 extra_beat_d, extra_beat_q;
  logic [AddrWidth-1:0] extra_beat_addr_d, extra_beat_addr_q;
  logic                 extra_beat_write_d, extra_beat_write_q;
  logic [OffWidth-1:0]  extra_beat_off_d, extra_beat_off_q;
  lsu_pkg::amo_op_e     extra_beat_amo_d, extra_beat_amo_q;
  logic                 extra_beat_user_d, extra_beat_user_q;

  logic [OffWidth-1:0] aligned_off;
  logic [DataWidth-1:0] aligned_data, aligned_tail_data;
  logic [StrbWidth-1:0] aligned_strb, aligned_tail_strb;
  logic [AddrWidth-1:0] aligned_addr;
  logic [LenBeatsWidth-1:0] aligned_beats;
  logic [LenBeatsWidth-1:0] up_len_beats;
  logic up_is_last;
  logic aligned_last;

  // Derive the source beat count from VLSU
  assign up_len_beats = LenBeatsWidth'((up_len_bytes_i + StrbWidth - 1) >> $clog2(StrbWidth));
  assign up_is_last   = up_contiguous_i ? up_last_i : 1'b1;

  // Shift each beat by `offset` and carry tail of previous beat into the next block
  assign aligned_off = up_req_i.q.addr[OffWidth-1:0];
  assign aligned_addr = {up_req_i.q.addr[AddrWidth-1:OffWidth], {OffWidth{1'b0}}};
  assign aligned_strb = (up_req_i.q.strb << aligned_off) |
                    (aligning_burst_q ? prev_beat_strb_q : '0);
  assign aligned_data = (up_req_i.q.data << (aligned_off * 8)) |
                    (aligning_burst_q ? prev_beat_data_q : '0);

  assign aligned_tail_strb = up_req_i.q.strb >> (StrbWidth - aligned_off);
  assign aligned_tail_data = up_req_i.q.data >> ((StrbWidth - aligned_off) * 8);

  assign aligned_beats = LenBeatsWidth'(({1'b0, up_len_bytes_i} +
                         {{(BytesWidth+1-OffWidth){1'b0}}, aligned_off} +
                         StrbWidth - 1) >> $clog2(StrbWidth));

  // last aligned beat
  assign aligned_last = up_is_last && (aligned_beats == 1);

  // Pick the block to send: the extra_beat block, or the upstream beat.
  always_comb begin : proc_block
    block_req   = up_req_i;
    block_off   = aligned_off;
    block_first = !aligning_burst_q;
    block_last  = aligned_last;
    block_beats = (aligned_off == '0) ? up_len_beats : aligned_beats;

    // Shift the beat into the aligned block.
    block_req.q.addr = aligned_addr;
    block_req.q.data = aligned_data;
    block_req.q.strb = aligned_strb;
    if (extra_beat_q) begin
      block_req.q.addr  = extra_beat_addr_q;
      block_req.q.data  = prev_beat_data_q;
      block_req.q.strb  = prev_beat_strb_q;
      block_req.q.write = extra_beat_write_q;
      block_req.q.amo   = extra_beat_amo_q;
      block_req.q.user  = extra_beat_user_q;
      block_off   = extra_beat_off_q;
      block_first = 1'b0;
      block_last  = 1'b1;
      block_beats = 1;
    end

    block_valid  = extra_beat_q || up_req_i.q_valid;
    block_ready  = dn_rsp_i.q_ready && (block_req.q.write || desc_ready_in);
    block_accept = block_valid && block_ready;
  end

  always_comb begin : proc_dn_req
    dn_req_o         = block_req;
    dn_req_o.q_valid = block_valid && (block_req.q.write || desc_ready_in);
  end

  assign dn_len_beats_o = block_beats;
  // Stall the next req beat while the extra_beat block is being emitted
  assign up_req_ready_o = !extra_beat_q && block_ready;
  // Busy while the request state is open or a read descriptor is pending.
  assign busy_o   = aligning_burst_q || extra_beat_q || desc_valid_out;

  // Update the shift/prev_beat state when a beat is accepted.
  always_comb begin : proc_req_state
    aligning_burst_d   = aligning_burst_q;
    prev_beat_data_d   = prev_beat_data_q;
    prev_beat_strb_d   = prev_beat_strb_q;
    extra_beat_d       = extra_beat_q;
    extra_beat_addr_d  = extra_beat_addr_q;
    extra_beat_write_d = extra_beat_write_q;
    extra_beat_off_d   = extra_beat_off_q;
    extra_beat_amo_d   = extra_beat_amo_q;
    extra_beat_user_d  = extra_beat_user_q;

    // Sample the tail and decide whether the envelope needs a extra_beat block.
    if (up_req_i.q_valid && up_req_ready_o) begin
      // deassert once last aligned beat is reached
      aligning_burst_d   = up_contiguous_i && !(aligned_last);
      prev_beat_data_d   = aligned_tail_data;
      prev_beat_strb_d   = aligned_tail_strb;
      extra_beat_d       = up_is_last && (aligned_beats == 2);
      extra_beat_addr_d  = aligned_addr + StrbWidth;
      extra_beat_write_d = up_req_i.q.write;
      extra_beat_off_d   = aligned_off;
      extra_beat_amo_d   = up_req_i.q.amo;
      extra_beat_user_d  = up_req_i.q.user;
    end

    // extra_beat block sent: release the request state.
    if (extra_beat_q && block_accept) begin
      extra_beat_d  = 1'b0;
      aligning_burst_d = 1'b0;
    end
  end

  // Request-side registers.
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      aligning_burst_q   <= 1'b0;
      prev_beat_data_q   <= '0;
      prev_beat_strb_q   <= '0;
      extra_beat_q       <= 1'b0;
      extra_beat_addr_q  <= '0;
      extra_beat_write_q <= 1'b0;
      extra_beat_off_q   <= '0;
      extra_beat_amo_q   <= lsu_pkg::AMONone;
      extra_beat_user_q  <= '0;
    end else begin
      aligning_burst_q   <= aligning_burst_d;
      prev_beat_data_q   <= prev_beat_data_d;
      prev_beat_strb_q   <= prev_beat_strb_d;
      extra_beat_q       <= extra_beat_d;
      extra_beat_addr_q  <= extra_beat_addr_d;
      extra_beat_write_q <= extra_beat_write_d;
      extra_beat_off_q   <= extra_beat_off_d;
      extra_beat_amo_q   <= extra_beat_amo_d;
      extra_beat_user_q  <= extra_beat_user_d;
    end
  end

  /////////////////////
  //  Response path  //
  /////////////////////

  // Tail bytes of the previous block, used to complete the current beat.
  logic [DataWidth-1:0] prev_beat_rd_d, prev_beat_rd_q;

  // Unaligned envelope: the first block only supplies its tail; later blocks
  // complete a beat from that tail plus their head. offset=0 is a pass-through.

  // Reads only: one tag per accepted block; writes are acked at request time.
  assign desc_valid_in  = dn_req_o.q_valid && dn_rsp_i.q_ready && !block_req.q.write;
  assign desc_in.extra_beat = extra_beat_q;
  assign desc_in.first  = block_first;
  assign desc_in.last   = block_last;
  assign desc_in.offset = block_off;

  cc_stream_fifo #(
      .Depth (Depth),
      .data_t(block_desc_t)
  ) i_desc_fifo (
      .clk_i,
      .rst_ni,
      .clr_i  (1'b0),
      .flush_i(1'b0),
      .usage_o(/* unused */),
      .data_i (desc_in),
      .valid_i(desc_valid_in),
      .ready_o(desc_ready_in),
      .data_o (desc_out),
      .valid_o(desc_valid_out),
      .ready_i(desc_ready_out)
  );

  logic rsp_first_unaligned_beat, rsp_last_head;
  logic [DataWidth-1:0] rsp_beat_data;

  // Last head block: shift the data down; no tail from the next block.
  assign rsp_last_head  = desc_out.last && !desc_out.extra_beat;
  // Accept a response only when it can be forwarded or on the first unaligned beat
  assign rsp_first_unaligned_beat = desc_out.first && (desc_out.offset != '0) && !desc_out.last;
  assign dn_rsp_ready_o = !dn_write_busy_i && desc_valid_out &&
                          (rsp_first_unaligned_beat || up_rsp_ready_i);
  // Pop the tag when its response is accepted.
  assign desc_ready_out = dn_rsp_i.p_valid && dn_rsp_ready_o;

  // Join the previous tail with the current head.
  always_comb begin : proc_rsp_data
    if (rsp_last_head)
      rsp_beat_data = dn_rsp_i.p.data >> (desc_out.offset * 8);
    else if (desc_out.offset != '0)
      rsp_beat_data = (dn_rsp_i.p.data << ((StrbWidth - desc_out.offset) * 8)) | prev_beat_rd_q;
    else
      rsp_beat_data = dn_rsp_i.p.data;
  end

  // Save this block's tail for the next beat.
  always_comb begin : proc_rsp_tail
    prev_beat_rd_d = prev_beat_rd_q;
    if (dn_rsp_i.p_valid && dn_rsp_ready_o) begin
      prev_beat_rd_d = (desc_out.offset != '0) ?
                    (dn_rsp_i.p.data >> (desc_out.offset * 8)) : '0;
    end
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) prev_beat_rd_q <= '0;
    else         prev_beat_rd_q <= prev_beat_rd_d;
  end

  // Forward the joined beat; the first block is absorbed.
  always_comb begin : proc_up_rsp
    up_rsp_o         = '0;
    up_rsp_o.p.data  = rsp_beat_data;
    up_rsp_o.p_valid = !dn_write_busy_i && desc_valid_out &&
                       dn_rsp_i.p_valid && !rsp_first_unaligned_beat;
    up_rsp_o.q_ready = up_req_ready_o;
  end

  // VLEN is at most 2^(BytesWidth-1) bytes, Offset is at most StrbWidth - 1,
  // and + StrbWidth - 1 for ceiling
  `ASSERT_INIT(LenBeatsWidthNotEnough,
               LenBeatsWidth >= $clog2((1 << (BytesWidth-1) + (StrbWidth - 1) + StrbWidth - 1) / StrbWidth))
  `ASSERT(ContiguousLastMatchesLenBeats_A,
          up_req_i.q_valid && up_contiguous_i |-> (up_last_i == (up_len_beats == 1)))
endmodule
