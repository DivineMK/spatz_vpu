// Copyright 2026 ETH Zurich and University of Bologna.
// Solderpad Hardware License, Version 0.51, see LICENSE for details.
// SPDX-License-Identifier: SHL-0.51

// Joins narrow VLSU requests into wide beats, realigns bursts, and converts them to AXI.
// Supports `NumCores` frontends serialized through a minimal 1-bit ownership lock.

`include "common_cells/assertions.svh"

module spatz_axi_if #(
    parameter  int unsigned NumCores            = 1,
    parameter  int unsigned NrPorts             = 8,
    parameter  int unsigned DataWidth           = 64,
    parameter  int unsigned AddrWidth           = 48,
    parameter  int unsigned WideDataWidth       = 512,
    // Width of the remaining-byte descriptor produced by the source.
    parameter  int unsigned BytesWidth          = 10,
    // AXI transaction capacity handed to the converter; the beat window is
    // derived from it.
    parameter  int unsigned MaxReadOutstanding  = 4,
    // Write bursts the converter may keep in flight (AW FIFO depth). Bounded
    // by the AXI endpoint's write-transaction cap.
    parameter  int unsigned MaxWriteOutstanding = 2,
    parameter  int unsigned MaxBurstBeats       = 64,
    parameter  type         spatz_req_chan_t    = logic,
    parameter  type         spatz_rsp_chan_t    = logic,
    parameter  type         spatz_axi_req_t     = logic,
    parameter  type         spatz_axi_rsp_t     = logic,
    parameter  type         axi_req_t           = logic,
    parameter  type         axi_rsp_t           = logic,
    parameter  type         axi_ar_chan_t       = logic,
    parameter  type         wide_req_t          = logic,
    parameter  type         wide_rsp_t          = logic,
    // Derived parameters
    localparam int unsigned CoreIdWidth         = cc_pkg::idx_width(NumCores)
) (
    input logic clk_i,
    input logic rst_ni,

    // Upstream AXI grouped req/rsp
    input  spatz_axi_req_t [NumCores-1:0] req_i,
    output spatz_axi_rsp_t [NumCores-1:0] rsp_o,

    output axi_req_t axi_req_o,
    input  axi_rsp_t axi_rsp_i
);

  typedef struct packed {
    spatz_req_chan_t q;
    logic            q_valid;
  } spatz_join_req_t;

  typedef struct packed {
    spatz_rsp_chan_t p;
    logic            p_valid;
    logic            q_ready;
  } spatz_join_rsp_t;

  localparam int unsigned BeatWindow = MaxReadOutstanding * MaxBurstBeats;
  localparam int unsigned LenBeatsWidth = cc_pkg::cnt_width(MaxBurstBeats);

  logic axi_request_accept, axi_write_beat_accept, axi_response_accept;
  logic read_rsp_mask_valid;
  // write_busy includes pending AXI B responses (for FENCE and R/W ordering)
  // write_w_busy includes only the active W stream
  logic write_busy;
  logic write_w_busy;
  logic realign_busy;
  logic axi_backend_busy;

  typedef logic [CoreIdWidth-1:0] core_id_t;
  core_id_t                                   sel_core;
  logic                                       sel_valid;
  spatz_axi_req_t                             sel_req;
  logic           [NumCores-1:0]              core_req_accept;
  logic           [NumCores-1:0]              core_write_beat_accept;
  logic           [NumCores-1:0]              core_rsp_accept;
  logic           [NumCores-1:0][NrPorts-1:0] core_rsp_valid;
  logic           [NumCores-1:0]              core_busy;

  assign sel_req = req_i[sel_core];

  spatz_join_req_t [NrPorts-1:0] spatz_join_slv_req;
  spatz_join_rsp_t [NrPorts-1:0] spatz_join_slv_rsp;

  for (genvar p = 0; p < NrPorts; p++) begin : gen_join_slv
    assign spatz_join_slv_req[p] = '{
            q: sel_req.q.chan[p],
            q_valid: sel_valid && sel_req.q.mask[p]
        };
  end

  // Wide coalesced request/response between the lane joiner and the realigner.
  wide_req_t join_wide_req;
  wide_rsp_t join_wide_rsp;

  tcdm_narrow_join #(
      .NrPorts        (NrPorts),
      .NarrowDataWidth(DataWidth),
      .WideDataWidth  (WideDataWidth),
      .TcdmAddrWidth  (AddrWidth),
      .RspMaskDepth   (BeatWindow),
      .narrow_req_t   (spatz_join_req_t),
      .narrow_rsp_t   (spatz_join_rsp_t),
      .wide_req_t     (wide_req_t),
      .wide_rsp_t     (wide_rsp_t)
  ) i_spatz_narrow_join (
      .clk_i,
      .rst_ni,
      .narrow_req_i       (spatz_join_slv_req),
      .narrow_rsp_o       (spatz_join_slv_rsp),
      .wide_req_o         (join_wide_req),
      .wide_rsp_i         (join_wide_rsp),
      .write_busy_i       (write_busy),
      .rsp_mask_valid_o   (read_rsp_mask_valid),
      .request_accept_o   (axi_request_accept),
      .write_beat_accept_o(axi_write_beat_accept),
      .response_accept_o  (axi_response_accept)
  );

  // Aligned request/response between the realigner and the converter.
  wide_req_t spatz_wide_req;
  wide_rsp_t spatz_wide_rsp;
  logic [LenBeatsWidth-1:0] spatz_wide_len_beats;
  logic spatz_wide_rsp_ready;

  // Lane offset added for a non-contiguous group
  logic [cc_pkg::idx_width(NrPorts)-1:0] last_lane;
  logic [BytesWidth-1:0] realign_len_bytes;

  always_comb begin : proc_last_lane
    last_lane = '0;
    for (int p = 0; p < NrPorts; p++) if (sel_req.q.mask[p]) last_lane = p;
  end

  always_comb begin : proc_realign_len
    realign_len_bytes = sel_req.q.len_bytes;
    if (!sel_req.q.contiguous) realign_len_bytes = sel_req.q.len_bytes + (last_lane * 8);
  end

  spatz_beat_realign #(
      .DataWidth    (WideDataWidth),
      .AddrWidth    (AddrWidth),
      .MaxBurstBeats(MaxBurstBeats),
      .BytesWidth   (BytesWidth),
      .Depth        (BeatWindow),
      .wide_req_t   (wide_req_t),
      .wide_rsp_t   (wide_rsp_t)
  ) i_spatz_beat_realign (
      .clk_i,
      .rst_ni,
      .up_req_i(join_wide_req),
      .up_req_ready_o(  /* unused */),
      .up_len_bytes_i(realign_len_bytes),
      .up_contiguous_i(sel_req.q.contiguous),
      .up_last_i(sel_req.q.last),  // used for assertion
      .up_rsp_o(join_wide_rsp),
      .up_rsp_ready_i(read_rsp_mask_valid),
      .dn_req_o(spatz_wide_req),
      .dn_len_beats_o(spatz_wide_len_beats),
      .dn_rsp_i(spatz_wide_rsp),
      .dn_write_busy_i(write_busy),
      .dn_rsp_ready_o(spatz_wide_rsp_ready),
      .busy_o(realign_busy)
  );

  tcdm_to_axi #(
      .DataWidth          (WideDataWidth),
      .TcdmAddrWidth      (AddrWidth),
      .AxiAddrWidth       (AddrWidth),
      .MaxReadOutstanding (MaxReadOutstanding),
      .MaxWriteOutstanding(MaxWriteOutstanding),
      .MaxBurstBeats      (MaxBurstBeats),
      .tcdm_req_t         (wide_req_t),
      .tcdm_rsp_t         (wide_rsp_t),
      .axi_req_t          (axi_req_t),
      .axi_rsp_t          (axi_rsp_t),
      .axi_ar_chan_t      (axi_ar_chan_t)
  ) i_tcdm_to_axi (
      .clk_i,
      .rst_ni,
      .tcdm_req_i(spatz_wide_req),
      .tcdm_rsp_o(spatz_wide_rsp),
      .len_beats_i(spatz_wide_len_beats),
      .tcdm_read_rsp_ready_i(spatz_wide_rsp_ready),
      .write_busy_o(write_busy),
      .write_w_busy_o(write_w_busy),
      .axi_req_o(axi_req_o),
      .axi_rsp_i(axi_rsp_i)
  );

  assign axi_backend_busy = write_busy || write_w_busy || realign_busy || read_rsp_mask_valid;

  // Minimal 1-bit cross-core lock
  // Only 1 core is supposed to use this spatz_axi_if at a time
  if (NumCores > 1) begin : gen_multi_core_arb
    logic locked_d, locked_q;
    core_id_t owner_d, owner_q;

    // sel_core/sel_valid must never depend on axi_backend_busy because
    // write_busy depends combinationally on q_valid (combinational loop).
    always_comb begin : proc_core_sel
      sel_core  = owner_q;
      sel_valid = 1'b0;
      if (locked_q) begin
        sel_valid = req_i[owner_q].q_valid;
      end else begin
        for (int i = NumCores - 1; i >= 0; i--) begin
          if (req_i[i].q_valid) begin
            sel_core  = core_id_t'(i);
            sel_valid = 1'b1;
          end
        end
      end
    end

    // Always acquire lock even for single-beat reads so we do not release
    // before i_rsp_mask_fifo registers the pending response
    always_comb begin : proc_core_lock
      locked_d = locked_q;
      owner_d  = owner_q;
      if (!locked_q) begin
        if (sel_valid) begin
          owner_d  = sel_core;
          locked_d = 1'b1;
        end
      end else if (!axi_backend_busy && !req_i[owner_q].q_valid) begin
        locked_d = 1'b0;
      end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
      if (!rst_ni) begin
        locked_q <= 1'b0;
        owner_q  <= '0;
      end else begin
        locked_q <= locked_d;
        owner_q  <= owner_d;
      end
    end

    // Steer cycle-0 accepts/responses with sel_core before owner_q updates.
    for (genvar c = 0; c < NumCores; c++) begin : gen_core_steer
      assign core_req_accept[c]        = axi_request_accept && (sel_core == core_id_t'(c));
      assign core_write_beat_accept[c] = axi_write_beat_accept && (sel_core == core_id_t'(c));
      assign core_rsp_accept[c]        = axi_response_accept && (sel_core == core_id_t'(c));
      for (genvar p = 0; p < NrPorts; p++) begin : gen_core_rsp
        assign core_rsp_valid[c][p] = spatz_join_slv_rsp[p].p_valid && (sel_core == core_id_t'(c));
      end
      assign core_busy[c] = locked_q && (owner_q == core_id_t'(c)) && axi_backend_busy;
    end

    `ASSERT(ArbUnlockedRegEmpty_A, !locked_q |-> !(realign_busy || read_rsp_mask_valid))
    `ASSERT(ArbUnlockedWriteEmpty_A, (!locked_q && !sel_valid) |-> !write_busy)
    `ASSERT(ArbNoMultiCoreReqAccept_A, $onehot0(core_req_accept))
    `ASSERT(ArbNoMultiCoreRspAccept_A, $onehot0(core_rsp_accept))
  end else begin : gen_single_core
    assign sel_core                  = '0;
    assign sel_valid                 = req_i[0].q_valid;
    assign core_req_accept[0]        = axi_request_accept;
    assign core_write_beat_accept[0] = axi_write_beat_accept;
    assign core_rsp_accept[0]        = axi_response_accept;
    for (genvar p = 0; p < NrPorts; p++) begin : gen_core_rsp
      assign core_rsp_valid[0][p] = spatz_join_slv_rsp[p].p_valid;
    end
    assign core_busy[0] = axi_backend_busy;
  end

  for (genvar c = 0; c < NumCores; c++) begin : gen_rsp_out
    assign rsp_o[c].req_accept        = core_req_accept[c];
    assign rsp_o[c].write_beat_accept = core_write_beat_accept[c];
    assign rsp_o[c].rsp_accept        = core_rsp_accept[c];
    for (genvar lane = 0; lane < NrPorts; lane++) begin : gen_rsp_chan
      assign rsp_o[c].rsp_chan[lane].data = spatz_join_slv_rsp[lane].p.data;
    end
    assign rsp_o[c].rsp_valid = core_rsp_valid[c];
    assign rsp_o[c].busy      = core_busy[c];
  end

  ////////////////
  // Assertions //
  ////////////////

  `ASSERT_INIT(NonzeroNumCores, (NumCores > 0))
  `ASSERT_INIT(NonzeroBeatWindow, (BeatWindow > 0))
  `ASSERT_INIT(NonzeroAxiTransactions, (MaxReadOutstanding > 0))

  // Request is aligned to 512b
  `ASSERT(SpatzWideBeatAligned_A,
          spatz_wide_req.q_valid && sel_req.q.contiguous |-> (spatz_wide_req.q.addr[$clog2
          (DataWidth)-1:0] == '0))
  // A group must carry a non-zero remaining-byte count.
  `ASSERT(SpatzFifoBurstBytes_A, sel_valid |-> (sel_req.q.len_bytes != '0))
endmodule
