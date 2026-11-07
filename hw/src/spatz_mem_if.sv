// Copyright 2026 ETH Zurich and University of Bologna.
// Solderpad Hardware License, Version 0.51, see LICENSE for details.
// SPDX-License-Identifier: SHL-0.51

// Spatz memory interface for directing between TCDM and AXI path

`include "common_cells/registers.svh"
`include "common_cells/assertions.svh"

module spatz_mem_if #(
    parameter int unsigned                 NrPorts          = 8,
    parameter int unsigned                 DataWidth        = 64,
    parameter int unsigned                 AddrWidth        = 48,
    parameter int unsigned                 TcdmAddrWidth    = 12,
    parameter int unsigned                 WideDataWidth    = 512,
    parameter int unsigned                 TcdmUserWidth    = 1,
    // Width of the remaining-beats descriptor produced by the source.
    parameter int unsigned                 LenBeatsWidth    = 4,
    // Width of the remaining-byte descriptor produced by the source.
    parameter int unsigned                 BytesWidth       = 10,
    // AXI transaction capacity handed to the converter; the beat window is
    // derived from it.
    parameter int unsigned                 MaxOutstanding   = 4,
    // Write bursts the converter may keep in flight (AW FIFO depth). Bounded
    // by the AXI endpoint's write-transaction cap.
    parameter int unsigned                 MaxWriteOutstanding = 2,
    parameter int unsigned                 MaxBurstBeats    = 8,
    // Per-port TCDM request limit, matching the VLSU's ROB depth.
    parameter int unsigned                 TcdmMaxOutstanding = 4,
    parameter bit                          TCDMAliasEnable  = 1'b0,
    parameter logic        [AddrWidth-1:0] TCDMAliasStart   = '0,
    parameter type                         spatz_req_chan_t = logic,
    parameter type                         spatz_rsp_chan_t = logic,
    parameter type                         tcdm_req_t       = logic,
    parameter type                         tcdm_rsp_t       = logic,
    parameter type                         axi_req_t        = logic,
    parameter type                         axi_rsp_t        = logic,
    parameter type                         axi_ar_chan_t    = logic,
    parameter type                         wide_req_t       = logic,
    parameter type                         wide_rsp_t       = logic
) (
    input  logic                            clk_i,
    input  logic                            rst_ni,
    input  logic            [AddrWidth-1:0] tcdm_addr_base_i,

    input  spatz_req_chan_t [  NrPorts-1:0] spatz_req_chan_i,
    input  logic            [  NrPorts-1:0] spatz_req_valid_i,
    output logic            [  NrPorts-1:0] spatz_req_ready_o,
    // Instruction-level burst descriptor, registered with each beat.
    input  logic [NrPorts-1:0][BytesWidth-1:0] spatz_req_bytes_i,
    input  logic [  NrPorts-1:0] spatz_req_contiguous_i,
    input  logic [LenBeatsWidth-1:0] spatz_req_len_beats_i,
    input  logic spatz_req_contiguous_i,
    output spatz_rsp_chan_t [  NrPorts-1:0] spatz_rsp_chan_o,
    output logic            [  NrPorts-1:0] spatz_rsp_valid_o,

    output tcdm_req_t       [  NrPorts-1:0] tcdm_req_o,
    input  tcdm_rsp_t       [  NrPorts-1:0] tcdm_rsp_i,

    output axi_req_t                        axi_req_o,
    input  axi_rsp_t                        axi_rsp_i,
    // signal for memory fence to stall until in-flight transactions finished
    output logic                            vlsu_port_busy_o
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

  localparam int unsigned BeatWindow = MaxOutstanding * MaxBurstBeats;
  localparam int unsigned GroupFifoDepth = 2;
  `ASSERT_INIT(NonzeroBeatWindow, (BeatWindow > 0))
  `ASSERT_INIT(NonzeroAxiTransactions, (MaxOutstanding > 0))
  // assume every VLSU port access same path, AXI or TCDM
  localparam logic [AddrWidth-1:0] TcdmBaseMask = ({AddrWidth{1'b1}} >> TcdmAddrWidth) << TcdmAddrWidth;
  function automatic logic is_tcdm_addr(logic [AddrWidth-1:0] addr);
    return ((addr & TcdmBaseMask) == (tcdm_addr_base_i & TcdmBaseMask))
        || (TCDMAliasEnable && ((addr & TcdmBaseMask) == (TCDMAliasStart & TcdmBaseMask)));
  endfunction

  logic spatz_is_tcdm;
  always_comb begin : proc_destination_decode
    spatz_is_tcdm = 1'b0;
    for (int p = 0; p < NrPorts; p++) begin
      if (spatz_req_valid_i[p]) begin
        spatz_is_tcdm = is_tcdm_addr(spatz_req_chan_i[p].addr);
        break;
      end
    end
  end

  // Group-level request presence and path enables.
  logic any_valid;
  logic axi_group_ready;
  logic axi_path_busy;
  logic tcdm_path_busy;
  assign any_valid = |spatz_req_valid_i;

  // AXI issue FIFO stores immutable groups. TCDM bypasses this queue.
  localparam int unsigned RequestChannelWidthBits = $bits(spatz_req_chan_t);
  localparam int unsigned GroupFifoDataWidthBits =
      NrPorts * (1 + RequestChannelWidthBits) + LenBeatsWidth + 1;
  typedef logic [GroupFifoDataWidthBits-1:0] group_fifo_data_t;

  typedef logic [cc_pkg::cnt_width(GroupFifoDepth)-1:0] cnt_t;
  cnt_t fifo_usage_o;
  typedef logic [cc_pkg::cnt_width(2 * BeatWindow)-1:0] axi_count_t;
  axi_count_t axi_active_count_d, axi_active_count_q;
  axi_count_t axi_fifo_count, axi_outstanding_count;
  typedef logic [cc_pkg::cnt_width(TcdmMaxOutstanding)-1:0] tcdm_count_t;
  tcdm_count_t [NrPorts-1:0] tcdm_active_count_d, tcdm_active_count_q;

  logic axi_request_accept, axi_response_accept;
  logic axi_write_beat_accept, axi_credit_take;
  assign axi_credit_take = axi_request_accept && !axi_write_beat_accept;
  logic read_rsp_mask_valid;
  // Set while a write burst owns the AXI write channels (until its B).
  logic write_busy;

  // Per-lane direct TCDM handshakes update the corresponding response count.
  logic [NrPorts-1:0] tcdm_request_accept;

  // FIFO stream handshake and complete group payload.
  logic fifo_valid_i, fifo_ready_o;
  logic fifo_valid_o, fifo_ready_i;
  group_fifo_data_t fifo_data_o;
  logic [GroupFifoDataWidthBits-1:0] fifo_data_i;

  logic [NrPorts*RequestChannelWidthBits-1:0] lane_chan_bits;
  spatz_req_chan_t [NrPorts-1:0] lane_chan;
  logic [NrPorts-1:0] lane_mask;
  // Instruction descriptor of the head group.
  logic [LenBeatsWidth-1:0] head_len_beats;
  logic head_contiguous;
  assign axi_fifo_count = axi_count_t'(fifo_usage_o) +
                          axi_count_t'(fifo_valid_o && (fifo_usage_o == '0));
  assign axi_outstanding_count = axi_fifo_count + axi_count_t'(axi_active_count_q);
  assign axi_path_busy = fifo_valid_o || (fifo_usage_o != '0) ||
                         (axi_active_count_q != '0) || write_busy;
  assign tcdm_path_busy = |tcdm_active_count_q;
  assign fifo_valid_i = any_valid && !spatz_is_tcdm && !tcdm_path_busy &&
                        (axi_outstanding_count < axi_count_t'(BeatWindow));
  assign fifo_data_i = {spatz_req_contiguous_i, spatz_req_bytes_i,
  assign fifo_data_i = {spatz_req_contiguous_i,
                        spatz_req_len_beats_i,
                        spatz_req_valid_i, spatz_req_chan_i};

  // Decode the immutable AXI FIFO head.
  assign lane_chan = fifo_data_o[NrPorts*RequestChannelWidthBits-1:0];
  assign lane_mask = fifo_data_o[NrPorts*RequestChannelWidthBits +: NrPorts];

  // All lanes of a beat belong to the same instruction, so pick the descriptor
  // of the lowest active lane.
  always_comb begin : proc_head_descriptor
    head_bytes      = '0;
    head_contiguous = 1'b0;
    for (int p = NrPorts-1; p >= 0; p--) begin
      if (lane_mask[p]) begin
        head_bytes      = lane_bytes[p];
        head_contiguous = lane_contiguous[p];
      end
    end
  end
  assign head_len_beats = fifo_data_o[
      NrPorts*RequestChannelWidthBits + NrPorts +: LenBeatsWidth];
  assign head_contiguous = fifo_data_o[
      NrPorts*RequestChannelWidthBits + NrPorts + LenBeatsWidth];

  assign axi_group_ready = fifo_ready_o && !tcdm_path_busy &&
      (axi_outstanding_count < axi_count_t'(BeatWindow));
  assign fifo_ready_i = fifo_valid_o && axi_request_accept;

  cc_stream_fifo_optimal_wrap #(
    .Depth       ( GroupFifoDepth ),
    .data_t      ( group_fifo_data_t ),
    .PrintInfo   ( 1'b0 )
  ) i_fifo_optimal_wrap (
    .clk_i        ( clk_i ),
    .rst_ni       ( rst_ni ),
    .clr_i        ( 1'b0 ),
    .flush_i      ( 1'b0 ),
    .usage_o      ( fifo_usage_o ),
    .valid_i      ( fifo_valid_i ),
    .ready_o      ( fifo_ready_o ),
    .data_i       ( fifo_data_i ),
    .valid_o      ( fifo_valid_o ),
    .ready_i      ( fifo_ready_i ),
    .data_o       ( fifo_data_o )
  );

  // AXI requests remain active after their FIFO entries are released.
  always_comb begin : proc_outstanding_state
    axi_active_count_d = axi_active_count_q;
    tcdm_active_count_d = tcdm_active_count_q;

    case ({axi_credit_take, axi_response_accept})
      2'b10: axi_active_count_d = axi_active_count_q + 1'b1;
      2'b01: axi_active_count_d = axi_active_count_q - 1'b1;
      default: ;
    endcase

    for (int p = 0; p < NrPorts; p++) begin
      case ({tcdm_request_accept[p], tcdm_rsp_i[p].p_valid})
        2'b10: tcdm_active_count_d[p] = tcdm_active_count_q[p] + 1'b1;
        2'b01: tcdm_active_count_d[p] = tcdm_active_count_q[p] - 1'b1;
        default: ;
      endcase
    end
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      axi_active_count_q <= '0;
      tcdm_active_count_q <= '{default: '0};
    end else begin
      axi_active_count_q <= axi_active_count_d;
      tcdm_active_count_q <= tcdm_active_count_d;
    end
  end

  for (genvar p = 0; p < NrPorts; p++) begin : gen_queue_ready
    assign spatz_req_ready_o[p] = spatz_is_tcdm ?
        (tcdm_rsp_i[p].q_ready && !axi_path_busy) : axi_group_ready;
  end

  spatz_join_req_t [NrPorts-1:0] spatz_join_slv_req;
  spatz_join_rsp_t [NrPorts-1:0] spatz_join_slv_rsp;
  for (genvar p = 0; p < NrPorts; p++) begin : gen_join_slv
    assign spatz_join_slv_req[p] = '{
      q:       lane_chan[p],
      q_valid: fifo_valid_o && !tcdm_path_busy && lane_mask[p]
    };
  end

  // Wide coalesced request/response between the lane joiner and converter.
  wide_req_t spatz_wide_req;
  wide_rsp_t spatz_wide_rsp;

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
      .narrow_req_i(spatz_join_slv_req),
      .narrow_rsp_o(spatz_join_slv_rsp),
      .wide_req_o  (spatz_wide_req),
      .wide_rsp_i  (spatz_wide_rsp),
      .write_busy_i    (write_busy),
      .rsp_mask_valid_o(read_rsp_mask_valid),
      .request_accept_o   (axi_request_accept),
      .write_beat_accept_o(axi_write_beat_accept),
      .response_accept_o  (axi_response_accept)
  );

  tcdm_to_axi #(
      .DataWidth    (WideDataWidth),
      .TcdmAddrWidth(AddrWidth),
      .AxiAddrWidth (AddrWidth),
      .MaxOutstanding(MaxOutstanding),
      .MaxWriteOutstanding(MaxWriteOutstanding),
      .MaxBurstLen  (MaxBurstBeats),
      .LenBeatsWidth(LenBeatsWidth),
      .tcdm_req_t   (wide_req_t),
      .tcdm_rsp_t   (wide_rsp_t),
      .axi_req_t    (axi_req_t),
      .axi_rsp_t    (axi_rsp_t),
      .axi_ar_chan_t(axi_ar_chan_t)
  ) i_tcdm_to_axi (
      .clk_i,
      .rst_ni,
      .tcdm_req_i(spatz_wide_req),
      .tcdm_rsp_o(spatz_wide_rsp),
      .contiguous_i(head_contiguous),
      .tcdm_read_rsp_ready_i(read_rsp_mask_valid),
      .len_beats_i(head_len_beats),
      .write_busy_o(write_busy),
      .axi_req_o (axi_req_o),
      .axi_rsp_i (axi_rsp_i)
  );

  assign vlsu_port_busy_o = any_valid || tcdm_path_busy || axi_path_busy;
  for (genvar p = 0; p < NrPorts; p++) begin : gen_req_steer
    assign tcdm_req_o[p].q_valid =
        spatz_req_valid_i[p] && spatz_is_tcdm && !axi_path_busy;
    assign tcdm_req_o[p].q.addr  = spatz_req_chan_i[p].addr[TcdmAddrWidth-1:0];
    assign tcdm_req_o[p].q.write = spatz_req_chan_i[p].write;
    assign tcdm_req_o[p].q.amo   = spatz_req_chan_i[p].amo;
    assign tcdm_req_o[p].q.data  = spatz_req_chan_i[p].data;
    assign tcdm_req_o[p].q.strb  = spatz_req_chan_i[p].strb;
    assign tcdm_req_o[p].q.user  = spatz_req_chan_i[p].user;
    assign tcdm_request_accept[p] = tcdm_req_o[p].q_valid && tcdm_rsp_i[p].q_ready;
  end

  for (genvar p = 0; p < NrPorts; p++) begin : gen_rsp_steer
    assign spatz_rsp_chan_o[p].data = (axi_active_count_q != '0) ? spatz_join_slv_rsp[p].p.data :
                                                                   tcdm_rsp_i[p].p.data;
    assign spatz_rsp_valid_o[p]     = (axi_active_count_q != '0) ? spatz_join_slv_rsp[p].p_valid :
                                                                   tcdm_rsp_i[p].p_valid;
  end

  for (genvar p = 0; p < NrPorts; p++) begin : gen_assert_rsp_mutex
    `ASSERT(SpatzWideBeatAligned_A, spatz_wide_req.q_valid |->
                      (spatz_wide_req.q.addr[5:0] == '0))
    // all ports have same target
    `ASSERT(SpatzPortMatchesGroupTarget_A,
            spatz_req_valid_i[p] |-> (is_tcdm_addr(spatz_req_chan_i[p].addr) == spatz_is_tcdm))
    // only 1 path can be active at a time, AXI or TCDM
    `ASSERT(SpatzRspMutex, !(tcdm_rsp_i[p].p_valid && spatz_join_slv_rsp[p].p_valid))
    `ASSERT(SpatzTcdmResponseWhileAxiActive_A,
            (axi_active_count_q != '0) |-> !tcdm_rsp_i[p].p_valid)
    // A burst-y group must carry a non-zero byte count.
    `ASSERT(SpatzFifoBurstBytes_A,
            (fifo_valid_o && head_contiguous) |-> (head_bytes != '0))
  end
endmodule
