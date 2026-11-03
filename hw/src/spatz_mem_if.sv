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
    // AXI transaction capacity handed to the converter; the beat window is
    // derived from it.
    parameter int unsigned                 MaxOutstanding   = 4,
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
    parameter type                         wide_rsp_t       = logic,
    // Derived parameter
    parameter int unsigned                 BurstLenWidth    = cc_pkg::cnt_width(MaxBurstBeats)
) (
    input  logic                            clk_i,
    input  logic                            rst_ni,
    input  logic            [AddrWidth-1:0] tcdm_addr_base_i,

    input  spatz_req_chan_t [  NrPorts-1:0] spatz_req_chan_i,
    input  logic            [  NrPorts-1:0] spatz_req_valid_i,
    output logic            [  NrPorts-1:0] spatz_req_ready_o,
    input  logic [NrPorts-1:0][BurstLenWidth-1:0] spatz_req_beats_left_i,
    input  logic            [  NrPorts-1:0] spatz_req_burst_mode_req_i,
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

  // The beat window is derived: `MaxOutstanding` bursts may each have
  // `MaxBurstBeats` beats in flight. This is the required capacity for the
  // lane masks and the beat credits.
  localparam int unsigned BeatWindow = MaxOutstanding * MaxBurstBeats;
  // Keep the issue FIFO at depth 2 so it stays a spill register: it is the
  // backpressure that keeps the VLSU beat stream in lockstep with the
  // converter's burst state (`beats_left_i`/address must match the expected
  // next beat). A deeper FIFO lets the source run ahead, and a beat the
  // converter declines to consume then blocks the burst it belongs to.
  localparam int unsigned GroupFifoDepth = 2;
  `ASSERT_INIT(NonzeroBeatWindow, (BeatWindow > 0))
  `ASSERT_INIT(NonzeroAxiTransactions, (MaxOutstanding > 0))
  // assume every VLSU port access same path, AXI or TCDM
  localparam logic [AddrWidth-1:0] TcdmBaseMask = {AddrWidth{1'b1}} << TcdmAddrWidth;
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
      NrPorts * (BurstLenWidth + 2 + RequestChannelWidthBits);
  typedef logic [GroupFifoDataWidthBits-1:0] group_fifo_data_t;

  typedef logic [cc_pkg::cnt_width(GroupFifoDepth)-1:0] cnt_t;
  cnt_t fifo_usage_o;
  typedef logic [cc_pkg::cnt_width(2 * BeatWindow)-1:0] axi_count_t;
  axi_count_t axi_active_count_d, axi_active_count_q;
  axi_count_t axi_fifo_count, axi_outstanding_count;
  typedef logic [cc_pkg::cnt_width(TcdmMaxOutstanding)-1:0] tcdm_count_t;
  tcdm_count_t [NrPorts-1:0] tcdm_active_count_d, tcdm_active_count_q;

  logic axi_request_fire, axi_response_fire;
  logic axi_response_ready;

  // Per-lane direct TCDM handshakes update the corresponding response count.
  logic [NrPorts-1:0] tcdm_request_fire;

  // FIFO stream handshake and complete group payload.
  logic fifo_valid_i, fifo_ready_o;
  logic fifo_valid_o, fifo_ready_i;
  group_fifo_data_t fifo_data_o;
  logic [GroupFifoDataWidthBits-1:0] fifo_data_i;

  logic [NrPorts*RequestChannelWidthBits-1:0] lane_chan_bits;
  spatz_req_chan_t [NrPorts-1:0] lane_chan;
  logic [NrPorts-1:0] lane_mask;
  logic [NrPorts-1:0][BurstLenWidth-1:0] lane_beats_left;
  logic [NrPorts-1:0] lane_burst_mode_req;
  // Reduced to what one AXI wide beat needs; named after the converter ports.
  logic [BurstLenWidth-1:0] beats_left;
  logic burst_mode_req;
  assign axi_fifo_count = axi_count_t'(fifo_usage_o) +
                          axi_count_t'(fifo_valid_o && (fifo_usage_o == '0));
  assign axi_outstanding_count = axi_fifo_count + axi_count_t'(axi_active_count_q);
  assign axi_path_busy = fifo_valid_o || (fifo_usage_o != '0) ||
                         (axi_active_count_q != '0);
  assign tcdm_path_busy = |tcdm_active_count_q;
  assign fifo_valid_i = any_valid && !spatz_is_tcdm && !tcdm_path_busy &&
                        (axi_outstanding_count < axi_count_t'(BeatWindow));
  assign fifo_data_i = {spatz_req_burst_mode_req_i, spatz_req_beats_left_i,
                        spatz_req_valid_i, spatz_req_chan_i};

  // Decode the immutable AXI FIFO head into its per-lane fields.
  assign lane_chan = fifo_data_o[NrPorts*RequestChannelWidthBits-1:0];
  assign lane_mask = fifo_data_o[NrPorts*RequestChannelWidthBits +: NrPorts];
  assign lane_beats_left = fifo_data_o[
      NrPorts*RequestChannelWidthBits + NrPorts +: NrPorts*BurstLenWidth];
  assign lane_burst_mode_req = fifo_data_o[
      NrPorts*RequestChannelWidthBits + NrPorts + NrPorts*BurstLenWidth +: NrPorts];

  always_comb begin : proc_beat_burst
    beats_left     = '0;
    for (int p = 0; p < NrPorts; p++) begin
      if (lane_mask[p]) begin
        // get max beats_left across ports, tail beats are masked by lane_mask
        if (lane_beats_left[p] > beats_left)
          beats_left = lane_beats_left[p];
      end
    end
  end
  // need all valid port to request burst
  assign burst_mode_req = |lane_mask && &(~lane_mask | lane_burst_mode_req);

  assign axi_group_ready = fifo_ready_o && !tcdm_path_busy &&
      (axi_outstanding_count < axi_count_t'(BeatWindow));
  assign fifo_ready_i = fifo_valid_o && axi_request_fire;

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
    for (int p = 0; p < NrPorts; p++) begin
      tcdm_active_count_d[p] = tcdm_active_count_q[p];
    end

    case ({axi_request_fire, axi_response_fire})
      2'b10: axi_active_count_d = axi_active_count_q + 1'b1;
      2'b01: axi_active_count_d = axi_active_count_q - 1'b1;
      default: ;
    endcase

    for (int p = 0; p < NrPorts; p++) begin
      case ({tcdm_request_fire[p], tcdm_rsp_i[p].p_valid})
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
      .response_ready_o(axi_response_ready),
      .request_fire_o (axi_request_fire),
      .response_fire_o(axi_response_fire)
  );

  tcdm_to_axi #(
      .DataWidth    (WideDataWidth),
      .TcdmAddrWidth(AddrWidth),
      .AxiAddrWidth (AddrWidth),
      .MaxOutstanding(MaxOutstanding),
      .MaxBurstLen  (MaxBurstBeats),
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
      .beats_left_i(beats_left),
      .burst_mode_req_i(burst_mode_req),
      .read_rsp_ready_i(axi_response_ready),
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
    assign tcdm_request_fire[p] = tcdm_req_o[p].q_valid && tcdm_rsp_i[p].q_ready;
  end

  for (genvar p = 0; p < NrPorts; p++) begin : gen_rsp_steer
    assign spatz_rsp_chan_o[p].data = (axi_active_count_q != '0) ? spatz_join_slv_rsp[p].p.data :
                                                                   tcdm_rsp_i[p].p.data;
    assign spatz_rsp_valid_o[p]     = (axi_active_count_q != '0) ? spatz_join_slv_rsp[p].p_valid :
                                                                   tcdm_rsp_i[p].p_valid;
  end

  for (genvar p = 0; p < NrPorts; p++) begin : gen_assert_rsp_mutex
    // all ports have same target
    `ASSERT(SpatzPortMatchesGroupTarget_A,
            spatz_req_valid_i[p] |-> (is_tcdm_addr(spatz_req_chan_i[p].addr) == spatz_is_tcdm))
    // only 1 path can be active at a time, AXI or TCDM
    `ASSERT(SpatzRspMutex, !(tcdm_rsp_i[p].p_valid && spatz_join_slv_rsp[p].p_valid))
    `ASSERT(SpatzTcdmResponseWhileAxiActive_A,
            (axi_active_count_q != '0) |-> !tcdm_rsp_i[p].p_valid)
    `ASSERT(SpatzFifoBurstMetadataCount_A,
            (fifo_valid_o && lane_mask[p] && lane_burst_mode_req[p]) |->
                (lane_beats_left[p] != '0))
    `ASSERT(SpatzLaneBurstModeAgrees_A, (lane_mask != '0) |->
                  ((lane_mask & lane_burst_mode_req) == '0) ||
                  ((lane_mask & lane_burst_mode_req) == lane_mask))
  end
endmodule
