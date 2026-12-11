// Copyright 2026 ETH Zurich and University of Bologna.
// Solderpad Hardware License, Version 0.51, see LICENSE for details.
// SPDX-License-Identifier: SHL-0.51

// Spatz memory interface for directing between TCDM and AXI path.
// Supports `NumVlsu` independent VLSU port groups with per-VLSU TCDM
// passthrough and one shared AXI backend serialized in dispatch order.

`include "common_cells/registers.svh"
`include "common_cells/assertions.svh"

module spatz_mem_if #(
    parameter  int unsigned                 NumVlsu             = 1,
    parameter  int unsigned                 NrPorts             = 8,
    parameter  int unsigned                 DataWidth           = 64,
    parameter  int unsigned                 AddrWidth           = 48,
    parameter  int unsigned                 TcdmAddrWidth       = 12,
    parameter  int unsigned                 WideDataWidth       = 512,
    parameter  int unsigned                 TcdmUserWidth       = 1,
    // Width of the remaining-byte descriptor produced by the source.
    parameter  int unsigned                 BytesWidth          = 10,
    // Depth of the program-order AXI dispatch queue when NumVlsu > 1.
    parameter  int unsigned                 AxiOrderDepth       = 8,
    // AXI transaction capacity handed to the converter; the beat window is
    // derived from it.
    parameter  int unsigned                 MaxReadOutstanding  = 4,
    // Write bursts the converter may keep in flight (AW FIFO depth). Bounded
    // by the AXI endpoint's write-transaction cap.
    parameter  int unsigned                 MaxWriteOutstanding = 2,
    parameter  int unsigned                 MaxBurstBeats       = 64,
    // Per-port TCDM request limit, matching the VLSU's ROB depth.
    parameter  int unsigned                 TcdmMaxOutstanding  = 4,
    parameter  bit                          TCDMAliasEnable     = 1'b0,
    parameter  logic        [AddrWidth-1:0] TCDMAliasStart      = '0,
    parameter  type                         spatz_req_chan_t    = logic,
    parameter  type                         spatz_rsp_chan_t    = logic,
    parameter  type                         tcdm_req_t          = logic,
    parameter  type                         tcdm_rsp_t          = logic,
    parameter  type                         axi_req_t           = logic,
    parameter  type                         axi_rsp_t           = logic,
    parameter  type                         axi_ar_chan_t       = logic,
    parameter  type                         wide_req_t          = logic,
    parameter  type                         wide_rsp_t          = logic,
    // Derived parameters
    localparam int unsigned                 TotalPorts          = NumVlsu * NrPorts,
    localparam int unsigned                 VlsuIdWidth         = cc_pkg::idx_width(NumVlsu)
) (
    input logic                 clk_i,
    input logic                 rst_ni,
    input logic [AddrWidth-1:0] tcdm_addr_base_i,

    input  spatz_req_chan_t [ TotalPorts-1:0]                 spatz_req_chan_i,
    input  logic            [ TotalPorts-1:0]                 spatz_req_valid_i,
    output logic            [ TotalPorts-1:0]                 spatz_req_ready_o,
    // Burst metadata from VLSU(s): len_bytes, contiguous, and group last
    input  logic            [    NumVlsu-1:0][BytesWidth-1:0] spatz_req_len_bytes_i,
    input  logic            [    NumVlsu-1:0]                 spatz_req_contiguous_i,
    input  logic            [    NumVlsu-1:0]                 spatz_req_last_i,
    // Program-order AXI dispatch stream (ignored when NumVlsu == 1)
    input  logic                                              axi_order_valid_i,
    input  logic            [VlsuIdWidth-1:0]                 axi_order_id_i,
    output logic                                              axi_order_ready_o,
    output spatz_rsp_chan_t [ TotalPorts-1:0]                 spatz_rsp_chan_o,
    output logic            [ TotalPorts-1:0]                 spatz_rsp_valid_o,

    output tcdm_req_t [TotalPorts-1:0] tcdm_req_o,
    input  tcdm_rsp_t [TotalPorts-1:0] tcdm_rsp_i,

    output axi_req_t axi_req_o,
    input  axi_rsp_t axi_rsp_i,
    // signal for memory fence to stall until in-flight transactions finished
    output logic     vlsu_port_busy_o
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
  // depth i_axi_req + i_spatz_narrow_join
  localparam int unsigned AxiInflightWidth = cc_pkg::cnt_width(BeatWindow + 2);

  typedef logic [VlsuIdWidth-1:0] vlsu_id_t;

  // assume every VLSU port access same path, AXI or TCDM
  localparam logic [AddrWidth-1:0] TcdmBaseMask =
      ({AddrWidth{1'b1}} >> TcdmAddrWidth) << TcdmAddrWidth;
  function automatic logic is_tcdm_addr(logic [AddrWidth-1:0] addr);
    return ((addr & TcdmBaseMask) == (tcdm_addr_base_i & TcdmBaseMask))
        || (TCDMAliasEnable && ((addr & TcdmBaseMask) == (TCDMAliasStart & TcdmBaseMask)));
  endfunction

  //////////////////////
  // AXI request FIFO //
  //////////////////////

  localparam int unsigned RequestChannelWidthBits = $bits(spatz_req_chan_t);
  localparam int unsigned GroupFifoDataWidthBits =
      NrPorts * (1 + RequestChannelWidthBits) + BytesWidth + 2;
  typedef logic [GroupFifoDataWidthBits-1:0] group_data_t;
  typedef logic [cc_pkg::cnt_width(TcdmMaxOutstanding)-1:0] tcdm_count_t;

  logic axi_request_accept, axi_write_beat_accept, axi_response_accept;
  logic               read_rsp_mask_valid;
  // write_busy includes pending AXI B responses (for FENCE and R/W ordering)
  // write_w_busy includes only the active W stream
  logic               write_busy;
  logic               write_w_busy;
  logic               realign_busy;
  logic               axi_data_busy;
  logic               axi_path_busy;

  // per VLSU routing signals
  logic [NumVlsu-1:0] any_valid;
  logic [NumVlsu-1:0] spatz_is_tcdm;
  logic [NumVlsu-1:0] tcdm_path_busy;
  logic [NumVlsu-1:0] vlsu_axi_idle;
  logic [NumVlsu-1:0] axi_group_ready;

  // AXI req
  logic [NumVlsu-1:0] spatz_axi_req_valid_d, spatz_axi_req_ready_d;
  logic [NumVlsu-1:0] spatz_axi_req_valid_q, spatz_axi_req_ready_q;
  group_data_t [NumVlsu-1:0] spatz_axi_req_d, spatz_axi_req_q;
  spatz_req_chan_t [NumVlsu-1:0][NrPorts-1:0] spatz_req;
  logic            [NumVlsu-1:0][NrPorts-1:0] spatz_req_valid;
  // AXI rsp
  tcdm_rsp_t       [NumVlsu-1:0][NrPorts-1:0] tcdm_rsp;
  logic            [NumVlsu-1:0][NrPorts-1:0] axi_rsp_valid;

  group_data_t                                axi_req_mux_data;
  logic                                       axi_req_mux_valid;
  vlsu_id_t req_owner, rsp_owner, axi_rsp_owner;
  logic rsp_owner_valid, rsp_owner_ready;

  spatz_join_req_t [   NrPorts-1:0] spatz_join_slv_req;
  spatz_join_rsp_t [   NrPorts-1:0] spatz_join_slv_rsp;

  spatz_req_chan_t [   NrPorts-1:0] lane_chan;
  logic            [   NrPorts-1:0] lane_mask;
  logic            [BytesWidth-1:0] head_len_bytes;
  logic                             head_contiguous;
  logic                             head_last;

  assign lane_chan = axi_req_mux_data[NrPorts*RequestChannelWidthBits-1:0];
  assign lane_mask = axi_req_mux_data[NrPorts*RequestChannelWidthBits+:NrPorts];
  assign head_contiguous = axi_req_mux_data[NrPorts*RequestChannelWidthBits+NrPorts];
  assign head_last = axi_req_mux_data[NrPorts*RequestChannelWidthBits+NrPorts+1];
  assign head_len_bytes = axi_req_mux_data[NrPorts*RequestChannelWidthBits+NrPorts+2+:BytesWidth];
  //////////////////////////////////////////////
  // Per-VLSU TCDM passthrough and AXI FIFO
  //////////////////////////////////////////////
  for (genvar fu = 0; fu < NumVlsu; fu++) begin : gen_vlsu_if
    tcdm_count_t [NrPorts-1:0] tcdm_active_count_d, tcdm_active_count_q;
    logic [         NrPorts-1:0] tcdm_request_accept;
    logic [AxiInflightWidth-1:0] vlsu_axi_inflight_cnt;
    logic                        axi_req_accept;
    logic                        axi_beat_done;
    logic                        axi_cnt_en;
    logic                        axi_cnt_down;

    assign spatz_req[fu]       = spatz_req_chan_i[fu*NrPorts+:NrPorts];
    assign spatz_req_valid[fu] = spatz_req_valid_i[fu*NrPorts+:NrPorts];
    assign tcdm_rsp[fu]        = tcdm_rsp_i[fu*NrPorts+:NrPorts];
    assign any_valid[fu]       = |spatz_req_valid[fu];

    always_comb begin : proc_destination_decode
      spatz_is_tcdm[fu] = 1'b0;
      for (int p = NrPorts - 1; p >= 0; p--) begin
        if (spatz_req_valid[fu][p]) begin
          spatz_is_tcdm[fu] = is_tcdm_addr(spatz_req[fu][p].addr);
        end
      end
    end

    assign tcdm_path_busy[fu] = |tcdm_active_count_q;

    always_comb begin : proc_outstanding_state
      tcdm_active_count_d = tcdm_active_count_q;
      for (int p = 0; p < NrPorts; p++) begin
        case ({
          tcdm_request_accept[p], tcdm_rsp[fu][p].p_valid
        })
          2'b10:   tcdm_active_count_d[p] = tcdm_active_count_q[p] + 1'b1;
          2'b01:   tcdm_active_count_d[p] = tcdm_active_count_q[p] - 1'b1;
          default: ;
        endcase
      end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
      if (!rst_ni) tcdm_active_count_q <= '{default: '0};
      else tcdm_active_count_q <= tcdm_active_count_d;
    end

    assign spatz_axi_req_d[fu] = {
      spatz_req_len_bytes_i[fu],
      spatz_req_last_i[fu],
      spatz_req_contiguous_i[fu],
      spatz_req_valid[fu],
      spatz_req[fu]
    };
    assign spatz_axi_req_valid_d[fu] = any_valid[fu] && !spatz_is_tcdm[fu] && !tcdm_path_busy[fu];

    cc_spill_register #(
        .data_t(group_data_t)
    ) i_axi_req (
        .clk_i  (clk_i),
        .rst_ni (rst_ni),
        .clr_i  (1'b0),
        .valid_i(spatz_axi_req_valid_d[fu]),
        .ready_o(spatz_axi_req_ready_d[fu]),
        .data_i (spatz_axi_req_d[fu]),
        .valid_o(spatz_axi_req_valid_q[fu]),
        .ready_i(spatz_axi_req_ready_q[fu]),
        .data_o (spatz_axi_req_q[fu])
    );

    // Track per-VLSU AXI beats in flight so one VLSU on AXI never blocks
    // another VLSU from issuing to TCDM.
    assign axi_req_accept = spatz_axi_req_valid_d[fu] && spatz_axi_req_ready_d[fu];
    assign axi_beat_done = (axi_write_beat_accept && (req_owner == vlsu_id_t'(fu))) ||
                           (axi_response_accept && (rsp_owner == vlsu_id_t'(fu)));
    assign axi_cnt_en = axi_req_accept ^ axi_beat_done;
    assign axi_cnt_down = axi_beat_done && !axi_req_accept;
    assign vlsu_axi_idle[fu] = (vlsu_axi_inflight_cnt == '0);

    cc_counter #(
        .Width         (AxiInflightWidth),
        .StickyOverflow(1'b0)
    ) i_vlsu_axi_inflight (
        .clk_i     (clk_i),
        .rst_ni    (rst_ni),
        .clr_i     (1'b0),
        .en_i      (axi_cnt_en),
        .load_i    (1'b0),
        .down_i    (axi_cnt_down),
        .d_i       ('0),
        .q_o       (vlsu_axi_inflight_cnt),
        .overflow_o(  /* unused */)
    );

    assign axi_group_ready[fu] = spatz_axi_req_ready_d[fu] && !tcdm_path_busy[fu];

    for (genvar p = 0; p < NrPorts; p++) begin : gen_port_steer
      assign spatz_req_ready_o[fu*NrPorts + p] = spatz_is_tcdm[fu] ?
          (tcdm_rsp[fu][p].q_ready && vlsu_axi_idle[fu]) : axi_group_ready[fu];

      assign tcdm_req_o[fu*NrPorts + p].q_valid =
          spatz_req_valid[fu][p] && spatz_is_tcdm[fu] && vlsu_axi_idle[fu];
      assign tcdm_req_o[fu*NrPorts+p].q.addr = spatz_req[fu][p].addr[TcdmAddrWidth-1:0];
      assign tcdm_req_o[fu*NrPorts+p].q.write = spatz_req[fu][p].write;
      assign tcdm_req_o[fu*NrPorts+p].q.amo = spatz_req[fu][p].amo;
      assign tcdm_req_o[fu*NrPorts+p].q.data = spatz_req[fu][p].data;
      assign tcdm_req_o[fu*NrPorts+p].q.strb = spatz_req[fu][p].strb;
      assign tcdm_req_o[fu*NrPorts+p].q.user = spatz_req[fu][p].user;
      assign tcdm_request_accept[p] = tcdm_req_o[fu*NrPorts+p].q_valid && tcdm_rsp[fu][p].q_ready;

      assign spatz_rsp_chan_o[fu*NrPorts + p].data = axi_rsp_valid[fu][p] ?
          spatz_join_slv_rsp[p].p.data : tcdm_rsp[fu][p].p.data;
      assign spatz_rsp_valid_o[fu*NrPorts + p] = axi_rsp_valid[fu][p] ?
          1'b1 : tcdm_rsp[fu][p].p_valid;
    end
  end

  //////////////////////////////////////////////
  // Shared AXI arbitration and lane join
  //////////////////////////////////////////////

  logic axi_order_valid;
  if (NumVlsu > 1) begin : gen_axi_arb
    logic axi_order_ready;
    // Pop program-order lock at the instruction's last beat so consecutive
    // same-direction ops pipeline without draining.
    assign axi_order_ready = axi_req_mux_valid && head_last && axi_request_accept;

    cc_stream_fifo_optimal_wrap #(
        .Depth (AxiOrderDepth),
        .data_t(vlsu_id_t)
    ) i_axi_order_fifo (
        .clk_i  (clk_i),
        .rst_ni (rst_ni),
        .clr_i  (1'b0),
        .flush_i(1'b0),
        .usage_o(  /* unused */),
        .data_i (axi_order_id_i),
        .valid_i(axi_order_valid_i),
        .ready_o(axi_order_ready_o),
        .data_o (req_owner),
        .valid_o(axi_order_valid),
        .ready_i(axi_order_ready)
    );

    cc_stream_mux #(
        .data_t(group_data_t),
        .NumInp(NumVlsu)
    ) i_axi_req_mux (
        .inp_data_i (spatz_axi_req_q),
        .inp_valid_i(spatz_axi_req_valid_q & {NumVlsu{axi_order_valid}}),
        .inp_ready_o(spatz_axi_req_ready_q),
        .inp_sel_i  (req_owner),
        .oup_data_o (axi_req_mux_data),
        .oup_valid_o(axi_req_mux_valid),
        .oup_ready_i(axi_request_accept)
    );

    // This is in sync with tcdm_narrow_join's i_rsp_mask_fifo
    cc_stream_fifo_optimal_wrap #(
        .Depth (BeatWindow),
        .data_t(vlsu_id_t)
    ) i_rsp_owner_fifo (
        .clk_i  (clk_i),
        .rst_ni (rst_ni),
        .clr_i  (1'b0),
        .flush_i(1'b0),
        .usage_o(  /* unused */),
        .data_i (req_owner),
        .valid_i(axi_request_accept && !axi_write_beat_accept),
        .ready_o(rsp_owner_ready),
        .data_o (rsp_owner),
        .valid_o(rsp_owner_valid),
        .ready_i(axi_response_accept)
    );

    // AXI write use req_owner directly, AXI read use rsp_owner
    assign axi_rsp_owner = axi_write_beat_accept ? req_owner : rsp_owner;

    for (genvar fu = 0; fu < NumVlsu; fu++) begin : gen_axi_rsp_steer
      for (genvar p = 0; p < NrPorts; p++) begin : gen_axi_rsp_port
        assign axi_rsp_valid[fu][p] =
            spatz_join_slv_rsp[p].p_valid && (axi_rsp_owner == vlsu_id_t'(fu));
      end
    end

    // These assertions make sure that i_rsp_owner_fifo and tcdm_narrow_join's
    // i_rsp_mask_fifo stays in sync, because backpressure logic is handled by
    // i_rsp_mask_fifo and not repeated here
    `ASSERT(RspOwnerReady_A, (axi_request_accept && !axi_write_beat_accept) |-> rsp_owner_ready)
    `ASSERT(RspOwnerValid_A, axi_response_accept |-> rsp_owner_valid)
  end else begin : gen_axi_single
    assign axi_order_ready_o        = 1'b1;
    assign axi_order_valid          = 1'b0;
    assign req_owner                = '0;
    assign rsp_owner                = '0;
    assign axi_rsp_owner            = '0;
    assign rsp_owner_valid          = 1'b0;
    assign rsp_owner_ready          = 1'b1;
    assign axi_req_mux_valid        = spatz_axi_req_valid_q[0];
    assign axi_req_mux_data         = spatz_axi_req_q[0];
    assign spatz_axi_req_ready_q[0] = spatz_axi_req_valid_q[0] && axi_request_accept;
    for (genvar p = 0; p < NrPorts; p++) begin : gen_axi_rsp_port
      assign axi_rsp_valid[0][p] = spatz_join_slv_rsp[p].p_valid;
    end
  end

  for (genvar p = 0; p < NrPorts; p++) begin : gen_join_slv
    assign spatz_join_slv_req[p] = '{q: lane_chan[p], q_valid: axi_req_mux_valid && lane_mask[p]};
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
    for (int p = 0; p < NrPorts; p++) if (lane_mask[p]) last_lane = p;
  end

  always_comb begin : proc_realign_len
    realign_len_bytes = head_len_bytes;
    if (!head_contiguous) realign_len_bytes = head_len_bytes + (last_lane * 8);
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
      .up_contiguous_i(head_contiguous),
      .up_last_i(head_last),  // used for assertion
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


  assign axi_data_busy = (|spatz_axi_req_valid_q) || write_w_busy || realign_busy ||
                         read_rsp_mask_valid;
  assign axi_path_busy = axi_data_busy || write_busy;
  assign vlsu_port_busy_o = (|any_valid) || (|tcdm_path_busy) || axi_path_busy || axi_order_valid;

  ////////////////
  // Assertions //
  ////////////////

  `ASSERT_INIT(NonzeroBeatWindow, (BeatWindow > 0))
  `ASSERT_INIT(NonzeroAxiTransactions, (MaxReadOutstanding > 0))
  `ASSERT_INIT(NonzeroNumVlsu, (NumVlsu > 0))

  // Request is aligned to 512b
  `ASSERT(SpatzWideBeatAligned_A,
          spatz_wide_req.q_valid && head_contiguous |-> (spatz_wide_req.q.addr[$clog2(DataWidth)
          -1:0] == '0))
  // A group must carry a non-zero remaining-byte count.
  `ASSERT(SpatzFifoBurstBytes_A, axi_req_mux_valid |-> (head_len_bytes != '0))

  for (genvar fu = 0; fu < NumVlsu; fu++) begin : gen_assert_vlsu
    for (genvar p = 0; p < NrPorts; p++) begin : gen_assert_rsp_mutex
      // all ports in one VLSU group have same target
      `ASSERT(SpatzPortMatchesGroupTarget_A,
              spatz_req_valid[fu][p] |-> (is_tcdm_addr(spatz_req[fu][p].addr) == spatz_is_tcdm[fu]))
      // only 1 path can be active at a time per VLSU, AXI or TCDM
      `ASSERT(SpatzRspMutex, !(tcdm_rsp[fu][p].p_valid && axi_rsp_valid[fu][p]))
    end
  end
endmodule
