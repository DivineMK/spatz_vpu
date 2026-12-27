// Copyright 2026 ETH Zurich and University of Bologna.
// Solderpad Hardware License, Version 0.51, see LICENSE for details.
// SPDX-License-Identifier: SHL-0.51

// Routes per-VLSU requests to TCDM passthrough or to a single serialized
// AXI path into spatz_axi_if, maintaining per-VLSU ordering

`include "common_cells/registers.svh"
`include "common_cells/assertions.svh"

module spatz_mem_demux #(
    parameter  int unsigned                 NumVlsu            = 1,
    parameter  int unsigned                 NrPorts            = 8,
    parameter  int unsigned                 DataWidth          = 64,
    parameter  int unsigned                 AddrWidth          = 48,
    parameter  int unsigned                 TcdmAddrWidth      = 12,
    parameter  int unsigned                 TcdmUserWidth      = 1,
    // Width of the remaining-byte descriptor produced by the source.
    parameter  int unsigned                 BytesWidth         = 10,
    // Depth of the program-order AXI dispatch queue when NumVlsu > 1.
    parameter  int unsigned                 AxiOrderDepth      = 8,
    // AXI transaction capacity handed to the converter; the beat window is
    // derived from it.
    parameter  int unsigned                 MaxReadOutstanding = 4,
    parameter  int unsigned                 MaxBurstBeats      = 64,
    // Per-port TCDM request limit, matching the VLSU's ROB depth.
    parameter  int unsigned                 TcdmMaxOutstanding = 4,
    parameter  bit                          TCDMAliasEnable    = 1'b0,
    parameter  logic        [AddrWidth-1:0] TCDMAliasStart     = '0,
    parameter  type                         spatz_req_chan_t   = logic,
    parameter  type                         spatz_rsp_chan_t   = logic,
    parameter  type                         tcdm_req_t           = logic,
    parameter  type                         tcdm_rsp_t           = logic,
    parameter  type                         spatz_axi_req_chan_t = logic,
    parameter  type                         spatz_axi_req_t      = logic,
    parameter  type                         spatz_axi_rsp_t      = logic,
    // Derived parameters
    localparam int unsigned                 TotalPorts         = NumVlsu * NrPorts,
    localparam int unsigned                 VlsuIdWidth        = cc_pkg::idx_width(NumVlsu)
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
    input  logic            [ TotalPorts-1:0]                 spatz_rsp_ready_i,

    output tcdm_req_t [TotalPorts-1:0] tcdm_req_o,
    input  tcdm_rsp_t [TotalPorts-1:0] tcdm_rsp_i,

    // AXI group stream towards spatz_axi_if
    output spatz_axi_req_t axi_req_o,
    input  spatz_axi_rsp_t axi_rsp_i,
    // signal for memory fence to stall until in-flight transactions finished
    output logic           vlsu_port_busy_o
);

  localparam int unsigned BeatWindow = MaxReadOutstanding * MaxBurstBeats;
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

  typedef logic [cc_pkg::cnt_width(TcdmMaxOutstanding)-1:0] tcdm_count_t;

  // per VLSU routing signals
  logic [NumVlsu-1:0] any_valid;
  logic [NumVlsu-1:0] spatz_is_tcdm;
  logic [NumVlsu-1:0] tcdm_path_busy;
  logic [NumVlsu-1:0] vlsu_axi_idle;
  logic [NumVlsu-1:0] axi_group_ready;

  // AXI req
  logic                [NumVlsu-1:0]              spatz_axi_req_valid_d, spatz_axi_req_ready_d;
  logic                [NumVlsu-1:0]              spatz_axi_req_valid_q, spatz_axi_req_ready_q;
  spatz_axi_req_chan_t [NumVlsu-1:0]              spatz_axi_req_d, spatz_axi_req_q;
  spatz_req_chan_t     [NumVlsu-1:0][NrPorts-1:0] spatz_req;
  logic                [NumVlsu-1:0][NrPorts-1:0] spatz_req_valid;
  // AXI rsp
  tcdm_rsp_t           [NumVlsu-1:0][NrPorts-1:0] tcdm_rsp;
  logic                [NumVlsu-1:0][NrPorts-1:0] axi_rsp_valid;
  logic                [NumVlsu-1:0][NrPorts-1:0] spatz_rsp_ready;

  // signal to hold req_valid when the VLSU rsp_ready deasserts before
  // TCDM accept the req
  logic                [NumVlsu-1:0][NrPorts-1:0] tcdm_req_pending_d;
  logic                [NumVlsu-1:0][NrPorts-1:0] tcdm_req_pending_q;
  `FF(tcdm_req_pending_q, tcdm_req_pending_d, '0)

  spatz_axi_req_chan_t                            axi_req_mux_data;
  logic                                           axi_req_mux_valid;
  logic                                           axi_req_is_write;
  logic                                           axi_req_mux_accept;
  logic                                           axi_write_beat_accept;
  logic                                           axi_read_rsp_accept;
  vlsu_id_t req_owner, rsp_owner;
  logic rsp_owner_valid, rsp_owner_ready;

  // Every active lane in a VLSU group carries the same write direction.
  always_comb begin : proc_axi_req_is_write
    axi_req_is_write = 1'b0;
    for (int p = 0; p < NrPorts; p++) begin
      axi_req_is_write |= axi_req_mux_data.mask[p] && axi_req_mux_data.chan[p].write;
    end
  end

  assign axi_req_mux_accept    = axi_req_mux_valid && axi_rsp_i.q_ready;
  assign axi_write_beat_accept = axi_req_mux_accept && axi_req_is_write;
  assign axi_read_rsp_accept   = |axi_rsp_i.p_valid;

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
    logic [         NrPorts-1:0] tcdm_rsp_ready;

    assign spatz_req[fu]       = spatz_req_chan_i[fu*NrPorts+:NrPorts];
    assign spatz_req_valid[fu] = spatz_req_valid_i[fu*NrPorts+:NrPorts];
    assign tcdm_rsp[fu]        = tcdm_rsp_i[fu*NrPorts+:NrPorts];
    assign spatz_rsp_ready[fu] = spatz_rsp_ready_i[fu*NrPorts+:NrPorts];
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

    assign spatz_axi_req_d[fu] = '{
      chan:       spatz_req[fu],
      mask:       spatz_req_valid[fu],
      len_bytes:  spatz_req_len_bytes_i[fu],
      contiguous: spatz_req_contiguous_i[fu],
      last:       spatz_req_last_i[fu]
    };
    assign spatz_axi_req_valid_d[fu] = any_valid[fu] && !spatz_is_tcdm[fu] && !tcdm_path_busy[fu];

    cc_spill_register #(
        .data_t(spatz_axi_req_chan_t)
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
                           (axi_read_rsp_accept && (rsp_owner == vlsu_id_t'(fu)));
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
      // TCDM interface has no rsp_ready so we need to apply backpressure on
      // req side (VLSU)
      logic tcdm_req_allowed;
      logic tcdm_req_valid;
      // write do not have rsp so always ready
      assign tcdm_rsp_ready[p] = spatz_req[fu][p].write || spatz_rsp_ready[fu][p];
      // a req is issued but not yet accepted
      assign tcdm_req_pending_d[fu][p] = tcdm_req_valid && !tcdm_rsp[fu][p].q_ready;
      assign tcdm_req_allowed = tcdm_rsp_ready[p] || tcdm_req_pending_q[fu][p];
      assign tcdm_req_valid =
          spatz_req_valid[fu][p] && spatz_is_tcdm[fu] && vlsu_axi_idle[fu] &&
          tcdm_req_allowed;
      assign spatz_req_ready_o[fu*NrPorts + p] = spatz_is_tcdm[fu] ?
          (tcdm_rsp[fu][p].q_ready && vlsu_axi_idle[fu] && tcdm_req_allowed) :
          axi_group_ready[fu];

      assign tcdm_req_o[fu*NrPorts + p].q_valid = tcdm_req_valid;
      assign tcdm_req_o[fu*NrPorts+p].q.addr = spatz_req[fu][p].addr[TcdmAddrWidth-1:0];
      assign tcdm_req_o[fu*NrPorts+p].q.write = spatz_req[fu][p].write;
      assign tcdm_req_o[fu*NrPorts+p].q.amo = spatz_req[fu][p].amo;
      assign tcdm_req_o[fu*NrPorts+p].q.data = spatz_req[fu][p].data;
      assign tcdm_req_o[fu*NrPorts+p].q.strb = spatz_req[fu][p].strb;
      assign tcdm_req_o[fu*NrPorts+p].q.user = spatz_req[fu][p].user;
      assign tcdm_request_accept[p] = tcdm_req_o[fu*NrPorts+p].q_valid && tcdm_rsp[fu][p].q_ready;

      assign spatz_rsp_chan_o[fu*NrPorts + p].data = axi_rsp_valid[fu][p] ?
          axi_rsp_i.p[p].data : tcdm_rsp[fu][p].p.data;
      assign spatz_rsp_valid_o[fu*NrPorts + p] = axi_rsp_valid[fu][p] ?
          1'b1 : tcdm_rsp[fu][p].p_valid;
    end
  end

  //////////////////////////////////////////////
  // Per-core AXI dispatch arbitration
  //////////////////////////////////////////////

  logic axi_order_valid;
  if (NumVlsu > 1) begin : gen_axi_arb
    logic axi_order_ready;
    // Pop program-order lock at the instruction's last beat so consecutive
    // same-direction ops pipeline without draining.
    assign axi_order_ready = axi_req_mux_accept && axi_req_mux_data.last;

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
        .data_t(spatz_axi_req_chan_t),
        .NumInp(NumVlsu)
    ) i_axi_req_mux (
        .inp_data_i (spatz_axi_req_q),
        .inp_valid_i(spatz_axi_req_valid_q & {NumVlsu{axi_order_valid}}),
        .inp_ready_o(spatz_axi_req_ready_q),
        .inp_sel_i  (req_owner),
        .oup_data_o (axi_req_mux_data),
        .oup_valid_o(axi_req_mux_valid),
        .oup_ready_i(axi_rsp_i.q_ready)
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
        .valid_i(axi_req_mux_accept && !axi_req_is_write),
        .ready_o(rsp_owner_ready),
        .data_o (rsp_owner),
        .valid_o(rsp_owner_valid),
        .ready_i(axi_read_rsp_accept)
    );

    // Write acks are generated locally at accept (req_owner); p_valid is reads only (rsp_owner).
    for (genvar fu = 0; fu < NumVlsu; fu++) begin : gen_axi_rsp_steer
      for (genvar p = 0; p < NrPorts; p++) begin : gen_axi_rsp_port
        assign axi_rsp_valid[fu][p] =
            (axi_write_beat_accept && axi_req_mux_data.mask[p] &&
             (req_owner == vlsu_id_t'(fu))) ||
            (axi_rsp_i.p_valid[p] && (rsp_owner == vlsu_id_t'(fu)));
      end
    end

    // These assertions make sure that i_rsp_owner_fifo and tcdm_narrow_join's
    // i_rsp_mask_fifo stays in sync, because backpressure logic is handled by
    // i_rsp_mask_fifo and not repeated here
    `ASSERT(RspOwnerReady_A,
            (axi_req_mux_accept && !axi_req_is_write) |-> rsp_owner_ready)
    `ASSERT(RspOwnerValid_A, axi_read_rsp_accept |-> rsp_owner_valid)
  end else begin : gen_axi_single
    assign axi_order_ready_o        = 1'b1;
    assign axi_order_valid          = 1'b0;
    assign req_owner                = '0;
    assign rsp_owner                = '0;
    assign rsp_owner_valid          = 1'b0;
    assign rsp_owner_ready          = 1'b1;
    assign axi_req_mux_valid        = spatz_axi_req_valid_q[0];
    assign axi_req_mux_data         = spatz_axi_req_q[0];
    assign spatz_axi_req_ready_q[0] = axi_req_mux_accept;
    for (genvar p = 0; p < NrPorts; p++) begin : gen_axi_rsp_port
      assign axi_rsp_valid[0][p] =
          (axi_write_beat_accept && axi_req_mux_data.mask[p]) || axi_rsp_i.p_valid[p];
    end
  end

  assign axi_req_o = '{
      q:       axi_req_mux_data,
      q_valid: axi_req_mux_valid,
      p_ready: spatz_rsp_ready[rsp_owner]
  };

  assign vlsu_port_busy_o = (|any_valid) || (|tcdm_path_busy) ||
                            (|spatz_axi_req_valid_q) || axi_rsp_i.busy || axi_order_valid;

  ////////////////
  // Assertions //
  ////////////////

  `ASSERT_INIT(NonzeroBeatWindow, (BeatWindow > 0))
  `ASSERT_INIT(NonzeroAxiTransactions, (MaxReadOutstanding > 0))
  `ASSERT_INIT(NonzeroNumVlsu, (NumVlsu > 0))

  // A group must carry a non-zero remaining-byte count.
  `ASSERT(SpatzFifoBurstBytes_A, axi_req_mux_valid |-> (axi_req_mux_data.len_bytes != '0))

  for (genvar fu = 0; fu < NumVlsu; fu++) begin : gen_assert_vlsu
    for (genvar p = 0; p < NrPorts; p++) begin : gen_assert_rsp_mutex
      // all ports in one VLSU group have same target
      `ASSERT(SpatzPortMatchesGroupTarget_A,
              spatz_req_valid[fu][p] |-> (is_tcdm_addr(spatz_req[fu][p].addr) == spatz_is_tcdm[fu]))
      // only 1 path can be active at a time per VLSU, AXI or TCDM
      `ASSERT(SpatzRspMutex, !(tcdm_rsp[fu][p].p_valid && axi_rsp_valid[fu][p]))
      // requires the upstream request/route staying valid until TCDM accept
      `ASSERT(TcdmPendingStable_A,
              tcdm_req_pending_q[fu][p] |->
                  (spatz_req_valid[fu][p] && spatz_is_tcdm[fu] && vlsu_axi_idle[fu]))
    end
  end
endmodule
