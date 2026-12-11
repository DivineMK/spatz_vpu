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
    // Width of the remaining-byte descriptor produced by the source.
    parameter int unsigned                 BytesWidth       = 10,
    // AXI transaction capacity handed to the converter; the beat window is
    // derived from it.
    parameter int unsigned                 MaxReadOutstanding   = 4,
    // Write bursts the converter may keep in flight (AW FIFO depth). Bounded
    // by the AXI endpoint's write-transaction cap.
    parameter int unsigned                 MaxWriteOutstanding = 2,
    parameter int unsigned                 MaxBurstBeats    = 64,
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
    // burst metadata from VLSU: len_bytes and contiguous
    input  logic           [BytesWidth-1:0] spatz_req_len_bytes_i,
    input  logic                            spatz_req_contiguous_i,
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

  localparam int unsigned BeatWindow = MaxReadOutstanding * MaxBurstBeats;
  localparam int unsigned LenBeatsWidth = cc_pkg::cnt_width(MaxBurstBeats);
  // assume every VLSU port access same path, AXI or TCDM
  localparam logic [AddrWidth-1:0] TcdmBaseMask =
      ({AddrWidth{1'b1}} >> TcdmAddrWidth) << TcdmAddrWidth;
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

  logic any_valid;
  logic axi_group_ready;
  logic axi_path_busy;
  logic tcdm_path_busy;
  assign any_valid = |spatz_req_valid_i;

  //////////////////////
  // AXI request FIFO //
  //////////////////////

  localparam int unsigned RequestChannelWidthBits = $bits(spatz_req_chan_t);
  localparam int unsigned GroupFifoDataWidthBits =
      NrPorts * (1 + RequestChannelWidthBits) + BytesWidth + 2;
  typedef logic [GroupFifoDataWidthBits-1:0] group_data_t;
  typedef logic [cc_pkg::cnt_width(TcdmMaxOutstanding)-1:0] tcdm_count_t;

  logic axi_request_accept, axi_response_accept;
  logic read_rsp_mask_valid;
  // write_busy includes pending AXI B responses (for FENCE and R/W ordering)
  // write_w_busy includes only the active W stream
  logic write_busy;
  logic write_w_busy;
  logic realign_busy;

  // counter for checking tcdm_path_busy
  tcdm_count_t [NrPorts-1:0] tcdm_active_count_d, tcdm_active_count_q;
  logic [NrPorts-1:0] tcdm_request_accept;
  assign tcdm_path_busy = |tcdm_active_count_q;

  // FIFO stream handshake and complete group payload.
  logic fifo_valid_i, fifo_ready_o;
  logic fifo_valid_o, fifo_ready_i;
  group_fifo_data_t fifo_data_o;
  logic [GroupFifoDataWidthBits-1:0] fifo_data_i;

  assign fifo_data_i = {spatz_req_len_bytes_i,
                        spatz_req_contiguous_i,
                        spatz_req_valid_i, spatz_req_chan_i};
  assign fifo_valid_i = any_valid && !spatz_is_tcdm && !tcdm_path_busy;
  assign fifo_ready_i = fifo_valid_o && axi_request_accept;

  cc_spill_register #(
    .data_t      ( group_fifo_data_t )
  ) i_axi_req_fifo (
    .clk_i        ( clk_i ),
    .rst_ni       ( rst_ni ),
    .clr_i        ( 1'b0 ),
    .valid_i      ( fifo_valid_i ),
    .ready_o      ( fifo_ready_o ),
    .data_i       ( fifo_data_i ),
    .valid_o      ( fifo_valid_o ),
    .ready_i      ( fifo_ready_i ),
    .data_o       ( fifo_data_o )
  );

  always_comb begin : proc_outstanding_state
    tcdm_active_count_d = tcdm_active_count_q;

    for (int p = 0; p < NrPorts; p++) begin
      case ({tcdm_request_accept[p], tcdm_rsp_i[p].p_valid})
        2'b10: tcdm_active_count_d[p] = tcdm_active_count_q[p] + 1'b1;
        2'b01: tcdm_active_count_d[p] = tcdm_active_count_q[p] - 1'b1;
        default: ;
      endcase
    end
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) tcdm_active_count_q <= '{default: '0};
    else tcdm_active_count_q <= tcdm_active_count_d;
  end

  //////////////////////////////////////////////
  // Join VLSU ports, align and convert to AXI
  //////////////////////////////////////////////
  spatz_req_chan_t [NrPorts-1:0] lane_chan;
  logic            [NrPorts-1:0] lane_mask;
  logic         [BytesWidth-1:0] head_len_bytes;
  logic                          head_contiguous;
  logic                          head_last;

  assign lane_chan = fifo_data_o[NrPorts*RequestChannelWidthBits-1:0];
  assign lane_mask = fifo_data_o[NrPorts*RequestChannelWidthBits +: NrPorts];
  assign head_contiguous = fifo_data_o[NrPorts*RequestChannelWidthBits + NrPorts];
  assign head_last = fifo_data_o[NrPorts*RequestChannelWidthBits + NrPorts + 1];
  assign head_len_bytes = fifo_data_o[
      NrPorts*RequestChannelWidthBits + NrPorts + 2 +: BytesWidth];

  spatz_join_req_t [NrPorts-1:0] spatz_join_slv_req;
  spatz_join_rsp_t [NrPorts-1:0] spatz_join_slv_rsp;
  for (genvar p = 0; p < NrPorts; p++) begin : gen_join_slv
    assign spatz_join_slv_req[p] = '{
      q:       lane_chan[p],
      q_valid: fifo_valid_o && !tcdm_path_busy && lane_mask[p]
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
  assign vlsu_port_busy_o = any_valid || tcdm_path_busy || axi_path_busy;

  assign axi_group_ready = fifo_ready_o && !tcdm_path_busy;
  // Route to TCDM or AXI
  for (genvar p = 0; p < NrPorts; p++) begin : gen_queue_ready
    assign spatz_req_ready_o[p] = spatz_is_tcdm ?
        (tcdm_rsp_i[p].q_ready && !axi_data_busy) : axi_group_ready;
  end
  for (genvar p = 0; p < NrPorts; p++) begin : gen_req_steer
    assign tcdm_req_o[p].q_valid =
        spatz_req_valid_i[p] && spatz_is_tcdm && !axi_data_busy;
    assign tcdm_req_o[p].q.addr  = spatz_req_chan_i[p].addr[TcdmAddrWidth-1:0];
    assign tcdm_req_o[p].q.write = spatz_req_chan_i[p].write;
    assign tcdm_req_o[p].q.amo   = spatz_req_chan_i[p].amo;
    assign tcdm_req_o[p].q.data  = spatz_req_chan_i[p].data;
    assign tcdm_req_o[p].q.strb  = spatz_req_chan_i[p].strb;
    assign tcdm_req_o[p].q.user  = spatz_req_chan_i[p].user;
    assign tcdm_request_accept[p] = tcdm_req_o[p].q_valid && tcdm_rsp_i[p].q_ready;
  end

  for (genvar p = 0; p < NrPorts; p++) begin : gen_rsp_steer
    assign spatz_rsp_chan_o[p].data = spatz_join_slv_rsp[p].p_valid ?
        spatz_join_slv_rsp[p].p.data : tcdm_rsp_i[p].p.data;
    assign spatz_rsp_valid_o[p] = spatz_join_slv_rsp[p].p_valid ?
        1'b1 : tcdm_rsp_i[p].p_valid;
  end

  ////////////////
  // Assertions //
  ////////////////

  `ASSERT_INIT(NonzeroBeatWindow, (BeatWindow > 0))
  `ASSERT_INIT(NonzeroAxiTransactions, (MaxReadOutstanding > 0))

  for (genvar p = 0; p < NrPorts; p++) begin : gen_assert_rsp_mutex
    // request is aligned to 512b
    `ASSERT(SpatzWideBeatAligned_A, spatz_wide_req.q_valid && head_contiguous |->
                      (spatz_wide_req.q.addr[$clog2(DataWidth)-1:0] == '0))
    // all ports have same target
    `ASSERT(SpatzPortMatchesGroupTarget_A,
            spatz_req_valid_i[p] |-> (is_tcdm_addr(spatz_req_chan_i[p].addr) == spatz_is_tcdm))
    // only 1 path can be active at a time, AXI or TCDM
    `ASSERT(SpatzRspMutex, !(tcdm_rsp_i[p].p_valid && spatz_join_slv_rsp[p].p_valid))
    // A group must carry a non-zero remaining-byte count.
    `ASSERT(SpatzFifoBurstBytes_A,
            fifo_valid_o |-> (head_len_bytes != '0))
  end
endmodule
