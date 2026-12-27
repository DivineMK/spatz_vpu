// Copyright 2026 ETH Zurich and University of Bologna.
// Licensed under the Apache License, Version 2.0, see LICENSE for details.
// SPDX-License-Identifier: Apache-2.0

// Wrapper over `NumVlsu` independent `spatz_vlsu` units. Only tested with NumVlsu=2
// Dispatches incoming LSU instructions in strict fixed round-robin order
// Tag AXI requests with `axi_order_*` signals to allow serving consecutive
// ops from different VLSUs in program order without having to wait until older
// ops fully finishes
// TODO: handle TCDM ordering: currently, TCDM reads and writes from different
// VLSUs can interleave

`include "common_cells/assertions.svh"

module spatz_dual_vlsu
  import spatz_pkg::*;
#(
    // Params to determine direction of memory request
    parameter int unsigned                 AddrWidth       = 48,
    parameter int unsigned                 TcdmAddrWidth   = 12,
    parameter bit                          TCDMAliasEnable = 1'b0,
    parameter logic        [AddrWidth-1:0] TCDMAliasStart  = '0,

    parameter  int unsigned NumVlsu            = 2,
    // Similar to spatz_vlsu
    parameter  int unsigned NrMemPorts         = 16,
    parameter  int unsigned NrOutstandingLoads = 16,
    parameter  int unsigned BufDepth           = NrOutstandingLoads,
    parameter  int unsigned TcdmRespLatency    = 1,
    parameter  type         spatz_mem_req_t    = logic,
    parameter  type         spatz_mem_rsp_t    = logic,
    // Derived parameters. DO NOT CHANGE!
    localparam int unsigned PortsPerVlsu       = NrMemPorts / NumVlsu,
    localparam int unsigned VlsuIdWidth        = cc_pkg::idx_width(NumVlsu),
    localparam int unsigned BytesWidth         = $bits(vlen_t)
) (
    input  logic                                             clk_i,
    input  logic                                             rst_ni,
    input  logic           [           31:0]                 hart_id_i,
    input  logic           [  AddrWidth-1:0]                 tcdm_addr_base_i,
    // Spatz request
    input  spatz_req_t                                       spatz_req_i,
    input  logic                                             spatz_req_valid_i,
    output logic                                             spatz_req_ready_o,
    // VLSU response
    output logic           [    NumVlsu-1:0]                 vlsu_rsp_valid_o,
    output vlsu_rsp_t      [    NumVlsu-1:0]                 vlsu_rsp_o,
    // VLSU interface with the VRF
    output vrf_addr_t      [    NumVlsu-1:0]                 vrf_waddr_o,
    output vrf_data_t      [    NumVlsu-1:0]                 vrf_wdata_o,
    output logic           [    NumVlsu-1:0]                 vrf_we_o,
    output vrf_be_t        [    NumVlsu-1:0]                 vrf_wbe_o,
    input  logic           [    NumVlsu-1:0]                 vrf_wvalid_i,
    output spatz_id_t      [    NumVlsu-1:0][           2:0] vrf_id_o,
    output vrf_addr_t      [    NumVlsu-1:0][           1:0] vrf_raddr_o,
    output logic           [    NumVlsu-1:0][           1:0] vrf_re_o,
    input  vrf_data_t      [    NumVlsu-1:0][           1:0] vrf_rdata_i,
    input  logic           [    NumVlsu-1:0][           1:0] vrf_rvalid_i,
    // Memory request
    output spatz_mem_req_t [ NrMemPorts-1:0]                 spatz_mem_req_o,
    output logic           [ NrMemPorts-1:0]                 spatz_mem_req_valid_o,
    input  logic           [ NrMemPorts-1:0]                 spatz_mem_req_ready_i,
    output logic           [    NumVlsu-1:0][BytesWidth-1:0] spatz_mem_len_bytes_o,
    output logic           [    NumVlsu-1:0]                 spatz_mem_contiguous_o,
    output logic           [    NumVlsu-1:0]                 spatz_mem_last_o,
    // Memory response
    input  spatz_mem_rsp_t [ NrMemPorts-1:0]                 spatz_mem_rsp_i,
    input  logic           [ NrMemPorts-1:0]                 spatz_mem_rsp_valid_i,
    output logic           [ NrMemPorts-1:0]                 spatz_mem_rsp_ready_o,
    // Memory finished
    // load = last request enters vrf_req
    // store = last request leaves spatz_mem_req
    output logic           [    NumVlsu-1:0]                 spatz_mem_finished_o,
    output logic           [    NumVlsu-1:0]                 spatz_mem_str_finished_o,
    // AXI dispatch tag
    output logic                                             axi_order_valid_o,
    output logic           [VlsuIdWidth-1:0]                 axi_order_id_o,
    input  logic                                             axi_order_ready_i
);

  localparam logic [AddrWidth-1:0] TcdmBaseMask =
      ({AddrWidth{1'b1}} >> TcdmAddrWidth) << TcdmAddrWidth;

  function automatic logic is_tcdm_addr(logic [AddrWidth-1:0] addr);
    return ((addr & TcdmBaseMask) == (tcdm_addr_base_i & TcdmBaseMask))
        || (TCDMAliasEnable && ((addr & TcdmBaseMask) == (TCDMAliasStart & TcdmBaseMask)));
  endfunction

  logic [    NumVlsu-1:0] vlsu_req_valid;
  logic [    NumVlsu-1:0] vlsu_req_ready;
  logic [VlsuIdWidth-1:0] sel_vlsu_d, sel_vlsu_q;
  logic                   spatz_vlsu_req_valid;
  logic                   spatz_vlsu_req_push;
  logic                   spatz_vlsu_req_accept;
  logic                   demux_ready;
  logic [  AddrWidth-1:0] req_addr;
  logic                   req_is_tcdm;

  assign spatz_vlsu_req_valid  = spatz_req_valid_i && (spatz_req_i.ex_unit == LSU);
  assign spatz_vlsu_req_push   = spatz_vlsu_req_valid && axi_order_ready_i;
  assign spatz_vlsu_req_accept = spatz_vlsu_req_push && demux_ready;

  // Strict fixed round-robin: wait for the targeted VLSU instead of spilling
  // to another ready VLSU so alternating ops stay pinned without role swaps.
  always_comb begin : proc_sel_vlsu
    sel_vlsu_d = sel_vlsu_q;
    if (spatz_vlsu_req_accept) begin
      sel_vlsu_d = (sel_vlsu_q == VlsuIdWidth'(NumVlsu - 1)) ? '0 :
                   (sel_vlsu_q + VlsuIdWidth'(1));
    end
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) sel_vlsu_q <= '0;
    else         sel_vlsu_q <= sel_vlsu_d;
  end

  cc_stream_demux #(
      .NumOup(NumVlsu)
  ) i_vlsu_dispatch_demux (
      .inp_valid_i(spatz_vlsu_req_push),
      .inp_ready_o(demux_ready),
      .oup_sel_i  (sel_vlsu_q),
      .oup_valid_o(vlsu_req_valid),
      .oup_ready_i(vlsu_req_ready)
  );

  assign spatz_req_ready_o = demux_ready && axi_order_ready_i;

  // Record AXI dispatches in issue order
  assign req_addr          = AddrWidth'(spatz_req_i.rs1[31:0]);
  assign req_is_tcdm       = is_tcdm_addr(req_addr);
  assign axi_order_valid_o = spatz_vlsu_req_accept && !req_is_tcdm;
  assign axi_order_id_o    = sel_vlsu_q;

  for (genvar fu = 0; fu < NumVlsu; fu++) begin : gen_vlsu
    spatz_vlsu #(
        .NrMemPorts        (PortsPerVlsu),
        .NrOutstandingLoads(NrOutstandingLoads),
        .BufDepth          (BufDepth),
        .TcdmRespLatency   (TcdmRespLatency),
        .spatz_mem_req_t   (spatz_mem_req_t),
        .spatz_mem_rsp_t   (spatz_mem_rsp_t)
    ) i_vlsu (
        .clk_i                   (clk_i),
        .rst_ni                  (rst_ni),
        .hart_id_i               (hart_id_i),
        .spatz_req_i             (spatz_req_i),
        .spatz_req_valid_i       (vlsu_req_valid[fu]),
        .spatz_req_ready_o       (vlsu_req_ready[fu]),
        .vlsu_rsp_valid_o        (vlsu_rsp_valid_o[fu]),
        .vlsu_rsp_o              (vlsu_rsp_o[fu]),
        .vrf_waddr_o             (vrf_waddr_o[fu]),
        .vrf_wdata_o             (vrf_wdata_o[fu]),
        .vrf_we_o                (vrf_we_o[fu]),
        .vrf_wbe_o               (vrf_wbe_o[fu]),
        .vrf_wvalid_i            (vrf_wvalid_i[fu]),
        .vrf_id_o                (vrf_id_o[fu]),
        .vrf_raddr_o             (vrf_raddr_o[fu]),
        .vrf_re_o                (vrf_re_o[fu]),
        .vrf_rdata_i             (vrf_rdata_i[fu]),
        .vrf_rvalid_i            (vrf_rvalid_i[fu]),
        .spatz_mem_req_o         (spatz_mem_req_o[fu*PortsPerVlsu+:PortsPerVlsu]),
        .spatz_mem_req_valid_o   (spatz_mem_req_valid_o[fu*PortsPerVlsu+:PortsPerVlsu]),
        .spatz_mem_req_ready_i   (spatz_mem_req_ready_i[fu*PortsPerVlsu+:PortsPerVlsu]),
        .spatz_mem_len_bytes_o   (spatz_mem_len_bytes_o[fu]),
        .spatz_mem_contiguous_o  (spatz_mem_contiguous_o[fu]),
        .spatz_mem_last_o        (spatz_mem_last_o[fu]),
        .spatz_mem_rsp_i         (spatz_mem_rsp_i[fu*PortsPerVlsu+:PortsPerVlsu]),
        .spatz_mem_rsp_valid_i   (spatz_mem_rsp_valid_i[fu*PortsPerVlsu+:PortsPerVlsu]),
        .spatz_mem_rsp_ready_o   (spatz_mem_rsp_ready_o[fu*PortsPerVlsu+:PortsPerVlsu]),
        .spatz_mem_finished_o    (spatz_mem_finished_o[fu]),
        .spatz_mem_str_finished_o(spatz_mem_str_finished_o[fu])
    );
  end

  `ASSERT_INIT(DualVlsuPortCount, (NrMemPorts == NumVlsu * N_FU))
  `ASSERT_INIT(DualVlsuCountMin, (NumVlsu >= 2))

endmodule : spatz_dual_vlsu
