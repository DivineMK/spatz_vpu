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
    input  logic            [ TotalPorts-1:0]                 spatz_rsp_ready_i,

    output tcdm_req_t [TotalPorts-1:0] tcdm_req_o,
    input  tcdm_rsp_t [TotalPorts-1:0] tcdm_rsp_i,

    output axi_req_t axi_req_o,
    input  axi_rsp_t axi_rsp_i,
    // signal for memory fence to stall until in-flight transactions finished
    output logic     vlsu_port_busy_o
);

  // Grouped req sidebands connecting spatz_mem_demux to spatz_axi_if
  typedef struct packed {
    spatz_req_chan_t [NrPorts-1:0] chan;
    logic [NrPorts-1:0]            mask;
    logic [BytesWidth-1:0]         len_bytes;
    logic                          contiguous;
    logic                          last;
  } spatz_axi_req_chan_t;

  typedef struct packed {
    spatz_axi_req_chan_t q;
    logic                q_valid;
    logic [NrPorts-1:0]  p_ready;
  } spatz_axi_req_t;

  // Grouped rsp sidebands
  typedef struct packed {
    logic                          q_ready;
    spatz_rsp_chan_t [NrPorts-1:0] p;
    logic [NrPorts-1:0]            p_valid;
    logic                          busy;
  } spatz_axi_rsp_t;

  spatz_axi_req_t [0:0] axi_req;
  spatz_axi_rsp_t [0:0] axi_rsp;

  spatz_mem_demux #(
      .NumVlsu             (NumVlsu),
      .NrPorts             (NrPorts),
      .DataWidth           (DataWidth),
      .AddrWidth           (AddrWidth),
      .TcdmAddrWidth       (TcdmAddrWidth),
      .TcdmUserWidth       (TcdmUserWidth),
      .BytesWidth          (BytesWidth),
      .AxiOrderDepth       (AxiOrderDepth),
      .MaxReadOutstanding  (MaxReadOutstanding),
      .MaxBurstBeats       (MaxBurstBeats),
      .TcdmMaxOutstanding  (TcdmMaxOutstanding),
      .TCDMAliasEnable     (TCDMAliasEnable),
      .TCDMAliasStart      (TCDMAliasStart),
      .spatz_req_chan_t    (spatz_req_chan_t),
      .spatz_rsp_chan_t    (spatz_rsp_chan_t),
      .tcdm_req_t          (tcdm_req_t),
      .tcdm_rsp_t          (tcdm_rsp_t),
      .spatz_axi_req_chan_t(spatz_axi_req_chan_t),
      .spatz_axi_req_t     (spatz_axi_req_t),
      .spatz_axi_rsp_t     (spatz_axi_rsp_t)
  ) i_spatz_mem_demux (
      .clk_i,
      .rst_ni,
      .tcdm_addr_base_i,
      .spatz_req_chan_i      (spatz_req_chan_i),
      .spatz_req_valid_i     (spatz_req_valid_i),
      .spatz_req_ready_o     (spatz_req_ready_o),
      .spatz_req_len_bytes_i (spatz_req_len_bytes_i),
      .spatz_req_contiguous_i(spatz_req_contiguous_i),
      .spatz_req_last_i      (spatz_req_last_i),
      .axi_order_valid_i     (axi_order_valid_i),
      .axi_order_id_i        (axi_order_id_i),
      .axi_order_ready_o     (axi_order_ready_o),
      .spatz_rsp_chan_o      (spatz_rsp_chan_o),
      .spatz_rsp_valid_o     (spatz_rsp_valid_o),
      .spatz_rsp_ready_i     (spatz_rsp_ready_i),
      .tcdm_req_o            (tcdm_req_o),
      .tcdm_rsp_i            (tcdm_rsp_i),
      .axi_req_o             (axi_req[0]),
      .axi_rsp_i             (axi_rsp[0]),
      .vlsu_port_busy_o      (vlsu_port_busy_o)
  );

  spatz_axi_if #(
      .NumCores           (1),
      .NrPorts            (NrPorts),
      .DataWidth          (DataWidth),
      .AddrWidth          (AddrWidth),
      .WideDataWidth      (WideDataWidth),
      .BytesWidth         (BytesWidth),
      .MaxReadOutstanding (MaxReadOutstanding),
      .MaxWriteOutstanding(MaxWriteOutstanding),
      .MaxBurstBeats      (MaxBurstBeats),
      .spatz_req_chan_t   (spatz_req_chan_t),
      .spatz_rsp_chan_t   (spatz_rsp_chan_t),
      .spatz_axi_req_t    (spatz_axi_req_t),
      .spatz_axi_rsp_t    (spatz_axi_rsp_t),
      .axi_req_t          (axi_req_t),
      .axi_rsp_t          (axi_rsp_t),
      .axi_ar_chan_t      (axi_ar_chan_t),
      .wide_req_t         (wide_req_t),
      .wide_rsp_t         (wide_rsp_t)
  ) i_spatz_axi_if (
      .clk_i,
      .rst_ni,
      .req_i    (axi_req),
      .rsp_o    (axi_rsp),
      .axi_req_o(axi_req_o),
      .axi_rsp_i(axi_rsp_i)
  );
endmodule
