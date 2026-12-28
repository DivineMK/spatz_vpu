// Copyright 2023 ETH Zurich and University of Bologna.
// Licensed under the Apache License, Version 2.0, see LICENSE for details.
// SPDX-License-Identifier: Apache-2.0
//
// Author: Matheus Cavalcante, ETH Zurich
//
// The vector load/store unit is used to load vectors from memory
// and to the vector register file and store them back again.

`include "common_cells/assertions.svh"

module spatz_vlsu
  import spatz_pkg::*;
  import rvv_pkg::*;
`ifdef VENTAGLIO
  import vtl_pkg::*;
`endif
  import cc_pkg::idx_width; #(
    parameter int unsigned   NrMemPorts         = 1,
    parameter int unsigned   NrOutstandingLoads = 16,
    parameter int unsigned   BufDepth           = NrOutstandingLoads,
    parameter int unsigned   TcdmRespLatency    = 1,
    // Memory request
    parameter  type          spatz_mem_req_t    = logic,
    parameter  type          spatz_mem_rsp_t    = logic,
    // Dependant parameters. DO NOT CHANGE!
    localparam int unsigned  IdWidth            = idx_width(NrOutstandingLoads),
    localparam int unsigned  RobUsageWidth      = cc_pkg::cnt_width(BufDepth),
    localparam int unsigned  PendingCntWidth    = cc_pkg::cnt_width(NrOutstandingLoads),
    localparam int unsigned  BytesWidth         = $bits(vlen_t)
  ) (
    input  logic                            clk_i,
    input  logic                            rst_ni,
    input  logic                     [31:0] hart_id_i,
    // Spatz request
    input  spatz_req_t                      spatz_req_i,
    input  logic                            spatz_req_valid_i,
    output logic                            spatz_req_ready_o,
    // VLSU response
    output logic                            vlsu_rsp_valid_o,
    output vlsu_rsp_t                       vlsu_rsp_o,
    // Interface with the VRF
    output vrf_addr_t                       vrf_waddr_o,
    output vrf_data_t                       vrf_wdata_o,
    output logic                            vrf_we_o,
    output vrf_be_t                         vrf_wbe_o,
    input  logic                            vrf_wvalid_i,
    output spatz_id_t      [2:0]            vrf_id_o,
    output vrf_addr_t      [1:0]            vrf_raddr_o,
    output logic           [1:0]            vrf_re_o,
    input  vrf_data_t      [1:0]            vrf_rdata_i,
    input  logic           [1:0]            vrf_rvalid_i,
    // Memory Request
    output spatz_mem_req_t [NrMemPorts-1:0] spatz_mem_req_o,
    output logic           [NrMemPorts-1:0] spatz_mem_req_valid_o,
    input  logic           [NrMemPorts-1:0] spatz_mem_req_ready_i,
    output logic           [BytesWidth-1:0] spatz_mem_len_bytes_o,
    output logic                            spatz_mem_contiguous_o,
    output logic                            spatz_mem_last_o,
    //  Memory Response
    input  spatz_mem_rsp_t [NrMemPorts-1:0] spatz_mem_rsp_i,
    input  logic           [NrMemPorts-1:0] spatz_mem_rsp_valid_i,
    output logic           [NrMemPorts-1:0] spatz_mem_rsp_ready_o,
    // Memory Finished
    output logic                            spatz_mem_finished_o,
    output logic                            spatz_mem_str_finished_o
  );

// Include FF
`include "common_cells/registers.svh"


  ////////////////
  // Parameters //
  ////////////////

  localparam int unsigned MemDataWidth  = ELEN;
  localparam int unsigned MemDataWidthB = MemDataWidth/8;
  localparam int unsigned BeatBytes     = NrMemPorts * MemDataWidthB;

  //////////////
  // Typedefs //
  //////////////

  typedef logic [IdWidth-1:0] id_t;
`ifdef VENTAGLIO
  typedef logic [$clog2(NrWordsPerVector*8)+1:0] vreg_elem_t;
`else
  typedef logic [$clog2(NrWordsPerVector*8)-1:0] vreg_elem_t;
`endif

  ///////////////////////
  //  Operation queue  //
  ///////////////////////

  spatz_req_t spatz_req_d;

  spatz_req_t mem_spatz_req;
  logic       mem_spatz_req_valid;
  logic       mem_spatz_req_ready;

  logic spatz_req_valid, spatz_req_ready;
  logic commit_insn_full;
  logic commit_insn_push;

  assign spatz_req_valid   = spatz_req_valid_i && (spatz_req_i.ex_unit == LSU) &&
                             !commit_insn_full;
  assign commit_insn_push  = spatz_req_valid && spatz_req_ready;
  assign spatz_req_ready_o = spatz_req_ready && !commit_insn_full;

  cc_spill_register #(
    .data_t(spatz_req_t)
  ) i_operation_queue (
    .clk_i  (clk_i                                          ),
    .rst_ni (rst_ni                                         ),
    .clr_i  (1'b0),
    .data_i (spatz_req_d                                    ),
    .valid_i(spatz_req_valid                                ),
    .ready_o(spatz_req_ready                                ),
    .data_o (mem_spatz_req                                  ),
    .valid_o(mem_spatz_req_valid                            ),
    .ready_i(mem_spatz_req_ready                            )
  );

  // Convert the vl to number of bytes for all element widths
  always_comb begin: proc_spatz_req
    spatz_req_d = spatz_req_i;

    unique case (spatz_req_i.vtype.vsew)
      EW_8: begin
        spatz_req_d.vl     = spatz_req_i.vl;
        spatz_req_d.vstart = spatz_req_i.vstart;
      end
      EW_16: begin
        spatz_req_d.vl     = spatz_req_i.vl << 1;
        spatz_req_d.vstart = spatz_req_i.vstart << 1;
      end
      EW_32: begin
        spatz_req_d.vl     = spatz_req_i.vl << 2;
        spatz_req_d.vstart = spatz_req_i.vstart << 2;
      end
      default: begin
        spatz_req_d.vl     = spatz_req_i.vl << MAXEW;
        spatz_req_d.vstart = spatz_req_i.vstart << MAXEW;
      end
    endcase

`ifdef VENTAGLIO
    // For VLX (Ventaglio indexed load), the effective number of memory beats
    // is reduced by the index width: VL elements packed into an index vector
    // of width `sp_cfg_index_width`. Recompute the byte-VL we feed to the
    // memory stage accordingly.
    if (spatz_req_d.op_vtl.is_load_idx) begin
      unique case (spatz_req_d.op_vtl.sp_cfg.sp_cfg_index_width)
        IDXW_1  : spatz_req_d.vl = spatz_req_i.vl >> 4;
        IDXW_2  : spatz_req_d.vl = spatz_req_i.vl >> 2;
        IDXW_4  : spatz_req_d.vl = spatz_req_i.vl >> 1;
        IDXW_8  : spatz_req_d.vl = spatz_req_i.vl;
        default : spatz_req_d.vl = spatz_req_i.vl;
      endcase
    end
`endif
  end: proc_spatz_req

  // Only do the judgement when we have a valid instruction
  // This is used to protect false triggeering the counter in some corner cases
  // Do we have a strided memory access
  logic mem_is_unit_strided;
  assign mem_is_unit_strided = mem_spatz_req_valid &&
                              ((mem_spatz_req.op == VLE) || (mem_spatz_req.op == VSE));

  logic mem_is_strided;
  assign mem_is_strided = mem_spatz_req_valid &&
                          ((mem_spatz_req.op == VLSE) || (mem_spatz_req.op == VSSE));

  // Do we have an indexed memory access
  logic mem_is_indexed;
  assign mem_is_indexed = mem_spatz_req_valid &&
                          ((mem_spatz_req.op == VLXE) || (mem_spatz_req.op == VSXE));

  // Do we have a segmented memory access
  logic mem_is_segmented;
  assign mem_is_segmented = mem_spatz_req_valid && (mem_spatz_req.nf != '0);

  // nf=0 --> mem_seg_nf=1 --> regular load/store
  logic [3:0] mem_seg_nf;
  assign mem_seg_nf = {1'b0, mem_spatz_req.nf} + 4'd1;

  // Shared memory and commit signals
  // segment counter --> it cycles from 0 to nf-1
  logic [2:0] seg_cnt_d, seg_cnt_q;
  `FF(seg_cnt_q, seg_cnt_d, 3'd0)

  // mem and commit sides complete current segment
  logic seg_completed;

  /////////////
  //  State  //
  /////////////

  typedef enum logic [1:0] {
    VLSU_RunningLoad, VLSU_RunningStore, VLSU_ReadingV0_t
  } state_t;
  state_t state_d, state_q;
  `FF(state_q, state_d, VLSU_RunningLoad)


  logic [NrMemPorts-1:0][PendingCntWidth-1:0] store_count_q;
  logic [NrMemPorts-1:0][PendingCntWidth-1:0] store_count_d;

  for (genvar port = 0; port < NrMemPorts; port++) begin: gen_store_count_q
    `FF(store_count_q[port], store_count_d[port], '0)
  end: gen_store_count_q

  always_comb begin: proc_store_count
    // Maintain state
    store_count_d = store_count_q;

    for (int port = 0; port < NrMemPorts; port++) begin
      if (spatz_mem_req_o[port].write && spatz_mem_req_valid_o[port] && spatz_mem_req_ready_i[port])
        // Did we send a store?
        store_count_d[port]++;

      // Did we get the ack of a store?
  `ifdef MEMPOOL_SPATZ
      if (store_count_q[port] != '0 && spatz_mem_rsp_valid_i[port] && spatz_mem_rsp_i[port].write)
        store_count_d[port]--;
  `else
      if (store_count_q[port] != '0 && spatz_mem_rsp_valid_i[port])
        store_count_d[port]--;
  `endif
    end
  end: proc_store_count

  //////////////////////
  //  Reorder Buffer  //
  //////////////////////

  typedef logic [int'(MAXEW)-1:0] addr_offset_t;

  elen_t [NrMemPorts-1:0] rob_wdata;
  id_t   [NrMemPorts-1:0] rob_wid;
  logic  [NrMemPorts-1:0] rob_push;
  logic  [NrMemPorts-1:0] rob_rvalid;
  elen_t [NrMemPorts-1:0] rob_rdata;
  logic  [NrMemPorts-1:0] rob_pop;
  logic  [NrMemPorts-1:0] load_rob_pop;
  id_t   [NrMemPorts-1:0] rob_rid;
  logic  [NrMemPorts-1:0] rob_req_id;
  id_t   [NrMemPorts-1:0] rob_id;
  logic  [NrMemPorts-1:0] rob_full;
  logic  [NrMemPorts-1:0] rob_empty;
  logic  [NrMemPorts-1:0][RobUsageWidth-1:0] rob_usage;

  // The reorder buffer decouples the memory side from the register file side.
  // All elements from one side to the other go through it.
  for (genvar port = 0; port < NrMemPorts; port++) begin : gen_rob
`ifdef MEMPOOL_SPATZ
    reorder_buffer #(
      .DataWidth(ELEN              ),
      .NumWords (NrOutstandingLoads)
    ) i_reorder_buffer (
      .clk_i    (clk_i           ),
      .rst_ni   (rst_ni          ),
      .data_i   (rob_wdata[port] ),
      .id_i     (rob_wid[port]   ),
      .push_i   (rob_push[port]  ),
      .data_o   (rob_rdata[port] ),
      .valid_o  (rob_rvalid[port]),
      .id_read_o(rob_rid[port]   ),
      .pop_i    (rob_pop[port]   ),
      .id_req_i (rob_req_id[port]),
      .id_o     (rob_id[port]    ),
      .full_o   (rob_full[port]  ),
      .empty_o  (rob_empty[port] )
    );
`else
    cc_fifo #(
      .DataWidth(ELEN    ),
      .Depth    (BufDepth)
    ) i_reorder_buffer (
      .clk_i     (clk_i           ),
      .rst_ni    (rst_ni          ),
      .clr_i     (1'b0),
      .flush_i   (1'b0            ),
      .data_i    (rob_wdata[port] ),
      .push_i    (rob_push[port]  ),
      .data_o    (rob_rdata[port] ),
      .pop_i     (rob_pop[port]   ),
      .full_o    (rob_full[port]  ),
      .empty_o   (rob_empty[port] ),
      .usage_o   (rob_usage[port] )
    );
    assign rob_rvalid[port] = !rob_empty[port];
    // Reserve TcdmRoundTripDelay + 1 slots in the ROB because TCDM dont have rsp_ready_i
    // TcdmRoundTripDelay = TcdmRespLatency, other paths are all combinational
    // conservatively +1 slot because rob_usage is registered
    assign spatz_mem_rsp_ready_o[port] =
        (rob_usage[port] <= RobUsageWidth'(BufDepth - TcdmRespLatency - 1));
`endif
  end: gen_rob

  //////////////////////
  //  Memory request  //
  //////////////////////

  // Signal when a new instruction starts in the memory stage
  logic mem_insn_start;
  // Signal when a new instruction starts in the VRF/commit stage
  logic commit_insn_start;

  // Is the memory operation valid and are we at the last one?
  logic [NrMemPorts-1:0] mem_operation_valid, mem_idx_vrf_fetch_pending;
  logic [NrMemPorts-1:0] mem_operation_last;

  // For each memory port we count how many elements we have already loaded/stored.
  // Multiple counters are needed all memory ports can work independent of each other.
  vlen_t [N_FU-1:0]       mem_counter_max;
  logic  [NrMemPorts-1:0] mem_counter_en;
  logic  [NrMemPorts-1:0] mem_counter_load;
  vlen_t [NrMemPorts-1:0] mem_counter_delta;
  vlen_t [NrMemPorts-1:0] mem_counter_d;
  vlen_t [NrMemPorts-1:0] mem_counter_d_load;
  vlen_t [NrMemPorts-1:0] mem_counter_q;
  vlen_t [NrMemPorts-1:0] mem_len_bytes_d;
  vlen_t [NrMemPorts-1:0] mem_len_bytes_q;
  logic  [NrMemPorts-1:0] mem_contiguous_q;
  logic  [NrMemPorts-1:0] mem_last_q;
  logic  [NrMemPorts-1:0][1:0] mem_rolling_id_q;
  logic  [NrMemPorts-1:0] mem_port_finished_d;
  vlen_t [NrMemPorts-1:0] active_mem_counter;

  vlen_t [NrMemPorts-1:0] mem_idx_counter_delta;
  vlen_t [NrMemPorts-1:0] mem_idx_counter_d;
  vlen_t [NrMemPorts-1:0] mem_idx_counter_d_load;
  vlen_t [NrMemPorts-1:0] mem_idx_counter_q;
  vlen_t [NrMemPorts-1:0] active_mem_idx_counter;

  // Has the current head of i_operation_queue executed mem_insn_start?
  logic mem_insn_started_q, mem_insn_started_d;
  logic mem_insn_active;
  `FF(mem_insn_started_q, mem_insn_started_d, 1'b0)

  // First beat of the current request or segment
  // this is used to make sure all ports start first beat in lockstep
  logic mem_beat0_q, mem_beat0_d;
  `FF(mem_beat0_q, mem_beat0_d, 1'b1)

  for (genvar port = 0; port < NrMemPorts; port++) begin: gen_mem_counters
    cc_delta_counter #(
      .Width($bits(vlen_t))
    ) i_delta_counter_mem (
      .clk_i     (clk_i                   ),
      .rst_ni    (rst_ni                  ),
      .clr_i     (1'b0                    ),
      .en_i      (mem_counter_en[port]    ),
      .load_i    (mem_counter_load[port]  ),
      .down_i    (1'b0                    ), // We always count up
      .delta_i   (mem_counter_delta[port] ),
      .d_i       (mem_counter_d_load[port]),
      .q_o       (mem_counter_q[port]     ),
      .overflow_o(/* Unused */            )
    );

    cc_delta_counter #(
      .Width($bits(vlen_t))
    ) i_delta_counter_mem_idx (
      .clk_i     (clk_i                       ),
      .rst_ni    (rst_ni                      ),
      .clr_i     (1'b0                        ),
      .en_i      (mem_counter_en[port]        ),
      .load_i    (mem_counter_load[port]      ),
      .down_i    (1'b0                        ), // We always count up
      .delta_i   (mem_idx_counter_delta[port] ),
      .d_i       (mem_idx_counter_d_load[port]),
      .q_o       (mem_idx_counter_q[port]     ),
      .overflow_o(/* Unused */                )
    );

    assign mem_counter_d_load[port] = mem_counter_d[port] +
        ((mem_insn_start && mem_counter_en[port]) ? mem_counter_delta[port] : '0);
    assign mem_idx_counter_d_load[port] = mem_idx_counter_d[port] +
        ((mem_insn_start && mem_counter_en[port]) ? mem_idx_counter_delta[port] : '0);
    assign active_mem_counter[port] = mem_insn_start ? mem_counter_d[port] : mem_counter_q[port];
    assign active_mem_idx_counter[port] =
        mem_insn_start ? mem_idx_counter_d[port] : mem_idx_counter_q[port];
    assign mem_port_finished_d[port] = mem_insn_active &&
        ((active_mem_counter[port] + (mem_counter_en[port] ? mem_counter_delta[port] : '0)) ==
         mem_counter_max[port]);
  end: gen_mem_counters

  // Did we finish an instruction?
  logic vlsu_finished_req;

  // Did the current instruction finished the memory requests?
  logic [NrParallelInstructions-1:0] mem_insn_finished_q, mem_insn_finished_d;
  `FF(mem_insn_finished_q, mem_insn_finished_d, '0)

  // Is the current instruction pending?
  logic [NrParallelInstructions-1:0] mem_insn_pending_q, mem_insn_pending_d;
  `FF(mem_insn_pending_q, mem_insn_pending_d, '0)

  // Is there are pending write request to be sent to the memory
  logic write_pending;

  // Flag to detect if a single element crosses the 8-byte (ELENB) memory boundary
  logic [NrMemPorts-1:0] mem_crosses_boundary;
  logic [NrMemPorts-1:0][$clog2(ELENB):0] byte_offset;

  // Track the phase of a boundary-crossing transaction (0 = first chunk, 1 = overflow chunk)
  logic [NrMemPorts-1:0] split_phase_q, split_phase_d;
  `FF(split_phase_q, split_phase_d, '0)

  ///////////////////
  //  VRF request  //
  ///////////////////

  typedef struct packed {
    spatz_id_t id;

    vreg_t vd;
    vew_e vsew;
    logic [2:0] vlmul;

    vlen_t vl;
    vlen_t vstart;
    logic [2:0] rs1;

    logic vm;
    logic is_load;
    logic is_unit_strided;
    logic is_strided;
    logic is_indexed;
    logic is_ordered;
    op_e op;
    logic is_segmented;
    logic [2:0] nf;
  } commit_metadata_t;

  commit_metadata_t commit_insn_d;
  commit_metadata_t commit_insn_q;
  logic             commit_insn_pop;
  logic             commit_insn_empty;
  logic             commit_insn_valid;

  cc_fifo #(
    .Depth       (NrParallelInstructions),
    .FallThrough (1'b0                  ),
    .data_t      (commit_metadata_t     )
  ) i_fifo_commit_insn (
    .clk_i     (clk_i            ),
    .rst_ni    (rst_ni           ),
    .clr_i     (1'b0),
    .flush_i   (1'b0             ),
    .data_i    (commit_insn_d    ),
    .push_i    (commit_insn_push ),
    .full_o    (commit_insn_full ),
    .data_o    (commit_insn_q    ),
    .empty_o   (commit_insn_empty),
    .pop_i     (commit_insn_pop  ),
    .usage_o   (/* Unused */     )
  );

  assign commit_insn_valid = !commit_insn_empty;
  assign commit_insn_d     = '{
      id             : spatz_req_d.id,
      vd             : spatz_req_d.vd,
      vsew           : spatz_req_d.vtype.vsew,
      vlmul          : spatz_req_d.vtype.vlmul,
      vl             : spatz_req_d.vl,
      vstart         : spatz_req_d.vstart,
      rs1            : spatz_req_d.rs1[2:0],
      vm             : spatz_req_d.op_mem.vm,
      is_load        : spatz_req_d.op_mem.is_load,
      is_ordered     : spatz_req_d.op_mem.is_ordered,
      is_strided     : (spatz_req_d.op == VLSE) || (spatz_req_d.op == VSSE),
      is_indexed     : (spatz_req_d.op == VLXE) || (spatz_req_d.op == VSXE),
      is_unit_strided: (spatz_req_d.op == VLE) || (spatz_req_d.op == VSE),
      op             : spatz_req_d.op,
      is_segmented   : (spatz_req_d.nf != '0),
      nf             : spatz_req_d.nf
  };

  // Commit side segment signals
  logic commit_is_segmented;
  assign commit_is_segmented = (commit_insn_q.nf != '0);

  // nf=0 --> commit_seg_nf=1 --> regular load/store
  logic [3:0] commit_seg_nf;
  assign commit_seg_nf = {1'b0, commit_insn_q.nf} + 4'd1;

  // spatz_mem_req rolling_id
  logic [NrMemPorts-1:0]      rolling_id_accept, spatz_mem_req_accept;
  logic [NrMemPorts-1:0]      rolling_id_rd_pending;
  logic [1:0]                 rolling_id_wr_ptr_d, rolling_id_wr_ptr_q;
  logic [1:0]                 rolling_id_rd_ptr_d, rolling_id_rd_ptr_q;
  logic [3:0]                 rolling_id_is_store_d, rolling_id_is_store_q;
  logic                       rolling_id_wr_en, rolling_id_rd_en, rolling_id_full;
  logic                       lockstep_en, lockstep_can_push, stall_until_spatz_mem_req_empty;

  `FF(rolling_id_wr_ptr_q, rolling_id_wr_ptr_d, 2'd0)
  `FF(rolling_id_rd_ptr_q, rolling_id_rd_ptr_d, 2'd0)
  `FF(rolling_id_is_store_q, rolling_id_is_store_d, 4'b0)

  // Store VRF lookahead: lets commit_insn_q advance 1 instruction ahead of
  // mem_spatz_req on a store's final VRF read so the next store can get beat 0
  // into the ROB while last beat of prev store goes to spatz_mem_req
  logic store_lookahead_active_d, store_lookahead_active_q;
  logic store_lookahead_insn;
  logic store_lookahead_en;
  logic store_lookahead_mem_done;
  logic store_vrf_read_en;
  `FF(store_lookahead_active_q, store_lookahead_active_d, 1'b0)

  logic mem_req_seg_finished;
  // Stalled mem op before mem_insn_start must neither issue nor retire using old op counters
  assign mem_insn_active      = mem_spatz_req_valid && (mem_insn_started_q || mem_insn_start);
  assign mem_req_seg_finished = &mem_port_finished_d && mem_insn_active;

  always_comb begin: queue_control
    // Maintain state
    mem_insn_finished_d = mem_insn_finished_q;
    mem_insn_pending_d  = mem_insn_pending_q;
    mem_insn_started_d  = mem_insn_started_q;
    mem_beat0_d         = mem_beat0_q;

    // Do not ack anything
    mem_spatz_req_ready = 1'b0;

    // Did we start a new instruction?
    if (mem_insn_start) begin
      mem_insn_pending_d[mem_spatz_req.id] = 1'b1;
      mem_insn_started_d                   = 1'b1;
    end

    // first beat has been issued
    if (|mem_counter_en)
      mem_beat0_d = 1'b0;

    // when advancing to the next field mem_insn_finished should be cleared
    // seg_completed is active when both mem and VRF processed current segment and there are further segments
    if (seg_completed) begin
      mem_insn_finished_d[mem_spatz_req.id] = 1'b0;
      mem_beat0_d                           = 1'b1;
    end
    // Did an instruction finished its requests for the current segment?
    else if (mem_req_seg_finished) begin
      mem_insn_finished_d[mem_spatz_req.id] = 1'b1;

      // Ready on the last segment. Hold stores until
      // str_finish_en fires on the same cycle
      if ((!mem_is_segmented || seg_cnt_q == mem_seg_nf[2:0] - 3'd1) &&
          (mem_spatz_req.op_mem.is_load ||
           store_lookahead_active_q ||
           (vlsu_finished_req && (commit_insn_q.id == mem_spatz_req.id))))
        mem_spatz_req_ready = 1'b1;
      else
        mem_spatz_req_ready = 1'b0;
    end

    // Clear when op queue pops (priority over mem_insn_start for single-beat ops)
    if (mem_spatz_req_ready) begin
      mem_insn_started_d = 1'b0;
      mem_beat0_d = 1'b1;
    end

    // Did we acknowledge the end of an instruction?
    if (vlsu_rsp_valid_o) begin
      mem_insn_finished_d[vlsu_rsp_o.id] = 1'b0;
      mem_insn_pending_d[vlsu_rsp_o.id]  = 1'b0;
    end
  end

  // Signal when a new instruction starts in the memory stage
  assign mem_insn_start = mem_spatz_req_valid && !mem_insn_pending_q[mem_spatz_req.id];

  // For each FU that we have, count how many elements we have already loaded/stored.
  // Multiple counters are necessary for the case where not every single FU will
  // receive the same number of elements to work through.
  vlen_t [N_FU-1:0]       commit_counter_max;
  logic  [N_FU-1:0]       commit_counter_en;
  logic  [N_FU-1:0]       commit_counter_load;
  vlen_t [N_FU-1:0]       commit_counter_delta;
  vlen_t [N_FU-1:0]       commit_counter_d;
  vlen_t [N_FU-1:0]       commit_counter_d_load;
  vlen_t [N_FU-1:0]       commit_counter_q;
  vlen_t [N_FU-1:0]       active_commit_counter;
  logic  [NrMemPorts-1:0] commit_port_finished_d;

  for (genvar fu = 0; fu < N_FU; fu++) begin: gen_vreg_counters
    cc_delta_counter #(
      .Width($bits(vlen_t))
    ) i_delta_counter_vreg (
      .clk_i     (clk_i                    ),
      .rst_ni    (rst_ni                   ),
      .clr_i     (1'b0                     ),
      .en_i      (commit_counter_en[fu]    ),
      .load_i    (commit_counter_load[fu]  ),
      .down_i    (1'b0                     ), // We always count up
      .delta_i   (commit_counter_delta[fu] ),
      .d_i       (commit_counter_d_load[fu]),
      .q_o       (commit_counter_q[fu]     ),
      .overflow_o(/* Unused */             )
    );

    assign commit_counter_d_load[fu] = commit_counter_d[fu] +
        ((commit_insn_start && commit_counter_en[fu]) ? commit_counter_delta[fu] : '0);
    assign active_commit_counter[fu] = commit_insn_start ? commit_counter_d[fu] : commit_counter_q[fu];
    assign commit_port_finished_d[fu] = commit_insn_valid &&
        ((active_commit_counter[fu] +
          (commit_counter_en[fu] ? commit_counter_delta[fu] : '0)) ==
         commit_counter_max[fu]);
  end: gen_vreg_counters

  ////////////////////////
  // Address Generation //
  ////////////////////////

  elen_t [NrMemPorts-1:0] mem_req_addr;

  vrf_addr_t vd_vreg_addr;
  vrf_addr_t vs2_vreg_addr;
  vrf_addr_t v0_t_vreg_addr_lo, v0_t_vreg_addr_hi;

  // Current element index and byte index that are being accessed at the register file
  vreg_elem_t vd_elem_id;
  vreg_elem_t vs2_elem_id_d, vs2_elem_id_q;
  `FF(vs2_elem_id_q, vs2_elem_id_d, '0)

  // Which VRF word of the index vector each port needs right now
  vreg_elem_t [NrMemPorts-1:0] mem_idx_word;
  logic       [NrMemPorts-1:0] mem_idx_word_ok;

  // Calculate the memory address for each memory port
  addr_offset_t [NrMemPorts-1:0] mem_req_addr_offset;
  for (genvar port = 0; port < NrMemPorts; port++) begin: gen_mem_req_addr
    logic [31:0] addr;
    logic [31:0] stride;
    logic [31:0] vrf_byte_index;
    logic [31:0] intra_element_offset;
    logic [31:0] offset;
    logic [31:0] mem_base_addr;

    logic [idx_width(N_FU*ELENB)-1:0] word_index;

    // Calculate shift amount for address normalization
    logic [$bits(vew_e)-1:0] log2_num_el_maxew;
    logic [$bits(vew_e)  :0] log2_num_idx_maxew_bytes;
    logic [2 * MAXEW     :0] num_idx_maxew_bytes;

    // Global byte position of this port's next index inside the index vector
    logic [$bits(vlen_t)-1:0] idx_gbyte;

    assign log2_num_el_maxew = MAXEW - mem_spatz_req.vtype.vsew;                       // log2 of the number of SEW elements packed in one MAXEW-wide element
    assign log2_num_idx_maxew_bytes = log2_num_el_maxew + mem_spatz_req.op_mem.ew;
    assign num_idx_maxew_bytes = 1'b1 << log2_num_idx_maxew_bytes;                     // number of index bytes corresponding to one MAXEW-wide element

    assign idx_gbyte = mem_spatz_req.op_mem.is_ordered ?
                       (active_mem_idx_counter[port] & (num_idx_maxew_bytes - 1))
                       + ((active_mem_idx_counter[port] >> log2_num_idx_maxew_bytes)
                          << log2_num_idx_maxew_bytes) :
                       (vlen_t'(port) << log2_num_idx_maxew_bytes)
                       + (active_mem_idx_counter[port] & (num_idx_maxew_bytes - 1))
                       + (((active_mem_idx_counter[port] >> log2_num_idx_maxew_bytes)
                           << log2_num_idx_maxew_bytes) * NrMemPorts);

    // Needed word of the index vector for this port
    assign mem_idx_word[port]    = vreg_elem_t'(idx_gbyte >> $clog2(N_FU*ELENB));
    assign mem_idx_word_ok[port] = (mem_idx_word[port] == vs2_elem_id_q);

    always_comb begin
      word_index = '0;
      addr = '0;
      stride ='0;
      offset ='0;

      // Calculate the raw byte index in the VRF
      if (mem_spatz_req.op_mem.is_ordered) begin
        // Route all element indices sequentially through Port 0
        vrf_byte_index = active_mem_counter[port];
      end else begin
        // Default Spatz multi-port parallel calculation
        vrf_byte_index = ({active_mem_counter[port][$bits(vlen_t)-1:MAXEW] << $clog2(NrMemPorts), active_mem_counter[port][int'(MAXEW)-1:0]} + (port << MAXEW));
      end
      // Extract the intra-element offset
      intra_element_offset = vrf_byte_index & ((1 << mem_spatz_req.vtype.vsew) - 1);

      // The base address for the current segment is ALWAYS offset by seg_cnt_q * (SEW/8)
      mem_base_addr = mem_spatz_req.rs1 + ({29'd0, seg_cnt_q} << mem_spatz_req.vtype.vsew);

      // Determine the stride between elements of the SAME field
      if (mem_is_strided) begin
        // Strided elements are separated by the stride in rs2
        stride = $signed(mem_spatz_req.rs2);
      end else if (mem_is_segmented) begin
        // Unit-stride segmented elements are separated by the total number of fields
        stride = {28'd0, mem_seg_nf} << mem_spatz_req.vtype.vsew;
      end else begin
        // Plain unit-stride
        stride = 32'd1 << mem_spatz_req.vtype.vsew;
      end

      if (mem_is_indexed) begin
        // offset within the currently fetched word
        word_index = idx_gbyte[idx_width(N_FU*ELENB)-1:0];
        unique case (mem_spatz_req.op_mem.ew)
          EW_8 : offset   = vrf_rdata_i[1][8 * word_index +: 8];
          EW_16: offset   = vrf_rdata_i[1][8 * word_index +: 16];
          default: offset = vrf_rdata_i[1][8 * word_index +: 32];
        endcase
        offset += intra_element_offset;
      end else begin
        // Right-shift by vsew to get the element index, then multiply by the byte stride
        offset = $signed(vrf_byte_index >> mem_spatz_req.vtype.vsew) * $signed(stride) + $signed(intra_element_offset);
      end

      addr                      = mem_base_addr + offset;
      mem_req_addr[port]        = (addr >> MAXEW) << MAXEW;
      mem_req_addr_offset[port] = addr[int'(MAXEW)-1:0];

      // Shift the address to the next 8-byte word for the overflow chunk (Phase 1)
      if (mem_crosses_boundary[port] && split_phase_q[port]) begin
        mem_req_addr[port] += ELENB;
      end

    end
  end: gen_mem_req_addr

  logic v0_t_is_ready;
  // Reuse vrf_read[1] for V0 reading
  assign v0_t_is_ready   = (state_q == VLSU_ReadingV0_t) && (&vrf_rvalid_i);

  // v0 should be read from vrf
  logic [VLEN-1:0]  operand_v0_t,operand_v0_t_q;
  assign operand_v0_t = (state_q == VLSU_ReadingV0_t)? {vrf_rdata_i[1],vrf_rdata_i[0]}:'0;

  // Backup v0.t
  `FFL(operand_v0_t_q, operand_v0_t, v0_t_is_ready, '0)


  // Calculate the register file address
  // for segmented instructions destination register is vd + segment
  always_comb begin : gen_vreg_addr
    logic [3:0] emul;
    emul = commit_insn_q.vlmul[2] ? 4'd1 : (4'd1 << commit_insn_q.vlmul[1:0]);

    if (commit_is_segmented)
      vd_vreg_addr = ((commit_insn_q.vd + {5'd0, seg_cnt_q} * emul) << $clog2(NrWordsPerVector)) + $unsigned(vd_elem_id);
    else
      vd_vreg_addr = (commit_insn_q.vd << $clog2(NrWordsPerVector)) + $unsigned(vd_elem_id);

    vs2_vreg_addr = (mem_spatz_req.vs2 << $clog2(NrWordsPerVector)) + $unsigned(vs2_elem_id_q);

    v0_t_vreg_addr_lo = vrf_addr_t'(0);   // v0 word 0
    v0_t_vreg_addr_hi = vrf_addr_t'(1);   // v0 word 1
  end

  ///////////////
  //  Control  //
  ///////////////

  // Are we busy?
  logic busy_q, busy_d;
  `FF(busy_q, busy_d, 1'b0)

  // Memory requests
  spatz_mem_req_t [NrMemPorts-1:0] spatz_mem_req;
  logic           [NrMemPorts-1:0] spatz_mem_req_valid;
  logic           [NrMemPorts-1:0] spatz_mem_req_valid_q, spatz_mem_req_valid_d;
  logic           [NrMemPorts-1:0] spatz_mem_req_ready;

  logic mem_seg_done;
  assign mem_seg_done = mem_insn_finished_q[commit_insn_q.id] ||
      ((mem_spatz_req.id == commit_insn_q.id) && mem_req_seg_finished);

  always_comb begin: control_proc
    // Maintain state
    busy_d = busy_q;

    commit_insn_pop = 1'b0;
    // Do not ack anything
    vlsu_finished_req = 1'b0;

    // Default assignments
    seg_cnt_d = seg_cnt_q;
    seg_completed = 1'b0;

    // Finished the execution of the current segment
    if (!store_lookahead_active_q && commit_insn_valid && &commit_port_finished_d && mem_seg_done) begin
      // check if there are further segments to process
      if (commit_is_segmented && seg_cnt_q < (commit_seg_nf[2:0] - 3'd1)) begin
        seg_cnt_d = seg_cnt_q + 3'd1;
        seg_completed = 1'b1;
      end else begin
        commit_insn_pop = 1'b1;
        busy_d = 1'b0;

        // Acknowledge response when the last load commits to the VRF or when the store finishes
        vlsu_finished_req = 1'b1;

        // reset counter for next instruction
        seg_cnt_d = 3'd0;
      end
    end else if (store_lookahead_en) begin
      // Advance commit_insn_q early; vlsu_rsp/str_finish instead use store_lookahead_mem_done
      commit_insn_pop = 1'b1;
      busy_d = 1'b0;
    end else if (commit_insn_valid && !busy_d) begin
      busy_d = 1'b1;
    end
  end: control_proc

  // Is the VRF operation valid and are we at the last one?
  logic [N_FU-1:0] commit_operation_valid;
  logic [N_FU-1:0] commit_operation_last;

  // Is instruction a load?
  logic mem_is_load;
  assign mem_is_load = mem_spatz_req.op_mem.is_load;

  for (genvar p = 0; p < NrMemPorts; p++) begin : gen_rolling_id_match
    assign rolling_id_rd_pending[p] =
        spatz_mem_req_valid_q[p] && (mem_rolling_id_q[p] == rolling_id_rd_ptr_q);
  end

  // Tags every beat of insn N entering i_spatz_mem_req_register spills with
  // rolling_id_wr_ptr_q, and gates output with rolling_id_accept
  // The 2-entry spill registers are per-lane independent, so this allows beats
  // from N+1 across the to push, but cannot pop until all beats from N leaves
  // This ensures downstream still see all lanes move in lockstep at instruction
  // boundaries without conservative stalls (stall_until_spatz_mem_req_empty =
  // until all spill registers have drained)

  // wr -> input side | rd -> output side
  // assign new rolling_id every time last beat of insn pops
  assign rolling_id_wr_en    = (mem_spatz_req_ready) &&              // need new id only at insn boundary
                          (!mem_beat0_q || (|spatz_mem_req_accept)); // and if this have at least 1 beat
  // stall with rd_pending until old insn tail elements have drained
  // then retire current rolling_id
  assign rolling_id_rd_en    = (rolling_id_rd_ptr_q != rolling_id_wr_ptr_q) &&
                          !(|rolling_id_rd_pending);
  assign rolling_id_rd_ptr_d = rolling_id_rd_ptr_q + {1'b0, rolling_id_rd_en};
  assign rolling_id_wr_ptr_d = rolling_id_wr_ptr_q + {1'b0, rolling_id_wr_en};
  // full signal for i_spatz_mem_req spill registers
  assign rolling_id_full     = (rolling_id_wr_ptr_q == (rolling_id_rd_ptr_d + 2'd2));

  // Store finish accounting
  logic load_mem_finished, str_mem_finished;
  logic str_finish_en;

  assign str_finish_en = (vlsu_finished_req && !commit_insn_q.is_load) ||
                         store_lookahead_mem_done;

  always_comb begin : proc_rolling_id_store
    rolling_id_is_store_d = rolling_id_is_store_q;
    if (rolling_id_rd_en) begin
      rolling_id_is_store_d[rolling_id_rd_ptr_q] = 1'b0;
    end
    // rolling_id_wr_en |-> vlsu_finished_req for store insn
    if (rolling_id_wr_en && str_finish_en) begin
      rolling_id_is_store_d[rolling_id_wr_ptr_q] = 1'b1;
    end
  end

  // rolling_id_rd_en is asserted 1 cycle after the last beat drains
  assign str_mem_finished  = rolling_id_rd_en && rolling_id_is_store_q[rolling_id_rd_ptr_q];
  assign load_mem_finished = vlsu_finished_req && commit_insn_q.is_load;

  // Signal when we are finished with accessing the memory (necessary
  // for the case with more than one memory port)
  // for segmented instructions this only fires on the last segment
  assign spatz_mem_finished_o     = load_mem_finished || str_mem_finished;
  assign spatz_mem_str_finished_o = str_mem_finished;

  // Do we start at the very fist element
  logic mem_is_vstart_zero;
  assign mem_is_vstart_zero = mem_spatz_req.vstart == 'd0;

  // Is the memory address unaligned
  logic mem_is_addr_unaligned;
  assign mem_is_addr_unaligned = mem_spatz_req.rs1[int'(MAXEW)-1:0] != '0;

  // Do we have to access every single element on its own
  logic mem_is_single_element_operation;
  assign mem_is_single_element_operation = mem_is_addr_unaligned || !mem_is_unit_strided || !mem_is_vstart_zero;

  // How large is a single element (in bytes)
  logic [3:0] mem_single_element_size;
  assign mem_single_element_size = 1'b1 << mem_spatz_req.vtype.vsew;

  // Instruction-level burst descriptor (see the port list). Sampled into the
  // per-port request register below, so it travels with the beat it describes.
  logic  mem_contiguous;
  assign mem_contiguous = !mem_is_single_element_operation;

  assign lockstep_en            = mem_contiguous;
  assign lockstep_can_push      =
      &(~mem_operation_valid | (spatz_mem_req_valid & spatz_mem_req_ready));
  // for ops that do not move in lockstep, conservatively wait until
  // i_spatz_mem_req is empty
  assign stall_until_spatz_mem_req_empty = !lockstep_en && mem_beat0_q && (|spatz_mem_req_valid_q);

  // How large is an index element (in bytes)
  logic [3:0] mem_idx_single_element_size;
  assign mem_idx_single_element_size = 1'b1 << mem_spatz_req.op_mem.ew;

  // Number of bytes in the index vector for an indexed memory operation
  vlen_t mem_idx_vl;
  assign mem_idx_vl = (mem_spatz_req.vl >> mem_spatz_req.vtype.vsew) << mem_spatz_req.op_mem.ew;

  // Is the memory address unaligned (not ELEN-byte aligned)?
  logic commit_is_addr_unaligned;
  assign commit_is_addr_unaligned = commit_insn_q.rs1[int'(MAXEW)-1:0] != '0;

  // Do we have to access every single element on its own?
  logic commit_is_single_element_operation;
  assign commit_is_single_element_operation =
      commit_is_addr_unaligned || !commit_insn_q.is_unit_strided ||
      (commit_insn_q.vstart != '0);
  // Size of an element in the VRF
  logic [3:0] commit_single_element_size;
  assign commit_single_element_size = 1'b1 << commit_insn_q.vsew;

  // Only do store lookahead for unit-stride unmasked stores
  assign store_lookahead_insn = !commit_insn_q.is_load && commit_insn_q.vm &&
                                !commit_is_single_element_operation;
  // The lookahead should only be enabled when mem_seg_done is not yet asserted
  // i.e. the last beat of the store has not yet been pushed to memory
  // The case when mem_seg_done |-> &commit_port_finished_d is when two vl=1
  // vse happens together
  assign store_lookahead_en   = store_lookahead_insn &&
                                !store_lookahead_active_q &&
                                &commit_port_finished_d && !mem_seg_done;
  // Retires the op once mem_spatz_req pushes that last beat
  assign store_lookahead_mem_done = store_lookahead_active_q && mem_req_seg_finished;

  always_comb begin : proc_store_lookahead
    store_lookahead_active_d = store_lookahead_active_q;
    if (store_lookahead_mem_done) begin
      store_lookahead_active_d = 1'b0;
    end else if (store_lookahead_en) begin
      store_lookahead_active_d = 1'b1;
    end
  end

  always_comb begin
    split_phase_d = split_phase_q;
    for (int port = 0; port < NrMemPorts; port++) begin
      // Extract the byte offset within the current 8-byte chunk
      byte_offset[port] = {1'b0, mem_req_addr_offset[port][$clog2(ELENB)-1:0]};
      // If offset + element size > 8, it spills into the next chunk
      mem_crosses_boundary[port] = mem_is_single_element_operation && ((byte_offset[port] + mem_single_element_size) > ELENB);
      // Toggle the phase only when the memory request for the current phase is accepted
      if (mem_crosses_boundary[port] && spatz_mem_req_valid_d[port] && spatz_mem_req_ready[port]) begin
        split_phase_d[port] = ~split_phase_q[port];
      end
    end
  end

  ////////////////////
  //  Offset Queue  //
  ////////////////////

  // Store the offsets of all loads, for realigning
  addr_offset_t [NrMemPorts-1:0] vreg_addr_offset;
  logic [NrMemPorts-1:0] offset_queue_full;

  // bypass offset queue for unit stride ops
  logic mem_req_uses_offset_queue, commit_uses_offset_queue;
  assign mem_req_uses_offset_queue = !mem_is_unit_strided;
  assign commit_uses_offset_queue = !commit_insn_q.is_unit_strided;

  for (genvar port = 0; port < NrMemPorts; port++) begin : gen_offset_queue
    cc_fifo #(
      .DataWidth(int'(MAXEW)),
      .Depth    (BufDepth   )
    ) i_offset_queue (
      .clk_i     (clk_i                                                                                        ),
      .rst_ni    (rst_ni                                                                                       ),
      .flush_i   (1'b0                                                                                         ),
      .empty_o   (/* Unused */                                                                                 ),
      .full_o    (offset_queue_full[port]                                                                      ),
      .push_i    (spatz_mem_req_valid_d[port] && spatz_mem_req_ready[port] && mem_is_load &&
                  !split_phase_q[port] && mem_req_uses_offset_queue),
      .data_i    (mem_req_addr_offset[port]                                                                    ),
      .data_o    (vreg_addr_offset[port]                                                                       ),
      .pop_i     (load_rob_pop[port] && commit_uses_offset_queue),
      .usage_o   (/* Unused */                                                                                 )
    );
  end: gen_offset_queue

  ///////////////////////
  //  Output Register  //
  ///////////////////////

  typedef struct packed {
    vrf_addr_t waddr;
    vrf_data_t wdata;
    vrf_be_t wbe;

    vlsu_rsp_t rsp;
    logic rsp_valid;
  } vrf_req_t;

  vrf_req_t vrf_req_d, vrf_req_q;
  logic     vrf_req_valid_d, vrf_req_ready_d;
  logic     vrf_req_valid_q, vrf_req_ready_q;

  cc_spill_register #(
    .data_t(vrf_req_t)
  ) i_vrf_req_register (
    .clk_i  (clk_i          ),
    .rst_ni (rst_ni         ),
    .clr_i  (1'b0),
    .data_i (vrf_req_d      ),
    .valid_i(vrf_req_valid_d),
    .ready_o(vrf_req_ready_d),
    .data_o (vrf_req_q      ),
    .valid_o(vrf_req_valid_q),
    .ready_i(vrf_req_ready_q)
  );

  /////////////////////////
  //  Coalescing Buffer  //
  /////////////////////////

  // Coalesce the data write to VRF after it construct a full vector word
  vrf_req_t coalesce_d, coalesce_q;
  logic     coalesce_valid_d, coalesce_valid_q;

  `FF(coalesce_q, coalesce_d, '0)
  `FF(coalesce_valid_q, coalesce_valid_d, '0)

  // The coalescing buffer is ready to commit when the accumulated byte-enable
  // covers the full VRF word, or when this is the last write of the instruction.
  // Force a commit when the next pending write targets a different VRF word address.
  logic next_addr_different;
  assign next_addr_different = coalesce_valid_q && vrf_req_valid_q &&
                               (coalesce_q.waddr != vrf_req_q.waddr);

  logic coalesce_commit;
  assign coalesce_commit = coalesce_valid_q && (&coalesce_q.wbe || coalesce_q.rsp_valid || next_addr_different);

  // Drive VRF outputs from the coalescing buffer, not the raw spill-register.
  assign vrf_waddr_o = coalesce_q.waddr;
  assign vrf_wdata_o = coalesce_q.wdata;
  assign vrf_wbe_o   = coalesce_q.wbe;
  assign vrf_we_o    = coalesce_commit;
  assign vrf_id_o    = {coalesce_q.rsp.id, mem_spatz_req.id, commit_insn_q.id};

  // The spill register may be popped when the coalescing buffer can accept:
  //   - buffer is empty, OR
  //   - buffer is still accumulating (not yet commit-ready), OR
  //   - buffer is committing this cycle (VRF accepting, freeing a slot)
  assign vrf_req_ready_q = !coalesce_valid_q || !coalesce_commit || vrf_wvalid_i;

  // Ack when the vector store finishes, or when the load's coalesced write commits to the VRF
  assign vlsu_rsp_o       = coalesce_q.rsp_valid && coalesce_commit ? coalesce_q.rsp :
      '{id: (store_lookahead_mem_done ? mem_spatz_req.id : commit_insn_q.id), default: '0};
  assign vlsu_rsp_valid_o = coalesce_q.rsp_valid && coalesce_commit ? vrf_wvalid_i :
      (store_lookahead_mem_done || (vlsu_finished_req && !commit_insn_q.is_load));

  always_comb begin : coalesce_proc
    coalesce_d       = coalesce_q;
    coalesce_valid_d = coalesce_valid_q;

    // When the VRF accepts the coalesced write, clear the buffer.
    if (coalesce_commit && vrf_wvalid_i) begin
      coalesce_d       = '0;
      coalesce_valid_d = 1'b0;
    end

    // Accept a new partial write from the spill-register output.
    if (vrf_req_valid_q && vrf_req_ready_q) begin
      if (coalesce_valid_q && !(coalesce_commit && vrf_wvalid_i)) begin
        // Merge into the existing accumulation (same VRF word in progress):
        // OR the byte enables and splice in only the newly-valid data bytes.
        for (int unsigned i = 0; i < N_FU*ELENB; i++)
          if (vrf_req_q.wbe[i])
            coalesce_d.wdata[8*i +: 8] = vrf_req_q.wdata[8*i +: 8];
        coalesce_d.wbe = coalesce_d.wbe | vrf_req_q.wbe;
        // Carry the rsp metadata from the last write of the instruction.
        if (vrf_req_q.rsp_valid) begin
          coalesce_d.rsp       = vrf_req_q.rsp;
          coalesce_d.rsp_valid = 1'b1;
        end
      end else begin
        // Buffer was empty or just committed — start a fresh accumulation.
        coalesce_d.waddr     = vrf_req_q.waddr;
        coalesce_d.wdata     = vrf_req_q.wdata;
        coalesce_d.wbe       = vrf_req_q.wbe;
        coalesce_d.rsp       = vrf_req_q.rsp;
        coalesce_d.rsp_valid = vrf_req_q.rsp_valid;
        coalesce_valid_d     = 1'b1;
      end
    end
  end : coalesce_proc

`ifndef TARGET_SYNTHESIS
`ifdef TRACE
  // pragma translate_off
  int trace_vrf_wb_fd;
  int trace_mem_fd;
  string trace_vrf_wb_file;
  string trace_mem_file;

  initial begin
    trace_vrf_wb_fd = 0;
    trace_mem_fd = 0;
  end

  always @(posedge clk_i) begin
    if (rst_ni && !$isunknown(hart_id_i) && trace_vrf_wb_fd == 0 && trace_mem_fd == 0) begin
      trace_vrf_wb_file = $sformatf("spatz_vlsu_vrf_wb_hart%0d.log", hart_id_i);
      trace_vrf_wb_fd = $fopen(trace_vrf_wb_file, "w");

      trace_mem_file = $sformatf("spatz_vlsu_mem_trace_hart%0d.log", hart_id_i);
      trace_mem_fd = $fopen(trace_mem_file, "w");
    end
  end

  always_ff @(posedge clk_i) begin
    if (rst_ni && trace_vrf_wb_fd != 0) begin
      if (vrf_we_o && vrf_wvalid_i) begin
        $fdisplay(trace_vrf_wb_fd,
                  "[spatz_vlsu] vrf_wb id_rsp=%0d id_mem=%0d id_commit=%0d waddr=0x%0h wbe=0x%0h wdata=0x%0h vlsu_rsp_valid=%0d id=%0d intf_id=%0d exc=%0d",
                  vrf_id_o[2], vrf_id_o[1], vrf_id_o[0], vrf_waddr_o, vrf_wbe_o, vrf_wdata_o,
                  vlsu_rsp_valid_o, vlsu_rsp_o.id, vlsu_rsp_o.intf_id, vlsu_rsp_o.exc);
      end
    end
  end

  always_ff @(posedge clk_i) begin
    if (rst_ni && trace_mem_fd != 0) begin
      for (int unsigned port = 0; port < NrMemPorts; port++) begin
        automatic int unsigned intf = port / N_FU;
        automatic int unsigned fu   = port % N_FU;
        if (spatz_mem_req_valid_o[port] && spatz_mem_req_ready_i[port]) begin
          if (spatz_mem_req_o[port].write) begin
            $fdisplay(trace_mem_fd,
                      "[spatz_vlsu] mem_req port=%0d intf=%0d fu=%0d id=%0d write=1 addr=0x%0h data=0x%0h",
                      port, intf, fu, mem_req_id[port], spatz_mem_req_o[port].addr, spatz_mem_req_o[port].data);
          end else begin
            $fdisplay(trace_mem_fd,
                      "[spatz_vlsu] mem_req port=%0d intf=%0d fu=%0d id=%0d write=0 addr=0x%0h",
                      port, intf, fu, mem_req_id[port], spatz_mem_req_o[port].addr);
          end
        end

`ifdef MEMPOOL_SPATZ
        if (spatz_mem_rsp_valid_i[port]) begin
          $fdisplay(trace_mem_fd,
                    "[spatz_vlsu] mem_rsp port=%0d write=%0d data=0x%0h",
                    port, spatz_mem_rsp_i[port].write, spatz_mem_rsp_i[port].data);
        end
`else
        if (spatz_mem_rsp_valid_i[port]) begin
          $fdisplay(trace_mem_fd,
                    "[spatz_vlsu] mem_rsp port=%0d data=0x%0h",
                    port, spatz_mem_rsp_i[port].data);
        end
`endif
      end
    end
  end
  // pragma translate_on
`endif
`endif

  //////////////
  // Counters //
  //////////////

  // Signal when a new instruction starts in the VRF/commit stage
  assign commit_insn_start = commit_insn_valid && !busy_q;

  // Do we need to catch up to reach element idx parity? (Because of non-zero vstart)
  vlen_t vreg_start_0;
  assign vreg_start_0 = vlen_t'(commit_insn_q.vstart[$clog2(ELENB)-1:0]);
  logic [N_FU-1:0] catchup;
  for (genvar i = 0; i < N_FU; i++) begin: gen_catchup
    assign catchup[i] = (active_commit_counter[i] < vreg_start_0) & (commit_counter_max[i] != active_commit_counter[i]);
  end: gen_catchup

  for (genvar fu = 0; fu < N_FU; fu++) begin: gen_vreg_counter_proc
    // The total amount of elements we have to work through
    vlen_t max_elements;

    always_comb begin

      if (commit_insn_q.is_ordered) begin
        // Port/FU 0 handles all elements sequentially; other FUs handle 0
        if (fu == 0) begin
          max_elements = commit_insn_q.vl;
        end else begin
          max_elements = '0;
        end
      end else begin
        // Default value
        max_elements = (commit_insn_q.vl >> $clog2(N_FU*ELENB)) << $clog2(ELENB);

        // Full transfer
        if (commit_insn_q.vl[$clog2(ELENB) +: $clog2(N_FU)] > fu)
          max_elements += ELENB;
        else if (commit_insn_q.vl[$clog2(N_FU*ELENB)-1:$clog2(ELENB)] == fu)
          max_elements += commit_insn_q.vl[$clog2(ELENB)-1:0];
      end

      commit_operation_valid[fu] =
          (state_q == VLSU_RunningLoad || state_q == VLSU_RunningStore) &&
          commit_insn_valid && (active_commit_counter[fu] != max_elements) &&
          (catchup[fu] || (!catchup[fu] && ~|catchup));

      if (commit_insn_q.is_ordered) begin
        // Port/FU 0 handles all elements sequentially; other FUs handle 0
        if (fu == 0) begin
          commit_counter_en[fu] = commit_operation_valid[fu] &&
              ((commit_insn_q.is_load && vrf_req_valid_d && vrf_req_ready_d) ||
               (!commit_insn_q.is_load && vrf_rvalid_i[0] && vrf_re_o[0] &&
                (!commit_insn_q.is_indexed || vrf_rvalid_i[1])));
        end else begin
          commit_counter_en[fu] = 1'b0;
        end
      end else begin
        // Default value
        commit_counter_en[fu] = commit_operation_valid[fu] &&
            ((commit_insn_q.is_load && vrf_req_valid_d && vrf_req_ready_d) ||
             (!commit_insn_q.is_load && vrf_rvalid_i[0] && vrf_re_o[0] &&
              (!commit_insn_q.is_indexed || vrf_rvalid_i[1])));
      end

      // reset commit counter for the next segment
      commit_counter_load[fu] = commit_insn_start || seg_completed;
      commit_counter_d[fu]    = (commit_insn_q.vstart >> $clog2(N_FU*ELENB)) << $clog2(ELENB);
      if (commit_insn_q.vstart[$clog2(N_FU*ELENB)-1:$clog2(ELENB)] > fu)
        commit_counter_d[fu] += ELENB;
      else if (commit_insn_q.vstart[idx_width(N_FU*ELENB)-1:$clog2(ELENB)] == fu)
        commit_counter_d[fu] += commit_insn_q.vstart[$clog2(ELENB)-1:0];
      commit_operation_last[fu]  = commit_operation_valid[fu] && ((max_elements - active_commit_counter[fu]) <= (commit_is_single_element_operation ? commit_single_element_size : ELENB));
      commit_counter_delta[fu]   = !commit_operation_valid[fu] ? vlen_t'('d0) : commit_is_single_element_operation ? vlen_t'(commit_single_element_size) : commit_operation_last[fu] ? (max_elements - active_commit_counter[fu]) : vlen_t'(ELENB);
      commit_counter_max[fu]     = max_elements;
    end
  end

  assign vd_elem_id = commit_insn_q.is_ordered ? (active_commit_counter[0] >> $clog2(N_FU*ELENB)) : (active_commit_counter[N_FU-1] >> $clog2(ELENB));

  for (genvar port = 0; port < NrMemPorts; port++) begin: gen_mem_counter_proc
    // The total amount of elements we have to work through
    vlen_t max_elements, max_idx_elements;
    vlen_t beat_index;

    always_comb begin

      if (mem_spatz_req.op_mem.is_ordered) begin
        if (port == 0) begin
          max_elements = mem_spatz_req.vl;
        end else begin
          max_elements = '0;
        end
      end else if (NrMemPorts == 1) begin
        max_elements = mem_spatz_req.vl;
      end else begin
        // Default value
        max_elements = (mem_spatz_req.vl >> $clog2(NrMemPorts*MemDataWidthB)) << $clog2(MemDataWidthB);

        if (NrMemPorts == 1)
          max_elements = mem_spatz_req.vl;
        else
          if (mem_spatz_req.vl[$clog2(MemDataWidthB) +: $clog2(NrMemPorts)] > port)
            max_elements += MemDataWidthB;
          else if (mem_spatz_req.vl[$clog2(MemDataWidthB) +: $clog2(NrMemPorts)] == port)
            max_elements += mem_spatz_req.vl[$clog2(MemDataWidthB)-1:0];
      end

      mem_operation_valid[port] =
          mem_insn_active && (max_elements != active_mem_counter[port]);

      if (mem_spatz_req.op_mem.is_ordered) begin
        if (port == 0) begin
          mem_counter_en[port] = mem_operation_valid[port] && spatz_mem_req_ready[port] && spatz_mem_req_valid_d[port];
        end else begin
          mem_counter_en[port] = 1'b0;
        end
      end else begin
        // Default value
        mem_counter_en[port] = mem_operation_valid[port] && spatz_mem_req_ready[port] && spatz_mem_req_valid_d[port];
      end

      mem_operation_last[port]  = mem_operation_valid[port] && ((max_elements - active_mem_counter[port]) <= (mem_is_single_element_operation ? mem_single_element_size : MemDataWidthB));
      // reset mem counter for the next segment
      mem_counter_load[port]    = mem_insn_start || seg_completed;
      mem_counter_d[port]       = (mem_spatz_req.vstart >> $clog2(NrMemPorts*MemDataWidthB)) << $clog2(MemDataWidthB);
      if (NrMemPorts == 1)
        mem_counter_d[port] = mem_spatz_req.vstart;
      else
        if (mem_spatz_req.vstart[$clog2(MemDataWidthB) +: $clog2(NrMemPorts)] > port)
          mem_counter_d[port] += MemDataWidthB;
        else if (mem_spatz_req.vstart[$clog2(MemDataWidthB) +: $clog2(NrMemPorts)] == port)
          mem_counter_d[port] += mem_spatz_req.vstart[$clog2(MemDataWidthB)-1:0];

      // Stall the counter on Phase 0 of a boundary-crossing element
      if (mem_crosses_boundary[port] && split_phase_q[port] == 1'b0) begin
        mem_counter_delta[port] = 'd0;
        mem_idx_counter_delta[port] = 'd0;
      end else begin
        mem_counter_delta[port] = mem_is_single_element_operation ? mem_single_element_size : mem_operation_last[port] ? (max_elements - active_mem_counter[port]) : MemDataWidthB;
        mem_idx_counter_delta[port] = mem_idx_single_element_size;
      end

      mem_counter_max[port] = max_elements;

      beat_index  = active_mem_counter[port] >> $clog2(MemDataWidthB);
      if (mem_is_single_element_operation)
        mem_len_bytes_d[port] = mem_single_element_size;
      else
        mem_len_bytes_d[port] = mem_spatz_req.vl -
            (beat_index << $clog2(BeatBytes));

      // Index counter

      // The following logic is intended to decide if indices need to be fetched from the VRF
      // The logic is as follows:
      // We calculate how many indices are expected to be fetched from the VRF for this port
      // This signal gives more flexibility in index fetching especially if SEW and index width are different

      // E.g. vl=2 SEW=16 index_width=32 and 32b config
      // port 0 is the only port sending memory requests
      // But index needs to be fetched corresponding to 2 ports - port 0 and port 1
      // This signal is used to decide if we need to fetch next index or not

      max_idx_elements = (max_elements >> mem_spatz_req.vtype.vsew) << mem_spatz_req.op_mem.ew;
      mem_idx_vrf_fetch_pending[port] =
          mem_insn_active && (max_idx_elements != active_mem_idx_counter[port]);
      mem_idx_counter_d[port]     = mem_counter_d[port];
    end
  end

  ///////////
  // State //
  ///////////

  logic vlsu_rsp_valid_q; // register the instruction finish signal
  logic v0_t_is_ready_q;
  logic v0_t_read_done;
  `FFLARNC(v0_t_read_done,1'b1,v0_t_is_ready,vlsu_rsp_valid_o,1'b0,clk_i,rst_ni);
  `FF(v0_t_is_ready_q,v0_t_is_ready,'0);

  logic [NrMemPorts-1:0] rsp_is_split;
  logic [NrMemPorts-1:0] rsp_phase_q, rsp_phase_d;
  logic [NrMemPorts-1:0][63:0] rsp_buffer_q, rsp_buffer_d;
  `FF(rsp_phase_q, rsp_phase_d, '0)
  `FF(rsp_buffer_q, rsp_buffer_d, '0)

  addr_offset_t [NrMemPorts-1:0] rsp_split_offset;
  logic         [NrMemPorts-1:0] split_queue_full;

  for (genvar port = 0; port < NrMemPorts; port++) begin: gen_split_queue
    cc_fifo #(
      .DataWidth(1 + $bits(addr_offset_t)),
      .Depth    (NrOutstandingLoads)
    ) i_split_queue (
      .clk_i(clk_i),
      .rst_ni(rst_ni),
      .flush_i(1'b0),
      .push_i(spatz_mem_req_valid_d[port] && spatz_mem_req_ready[port] && mem_is_load && !split_phase_q[port]),
      .data_i({mem_crosses_boundary[port], mem_req_addr_offset[port]}),
      .pop_i(rob_push[port] && (state_q == VLSU_RunningLoad || state_q == VLSU_ReadingV0_t)),
      .data_o({rsp_is_split[port], rsp_split_offset[port]}),
      .empty_o(), .full_o(split_queue_full[port]), .usage_o()
    );
  end

  always_comb begin: p_state
    // Maintain state
    state_d = state_q;
    write_pending = 1'b0;

    for (int port = 0; port < NrMemPorts; port++) begin
      write_pending |= (spatz_mem_req_o[port].write & spatz_mem_req_valid_q[port]);
    end

    unique case (state_q)
      VLSU_RunningLoad: begin
        if(commit_insn_valid && !commit_insn_q.vm && !v0_t_read_done
           && (commit_insn_q.is_load || &rob_empty))
          state_d = VLSU_ReadingV0_t;
        else if (commit_insn_valid && !commit_insn_q.is_load)
          if (&rob_empty)
            state_d = VLSU_RunningStore;
      end

      VLSU_ReadingV0_t:
        if(v0_t_is_ready & ~v0_t_is_ready_q) begin
          state_d = VLSU_RunningLoad;
          if (commit_insn_valid && !commit_insn_q.is_load)
            state_d = VLSU_RunningStore;
        end
        else state_d = state_q;

      VLSU_RunningStore: begin
        if (!store_lookahead_active_q && commit_insn_valid && !commit_insn_q.vm &&
            !v0_t_read_done
            && (!commit_insn_q.is_load || (&rob_empty && !write_pending)))
          state_d = VLSU_ReadingV0_t;
        else if (!store_lookahead_active_q && commit_insn_valid && commit_insn_q.is_load &&
                 &rob_empty && !write_pending)
          state_d = VLSU_RunningLoad;
      end

      default:;
    endcase
  end: p_state

  //////////////////////////
  // Memory/VRF Interface //
  //////////////////////////

  // Memory request signals
  id_t  [NrMemPorts-1:0]                   mem_req_id;
  logic [NrMemPorts-1:0][MemDataWidth-1:0] mem_req_data;
  logic [NrMemPorts-1:0]                   mem_req_svalid;
  logic [NrMemPorts-1:0][ELEN/8-1:0]       mem_req_strb;
  logic [NrMemPorts-1:0]                   mem_req_lvalid;
  logic [NrMemPorts-1:0]                   mem_req_last;

  // Number of pending requests
  logic [NrMemPorts-1:0][PendingCntWidth-1:0] mem_pending_d, mem_pending_q;
  logic [NrMemPorts-1:0] mem_pending;
  logic [NrMemPorts-1:0] mem_pending_full;
  `FF(mem_pending_q, mem_pending_d, '{default: '0})
  always_comb begin : proc_load_mem_pending
    // Maintain state
    mem_pending_d = mem_pending_q;

    for (int port = 0; port < NrMemPorts; port++) begin
      mem_pending[port] = mem_pending_q[port] != '0;
      mem_pending_full[port] = (mem_pending_q[port] >= PendingCntWidth'(NrOutstandingLoads));

      // New request sent
      if (mem_is_load && spatz_mem_req_valid_d[port] && spatz_mem_req_ready[port] && !split_phase_q[port])
        mem_pending_d[port]++;

      // Response used
      if (load_rob_pop[port])
        mem_pending_d[port]--;
    end
  end

  // Generate masking based on v0.t
  logic [VLEN-1:0] vm_masking;

  always_comb begin
    vm_masking = '1;
    if(!commit_insn_q.vm) begin
      case (commit_insn_q.vsew)
        // i < (VLEN/vsew)*8 where 8 --> max lmul
        EW_8:for(int i=0;i<VLEN;i=i+1)begin
          vm_masking[i*1+:1] = {1{operand_v0_t_q[i]}};
        end
        EW_16:for(int i=0;i<(VLEN/2);i=i+1)begin
          vm_masking[i*2+:2] = {2{operand_v0_t_q[i]}};
        end
        EW_32: for(int i=0;i<(VLEN/4);i=i+1)begin
          vm_masking[i*4+:4] = {4{operand_v0_t_q[i]}};
        end
        default: if (MAXEW == EW_64) for(int i=0;i<(VLEN/8);i=i+1)begin
          vm_masking[i*8+:8] = {8{operand_v0_t_q[i]}};
        end
      endcase
    end
  end

  vlen_t [NrMemPorts-1:0] mem_slice_base;
  vlen_t [NrMemPorts-1:0] commit_slice_base;

  always_comb begin
    for (int unsigned port = 0; port < NrMemPorts; port++) begin
      mem_slice_base[port] = (active_mem_counter[port] >> $clog2(ELENB)) * VRFWordBWidth;
      commit_slice_base[port] = (active_commit_counter[port] >> $clog2(ELENB)) * VRFWordBWidth;
    end
  end


  // Intermediate wbe, before vm_masking.
  vrf_be_t load_wbe;

  // Monitor the vm_wbe selected from vm_masking
  vrf_be_t vm_wbe;

  // Select 8-bit masking for each port, before reordering according to rs1
  logic [NrMemPorts-1:0][ELEN/8-1:0] vm_wbe_store;

  // Intermediate strb, before vm_masking.
  logic [NrMemPorts-1:0][ELEN/8-1:0] store_strb;

  // To monitor the vm_masking on each port.
  logic [NrMemPorts-1:0][ELEN/8-1:0] vm_strb;

  always_comb begin
    for (int port = 0; port < NrMemPorts; port++) begin
      // Calculate the start of the 8-byte word this port is currently processing.
      if (mem_spatz_req.op_mem.is_ordered && port == 0) begin
        // For ordered operations, extract the mask chunk for Port 0's current element position
        vm_wbe_store[port] = mem_spatz_req.op_mem.vm ? {ELENB{1'b1}} :
            vm_masking[((active_mem_counter[0] >> $clog2(ELENB)) << $clog2(ELENB)) +: ELENB];
      end else begin
        // Default Spatz parallel mask extraction
        vm_wbe_store[port] = mem_spatz_req.op_mem.vm ? {ELENB{1'b1}} :
            vm_masking[mem_slice_base[port] + port*ELENB +: ELENB];
      end
    end
  end

  // While store_lookahead_active_q is set, commit_insn_q holds the next op; only let
  // it prefetch VRF data into the ROB if it is also a unit-stride unmaksed contiguous store.
  assign store_vrf_read_en =
      (state_q == VLSU_RunningStore) && !(|rob_full) && |commit_operation_valid &&
      (!store_lookahead_active_q || store_lookahead_insn);

  // verilator lint_off LATCH
  always_comb begin
    load_wbe = '0;

    vrf_raddr_o     = (state_q == VLSU_ReadingV0_t)? {v0_t_vreg_addr_hi, v0_t_vreg_addr_lo}:{vs2_vreg_addr, vd_vreg_addr};
    vrf_re_o        = '0;
    vrf_req_d       = '0;
    vrf_req_valid_d = 1'b0;

    rob_wdata = '0;
    rob_wid   = '0;
    rob_push     = '0;
    rob_pop      = '0;
    load_rob_pop = '0;
    rob_req_id   = '0;

    rsp_phase_d  = rsp_phase_q;
    rsp_buffer_d = rsp_buffer_q;

    mem_req_id     = '0;
    mem_req_data   = '0;
    mem_req_strb   = '0;
    mem_req_svalid = '0;
    mem_req_lvalid = '0;
    mem_req_last   = '0;

    // Propagate request ID
    vrf_req_d.rsp.id    = commit_insn_q.id;

    // response is valid only on the last segment commit
    if (commit_is_segmented)
      vrf_req_d.rsp_valid = commit_insn_valid && &commit_port_finished_d &&
          mem_insn_finished_q[commit_insn_q.id] && (seg_cnt_q == (commit_seg_nf[2:0] - 3'd1));
    else
      vrf_req_d.rsp_valid = commit_insn_valid && &commit_port_finished_d &&
          mem_insn_finished_q[commit_insn_q.id];

    // Request indexes
    vrf_re_o[1] = (state_q == VLSU_ReadingV0_t)? 1'b1:mem_is_indexed; // for indexed load/store we need to read vs2
    if (state_q == VLSU_ReadingV0_t)
      vrf_re_o[0] = 1'b1;

    vs2_elem_id_d = vs2_elem_id_q;

    // Advance to the next index word only when no port that still has indices to consume needs the current one
    if (mem_is_indexed && |mem_idx_vrf_fetch_pending && !(|(mem_idx_vrf_fetch_pending & mem_idx_word_ok)))
      vs2_elem_id_d = vs2_elem_id_q + 1;
    if (mem_spatz_req_ready)
      vs2_elem_id_d = '0;

    // Keep the store path active while the previous store drains its last ROB beat
    if (!store_lookahead_active_q && commit_insn_valid && commit_insn_q.is_load) begin
      // If we have a valid element in the buffer, put it back to the register file
      if (state_q == VLSU_RunningLoad && |commit_operation_valid) begin
        // Enable write back to the VRF if we have a valid element in all buffers that still have to write something back.
        vrf_req_d.waddr = vd_vreg_addr;
        // rob_rvalid: data is in the rob ready to be written back to VRF
        vrf_req_valid_d = &(rob_rvalid | ~mem_pending) && |mem_pending && (commit_insn_q.vm || v0_t_read_done);
        for (int unsigned port = 0; port < NrMemPorts; port++) begin
          automatic logic [63:0] data = rob_rdata[port];

          // Shift data to correct position if we have an unaligned memory request
          if (MAXEW == EW_32)
            unique case ((!commit_insn_q.is_unit_strided) ? vreg_addr_offset[port] : commit_insn_q.rs1[1:0])
              2'b01: data   = {data[7:0], data[31:8]};
              2'b10: data   = {data[15:0], data[31:16]};
              2'b11: data   = {data[23:0], data[31:24]};
              default: data = data;
            endcase
          else
            unique case ((!commit_insn_q.is_unit_strided) ? vreg_addr_offset[port] : commit_insn_q.rs1[2:0])
              3'b001: data  = {data[7:0], data[63:8]};
              3'b010: data  = {data[15:0], data[63:16]};
              3'b011: data  = {data[23:0], data[63:24]};
              3'b100: data  = {data[31:0], data[63:32]};
              3'b101: data  = {data[39:0], data[63:40]};
              3'b110: data  = {data[47:0], data[63:48]};
              3'b111: data  = {data[55:0], data[63:56]};
              default: data = data;
            endcase

          // Pop stored element and free space in buffer
          load_rob_pop[port] = rob_rvalid[port] && vrf_req_valid_d &&
                               vrf_req_ready_d && commit_counter_en[port];
          rob_pop[port]      = load_rob_pop[port];

          // Shift data to correct position if we have a strided memory access
          if (!commit_insn_q.is_unit_strided)
            if (MAXEW == EW_32)
              unique case (active_commit_counter[port][1:0])
                2'b01: data   = {data[23:0], data[31:24]};
                2'b10: data   = {data[15:0], data[31:16]};
                2'b11: data   = {data[7:0], data[31:8]};
                default: data = data;
              endcase
            else
              unique case (active_commit_counter[port][2:0])
                3'b001: data  = {data[55:0], data[63:56]};
                3'b010: data  = {data[47:0], data[63:48]};
                3'b011: data  = {data[39:0], data[63:40]};
                3'b100: data  = {data[31:0], data[63:32]};
                3'b101: data  = {data[23:0], data[63:24]};
                3'b110: data  = {data[15:0], data[63:16]};
                3'b111: data  = {data[7:0], data[63:8]};
                default: data = data;
              endcase

          if (commit_insn_q.is_ordered && port == 0) begin
            vrf_req_d.wdata[ELEN * ((active_commit_counter[0] >> $clog2(ELENB)) % NrMemPorts) +: ELEN] = data;
          end else begin
            vrf_req_d.wdata[ELEN*port +: ELEN] = data;
          end

          // Create write byte enable mask for register file
          if (commit_counter_en[port])
            if (commit_is_single_element_operation) begin
              automatic logic [$clog2(ELENB)-1:0] shift = active_commit_counter[port][$clog2(ELENB)-1:0];
              automatic logic [ELENB-1:0] mask          = '1;
              case (commit_insn_q.vsew)
                EW_8 : mask   = 1;
                EW_16: mask   = 3;
                EW_32: mask   = 15;
                default: mask = '1;
              endcase

              if (commit_insn_q.is_ordered && port == 0) begin
                load_wbe[ELENB * ((active_commit_counter[0] >> $clog2(ELENB)) % NrMemPorts) +: ELENB] = (mask << shift);
              end else begin
                load_wbe[ELENB*port +: ELENB] = (mask << shift);
              end

              vm_wbe = vm_masking[commit_slice_base[port] +: VRFWordBWidth];
              vrf_req_d.wbe = load_wbe & vm_wbe;
            end
            else begin
              for (int unsigned k = 0; k < ELENB; k++) begin
                if (commit_insn_q.is_ordered && port == 0) begin
                  load_wbe[ELENB * ((active_commit_counter[0] >> $clog2(ELENB)) % NrMemPorts) + k] = (k < commit_counter_delta[port]);
                end else begin
                  load_wbe[ELENB*port+k] = (k < commit_counter_delta[port]);
                end
                vrf_req_d.wbe = load_wbe & (commit_insn_q.vm ? {VRFWordBWidth{1'b1}} : vm_masking[commit_slice_base[port] +: VRFWordBWidth]);
              end
            end
        end
      end

      for (int unsigned port = 0; port < NrMemPorts; port++) begin
        automatic logic mem_rsp_arrived;
        automatic logic [63:0] phase0_mask;

`ifdef MEMPOOL_SPATZ
        rob_wid[port] = spatz_mem_rsp_i[port].id;
`endif
        mem_rsp_arrived = spatz_mem_rsp_valid_i[port] && (state_q == VLSU_RunningLoad || state_q == VLSU_ReadingV0_t) && store_count_q[port] == '0;

        if (mem_rsp_arrived) begin
          if (rsp_is_split[port] && rsp_phase_q[port] == 1'b0) begin
            // Phase 0: Buffer response, suppress ROB push
            rsp_buffer_d[port] = spatz_mem_rsp_i[port].data;
            rsp_phase_d[port]  = 1'b1;
            rob_push[port]     = 1'b0;
          end else begin
            // Phase 1 (or normal un-split response): Push merged result to ROB
            if (rsp_is_split[port]) begin
              phase0_mask       = ~((64'h1 << (rsp_split_offset[port] * 8)) - 1);
              rob_wdata[port]   = (rsp_buffer_q[port] & phase0_mask) | (spatz_mem_rsp_i[port].data & ~phase0_mask);
              rsp_phase_d[port] = 1'b0;
            end else begin
              rob_wdata[port]   = spatz_mem_rsp_i[port].data;
            end
            rob_push[port]      = 1'b1;
          end
        end

        // Bypass for split_phase_q=1 because the buffers are not used
        // Bypass offset_queue_full if !mem_req_uses_offset_queue
        if ((split_phase_q[port] || (!mem_pending_full[port] &&
             !(mem_req_uses_offset_queue && offset_queue_full[port]))) &&
            mem_operation_valid[port]) begin
          rob_req_id[port]     = spatz_mem_req_ready[port] & spatz_mem_req_valid_d[port];
          mem_req_lvalid[port] = (!mem_is_indexed || (vrf_rvalid_i[1] && mem_idx_word_ok[port])) &&
                                 mem_spatz_req.op_mem.is_load &&
                                 !stall_until_spatz_mem_req_empty;
          mem_req_id[port]     = rob_id[port];
          mem_req_last[port]   = mem_operation_last[port] && (!mem_crosses_boundary[port] || split_phase_q[port]);
        end
      end
    // Store operation
    end else begin
      for (int unsigned port = 0; port < NrMemPorts; port++) begin
        vm_strb[port] = vm_wbe_store[port];

        // Read element from buffer and execute memory request
        if (store_vrf_read_en) begin
          vrf_re_o[0] = 1'b1;

          if (commit_insn_q.is_ordered && port == 0) begin
            // Extract the specific 64-bit chunk Port 0 currently needs from the 256-bit word
            rob_wdata[port] = vrf_rdata_i[0][ELEN * ((active_commit_counter[0] >> $clog2(ELENB)) % NrMemPorts) +: ELEN];
          end else begin
            rob_wdata[port] = vrf_rdata_i[0][ELEN*port +: ELEN];
          end

          rob_wid[port]    = rob_id[port];
          // Prevent unused ROBs from filling up and causing a deadlock
          rob_req_id[port] = vrf_rvalid_i[0] &&
                             (!commit_insn_q.is_indexed || vrf_rvalid_i[1]) &&
                             commit_operation_valid[port] &&
                             (!commit_insn_q.is_ordered || port == 0);
          rob_push[port]   = rob_req_id[port];
        end

        // Read element from buffer and execute memory request
        if (mem_operation_valid[port]) begin
          automatic logic [63:0] data = rob_rdata[port];

          // Shift data to lsb if we have a strided or indexed memory access
          if (!mem_is_unit_strided)
            if (MAXEW == EW_32)
              unique case (active_mem_counter[port][1:0])
                2'b01: begin
                  data          = {data[7:0], data[31:8]};
                  vm_strb[port] = {vm_wbe_store[port][0],   vm_wbe_store[port][3:1]};
                end
                2'b10: begin
                  data          = {data[15:0], data[31:16]};
                  vm_strb[port] = {vm_wbe_store[port][1:0], vm_wbe_store[port][3:2]};
                end
                2'b11: begin
                  data          = {data[23:0], data[31:24]};
                  vm_strb[port] = {vm_wbe_store[port][2:0], vm_wbe_store[port][3]};
                end
                default: vm_strb[port] = vm_wbe_store[port];
              endcase
            else
              // Shift vm_masking along with data
              unique case (active_mem_counter[port][2:0])
                3'b001: begin
                  data = {data[7:0], data[63:8]};
                  vm_strb[port] = {vm_wbe_store[port][0],vm_wbe_store[port][7:1]};
                end
                3'b010: begin
                  data = {data[15:0], data[63:16]};
                  vm_strb[port] = {vm_wbe_store[port][1:0],vm_wbe_store[port][7:2]};
                end
                3'b011: begin
                  data = {data[23:0], data[63:24]};
                  vm_strb[port] = {vm_wbe_store[port][2:0],vm_wbe_store[port][7:3]};
                end
                3'b100: begin
                  data = {data[31:0], data[63:32]};
                  vm_strb[port] = {vm_wbe_store[port][3:0],vm_wbe_store[port][7:4]};
                end
                3'b101: begin
                  data = {data[39:0], data[63:40]};
                  vm_strb[port] = {vm_wbe_store[port][4:0],vm_wbe_store[port][7:5]};
                end
                3'b110: begin
                  data = {data[47:0], data[63:48]};
                  vm_strb[port] = {vm_wbe_store[port][5:0],vm_wbe_store[port][7:6]};
                end
                3'b111: begin
                  data = {data[55:0], data[63:56]};
                  vm_strb[port] = {vm_wbe_store[port][6:0],vm_wbe_store[port][7]};
                end
                default: vm_strb[port] = vm_wbe_store[port]; // Do nothing
              endcase

          // Shift data to correct position if we have an unaligned memory request
          if (MAXEW == EW_32)
              unique case ((!mem_is_unit_strided) ? mem_req_addr_offset[port] : mem_spatz_req.rs1[1:0])
                2'b01: begin
                  mem_req_data[port] = {data[23:0], data[31:24]};
                  vm_strb[port]      = {vm_strb[port][2:0], vm_strb[port][3]};
                end
                2'b10: begin
                  mem_req_data[port] = {data[15:0], data[31:16]};
                  vm_strb[port]      = {vm_strb[port][1:0], vm_strb[port][3:2]};
                end
                2'b11: begin
                  mem_req_data[port] = {data[7:0], data[31:8]};
                  vm_strb[port]      = {vm_strb[port][0], vm_strb[port][3:1]};
                end
                default: mem_req_data[port] = data;
              endcase
          else
            unique case ((!mem_is_unit_strided) ? mem_req_addr_offset[port] : mem_spatz_req.rs1[2:0])
              3'b001: begin
                // Reoreder vm_masking along with data
                mem_req_data[port]  = {data[55:0], data[63:56]};
                vm_strb[port] = {vm_strb[port][6:0],vm_strb[port][7]};
              end
              3'b010: begin
                mem_req_data[port]  = {data[47:0], data[63:48]};
                vm_strb[port] = {vm_strb[port][5:0],vm_strb[port][7:6]};
              end
              3'b011: begin
                mem_req_data[port]  = {data[39:0], data[63:40]};
                vm_strb[port] = {vm_strb[port][4:0],vm_strb[port][7:5]};
              end
              3'b100: begin
                mem_req_data[port]  = {data[31:0], data[63:32]};
                vm_strb[port] = {vm_strb[port][3:0],vm_strb[port][7:4]};
              end
              3'b101: begin
                mem_req_data[port]  = {data[23:0], data[63:24]};
                vm_strb[port] = {vm_strb[port][2:0],vm_strb[port][7:3]};
              end
              3'b110: begin
                mem_req_data[port]  = {data[15:0], data[63:16]};
                vm_strb[port] = {vm_strb[port][1:0],vm_strb[port][7:2]};
              end
              3'b111: begin
                mem_req_data[port]  = {data[7:0], data[63:8]};
                vm_strb[port] = {vm_strb[port][0],vm_strb[port][7:1]};
              end
              default: begin
                mem_req_data[port] = data;
                vm_strb[port] = vm_strb[port];
              end
            endcase

          mem_req_svalid[port] =
              rob_rvalid[port] &&
              (!mem_is_indexed || (vrf_rvalid_i[1] && mem_idx_word_ok[port])) &&
              !mem_spatz_req.op_mem.is_load && (mem_spatz_req.op_mem.vm || v0_t_read_done) &&
              !stall_until_spatz_mem_req_empty;
          mem_req_id[port]     = rob_rid[port];
          mem_req_last[port]   = mem_operation_last[port] && (!mem_crosses_boundary[port] || split_phase_q[port]);
          rob_pop[port]        = spatz_mem_req_valid_d[port] && spatz_mem_req_ready[port] && (!mem_crosses_boundary[port] || split_phase_q[port]);

          // Create byte enable signal for memory request
          if (mem_is_single_element_operation) begin
            automatic logic [$clog2(ELENB)-1:0] shift =
                (!mem_is_unit_strided) ? mem_req_addr_offset[port] :
                (active_mem_counter[port][$clog2(ELENB)-1:0] +
                 mem_spatz_req.rs1[int'(MAXEW)-1:0]);
            automatic logic [MemDataWidthB-1:0] mask  = '1;
            case (mem_spatz_req.vtype.vsew)
              EW_8 : mask   = 1;
              EW_16: mask   = 3;
              EW_32: mask   = 15;
              default: mask = '1;
            endcase

            if (mem_crosses_boundary[port] && split_phase_q[port]) begin
              // Phase 1: Apply the upper bits of the mask that spilled over
              store_strb[port] = mask >> (ELENB - shift);
            end else begin
              // Phase 0: Apply the standard shifted mask (truncated to 8 bits)
              store_strb[port] = mask << shift;
            end

            mem_req_strb[port] = store_strb[port] & vm_strb[port];
          end
          else begin
            for (int unsigned k = 0; k < ELENB; k++) begin
              store_strb[port][k] = k < mem_counter_delta[port];
            end
            mem_req_strb[port] = store_strb[port] &
                (mem_spatz_req.op_mem.vm ? {ELENB{1'b1}} :
                 vm_masking[mem_slice_base[port] + port*ELENB +: ELENB]);
          end
        end
      end
    end
  end
  // verilator lint_on LATCH

  // Create memory requests
  typedef struct packed {
    spatz_mem_req_t req;
    vlen_t len_bytes;
    logic  contiguous;
    logic  last;
    logic [1:0] rolling_id;
  } spatz_mem_req_with_sideband_t;

  logic mem_group_last;
  always_comb begin : proc_mem_group_last
    mem_group_last = |spatz_mem_req_accept;
    for (int p = 0; p < NrMemPorts; p++) begin
      if (mem_operation_valid[p]) begin
        mem_group_last &= spatz_mem_req_accept[p] && mem_req_last[p];
      end
    end
  end

  for (genvar port = 0; port < NrMemPorts; port++) begin : gen_mem_req
    spatz_mem_req_with_sideband_t mem_req_with_sideband_d, mem_req_with_sideband_q;

    // gate output handshake to prevent mismatch rolling_id and rd_ptr
    assign rolling_id_accept[port]     = (mem_rolling_id_q[port] == rolling_id_rd_ptr_d);
    assign spatz_mem_req_valid_d[port] =
        spatz_mem_req_valid[port] && !rolling_id_full &&
        (!lockstep_en || lockstep_can_push);
    assign spatz_mem_req_accept[port]  = spatz_mem_req_valid_d[port] && spatz_mem_req_ready[port];
    assign spatz_mem_req_valid_o[port] = spatz_mem_req_valid_q[port] && rolling_id_accept[port];

    always_comb begin : proc_mem_req_with_sideband_d
      mem_req_with_sideband_d.req        = spatz_mem_req[port];
      mem_req_with_sideband_d.len_bytes  = mem_len_bytes_d[port];
      mem_req_with_sideband_d.contiguous = mem_contiguous;
      mem_req_with_sideband_d.last       = mem_group_last;
      mem_req_with_sideband_d.rolling_id = rolling_id_wr_ptr_q;
    end

    cc_spill_register #(
      .data_t(spatz_mem_req_with_sideband_t)
    ) i_spatz_mem_req_register (
      .clk_i   (clk_i                      ),
      .rst_ni  (rst_ni                     ),
      .clr_i   (1'b0),
      .data_i  (mem_req_with_sideband_d    ),
      .valid_i (spatz_mem_req_valid_d[port]),
      .ready_o (spatz_mem_req_ready[port]  ),
      .data_o  (mem_req_with_sideband_q    ),
      .valid_o (spatz_mem_req_valid_q[port]),
      .ready_i (spatz_mem_req_ready_i[port] && rolling_id_accept[port])
    );

    always_comb begin: proc_mem_req_with_sideband_q
      spatz_mem_req_o[port]  = mem_req_with_sideband_q.req;
      mem_len_bytes_q[port]  = mem_req_with_sideband_q.len_bytes;
      mem_contiguous_q[port] = mem_req_with_sideband_q.contiguous;
      mem_last_q[port]       = mem_req_with_sideband_q.last;
      mem_rolling_id_q[port] = mem_req_with_sideband_q.rolling_id;
    end
`ifdef MEMPOOL_SPATZ
    // ID is required in Mempool-Spatz
    assign spatz_mem_req[port].id    = mem_req_id[port];
    assign spatz_mem_req[port].addr  = mem_req_addr[port];
    assign spatz_mem_req[port].mode  = '0; // Request always uses user privilege level
    assign spatz_mem_req[port].size  = mem_spatz_req.vtype.vsew[1:0];
    assign spatz_mem_req[port].write = !mem_is_load;
    assign spatz_mem_req[port].strb  = mem_req_strb[port];
    assign spatz_mem_req[port].data  = mem_req_data[port];
    assign spatz_mem_req[port].last  = mem_req_last[port];
    assign spatz_mem_req[port].spec  = 1'b0; // Request is never speculative
    assign spatz_mem_req_valid[port] = mem_req_svalid[port] || mem_req_lvalid[port];
`else
    assign spatz_mem_req[port].addr  = mem_req_addr[port];
    assign spatz_mem_req[port].write = !mem_is_load;
    assign spatz_mem_req[port].amo   = lsu_pkg::AMONone;
    assign spatz_mem_req[port].data  = mem_req_data[port];
    assign spatz_mem_req[port].strb  = mem_req_strb[port];
    assign spatz_mem_req[port].user  = '0;
    assign spatz_mem_req_valid[port] =
        (state_q == VLSU_RunningLoad || state_q == VLSU_RunningStore) &&
        (mem_req_svalid[port] || mem_req_lvalid[port]) &&
        (!mem_spatz_req.op_mem.is_ordered || (port == 0));
`endif
  end

  always_comb begin : proc_head_len_bytes
    spatz_mem_len_bytes_o  = '0;
    spatz_mem_contiguous_o = 1'b0;
    spatz_mem_last_o       = 1'b0;
    for (int p = NrMemPorts-1; p >= 0; p--) begin
      if (spatz_mem_req_valid_o[p]) begin
        spatz_mem_len_bytes_o  = mem_len_bytes_q[p];
        spatz_mem_contiguous_o = mem_contiguous_q[p];
        spatz_mem_last_o       = mem_last_q[p];
      end
    end
  end

  ////////////////
  // Assertions //
  ////////////////

  if (MemDataWidth != ELEN)
    $error("[spatz_vlsu] The memory data width needs to be equal to %d.", ELEN);

  if (NrMemPorts != N_FU)
    $error("[spatz_vlsu] The number of memory ports needs to be equal to the number of FUs.");

  if (NrMemPorts != 2**$clog2(NrMemPorts))
    $error("[spatz_vlsu] The NrMemPorts parameter needs to be a power of two");

  `ASSERT_INIT(BufCoversTcdmLatency, (BufDepth > TcdmRespLatency))
  `ASSERT_INIT(OutstandingCoversBuf, (NrOutstandingLoads >= BufDepth))

  `ASSERT(VlsuNonEmptyOp_A,
          spatz_req_valid_i && (spatz_req_i.ex_unit == LSU) |->
          (spatz_req_i.vl != '0) && (spatz_req_i.vstart < spatz_req_i.vl))

  `ASSERT(VlsuNoSimultaneousLoadStoreFinish_A,
          !(load_mem_finished && str_mem_finished))

  `ASSERT(VlsuNoLoadStateWhileWritePending_A,
          !((state_q == VLSU_RunningLoad) && write_pending))

  `ASSERT(VlsuDirSwitchMaskReady_A,
          (((state_q == VLSU_RunningStore) && (state_d == VLSU_RunningLoad)) ||
           ((state_q == VLSU_RunningLoad)  && (state_d == VLSU_RunningStore))) |->
          (commit_insn_q.vm || v0_t_read_done))

endmodule : spatz_vlsu
