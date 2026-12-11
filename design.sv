// ============================================================================
// design.sv  -  FlooNoC-style multi-link NoC router (educational RTL)
// Inspired by: "FlooNoC: A 645 Gbps/link 0.15 pJ/B/hop Open-Source NoC ..."
//   * 5x5 router (Local, North, East, South, West)
//   * Wide physical links, whole packet header carried in PARALLEL wires
//     (dstX, dstY, srcID, tail) -> one flit per cycle, no header/tail flits
//   * No virtual channels: separate physical routers per link (req/rsp/wide)
//   * Static XY (dimension-ordered) routing, valid/ready hand-shake
//   * Wormhole locking (a packet owns an output until its tail flit passes)
//   * Round-robin arbitration, minimal input FIFOs, NO internal pipelining
//     (input FIFO -> route -> arbiter -> crossbar is combinational)
// Written in a conservative SV subset: runs in Icarus 12, Questa, VCS, Xcelium
// and is synthesizable (Cadence Genus) - flat vectors, no classes/queues.
// ============================================================================

// ---------------------------------------------------------------------------
// Small synchronous FIFO (minimal input buffer, DEPTH=2 by default)
// ---------------------------------------------------------------------------
module floo_fifo #(
  parameter int W     = 32,
  parameter int DEPTH = 2
)(
  input  logic         clk_i,
  input  logic         rst_ni,
  input  logic         valid_i,
  output logic         ready_o,
  input  logic [W-1:0] data_i,
  output logic         valid_o,
  input  logic         ready_i,
  output logic [W-1:0] data_o
);
  localparam int AW = (DEPTH > 1) ? $clog2(DEPTH) : 1;
  logic [W-1:0]  mem [0:DEPTH-1];
  logic [AW-1:0] rd_ptr, wr_ptr;
  logic [AW:0]   cnt;

  assign ready_o = (cnt != DEPTH);
  assign valid_o = (cnt != 0);
  assign data_o  = mem[rd_ptr];

  wire push = valid_i & ready_o;
  wire pop  = valid_o & ready_i;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      rd_ptr <= '0; wr_ptr <= '0; cnt <= '0;
    end else begin
      if (push) begin
        mem[wr_ptr] <= data_i;
        wr_ptr      <= (wr_ptr == DEPTH-1) ? '0 : wr_ptr + 1'b1;
      end
      if (pop) rd_ptr <= (rd_ptr == DEPTH-1) ? '0 : rd_ptr + 1'b1;
      cnt <= cnt + push - pop;
    end
  end
endmodule

// ---------------------------------------------------------------------------
// Single-link 5x5 router.  Instantiate one per physical link (req/rsp/wide).
// Flit layout (LSB -> MSB):  {payload[DATA_W], srcID[6], tail, dstY[3], dstX[3]}
// Port index: 0=Local 1=North 2=East 3=South 4=West
// ---------------------------------------------------------------------------
module floo_router #(
  parameter int DATA_W = 64,                  // 64 narrow, 512 wide (paper)
  parameter int NP     = 5,
  parameter int FIFO_D = 2,
  localparam int HDR_W = 13,
  localparam int FW    = HDR_W + DATA_W
)(
  input  logic                clk_i,
  input  logic                rst_ni,
  input  logic [2:0]          my_x_i,         // static routing info
  input  logic [2:0]          my_y_i,
  // input side (flat vectors: port i = [i*FW +: FW])
  input  logic [NP-1:0]       in_valid_i,
  output logic [NP-1:0]       in_ready_o,
  input  logic [NP*FW-1:0]    in_flit_i,
  // output side
  output logic [NP-1:0]       out_valid_o,
  input  logic [NP-1:0]       out_ready_i,
  output logic [NP*FW-1:0]    out_flit_o
);
  localparam int L=0, N=1, E=2, S=3, W=4;
  localparam int IW = (NP > 1) ? $clog2(NP) : 1;

  // header field positions
  localparam int DX_LO = 0, DY_LO = 3, TAIL_B = 6;

  // ---------------- input FIFOs ----------------
  logic [NP-1:0]    f_valid;
  logic [NP*FW-1:0] f_flit;
  logic [NP-1:0]    f_pop;

  genvar g;
  generate
    for (g = 0; g < NP; g++) begin : g_in
      floo_fifo #(.W(FW), .DEPTH(FIFO_D)) i_fifo (
        .clk_i, .rst_ni,
        .valid_i (in_valid_i[g]),
        .ready_o (in_ready_o[g]),
        .data_i  (in_flit_i[g*FW +: FW]),
        .valid_o (f_valid[g]),
        .ready_i (f_pop[g]),
        .data_o  (f_flit[g*FW +: FW])
      );
    end
  endgenerate

  // ---------------- XY routing (per input) ----------------
  logic [NP*NP-1:0] req;            // req[o*NP+i] : input i wants output o
  logic [2:0] dx, dy;
  integer i, o, k;
  integer state_o;

  always @(*) begin
    req = '0;
    for (i = 0; i < NP; i++) begin
      dx = f_flit[i*FW + DX_LO +: 3];
      dy = f_flit[i*FW + DY_LO +: 3];
      if (f_valid[i]) begin
        if      (dx > my_x_i) req[E*NP + i] = 1'b1;   // X first
        else if (dx < my_x_i) req[W*NP + i] = 1'b1;
        else if (dy > my_y_i) req[N*NP + i] = 1'b1;   // then Y
        else if (dy < my_y_i) req[S*NP + i] = 1'b1;
        else                  req[L*NP + i] = 1'b1;   // arrived
      end
    end
  end

  // ---------------- per-output arbiter + wormhole lock ----------------
  logic [NP-1:0]      locked;
  logic [NP*IW-1:0]   lock_idx;
  logic [NP*IW-1:0]   rr_ptr;
  logic [NP*NP-1:0]   gnt;                 // gnt[o*NP+i]
  logic [NP*IW-1:0]   win_idx;
  logic [NP*FW-1:0]   sw_flit;
  logic [IW-1:0]      p;
  integer             idx;
  logic               found;

  always @(*) begin
  gnt = '0;
  win_idx = '0;
  sw_flit = '0;
  out_valid_o = '0;
  f_pop = '0;
  k = 0;
  idx = 0;
    for (o = 0; o < NP; o++) begin
      found = 1'b0;
      p = '0;
      if (locked[o]) begin                            // wormhole: keep owner
        p = lock_idx[o*IW +: IW];
        if (req[o*NP + p]) begin found = 1'b1; end
      end else begin                                  // round-robin search
        for (k = 0; k < NP; k++) begin
          idx = (rr_ptr[o*IW +: IW] + k) % NP;
          if (!found && req[o*NP + idx]) begin
            found = 1'b1; p = idx[IW-1:0];
          end
        end
      end
      if (found) begin
        gnt[o*NP + p]       = 1'b1;
        win_idx[o*IW +: IW] = p;
        sw_flit[o*FW +: FW] = f_flit[p*FW +: FW];
        out_valid_o[o]      = 1'b1;
        if (out_ready_i[o]) f_pop[p] = 1'b1;          // pop winning input
      end
    end
  end

  assign out_flit_o = sw_flit;

  // lock / round-robin state update on every accepted flit
  always_ff @(posedge clk_i or negedge rst_ni) begin
  if (!rst_ni) begin
    locked <= '0;
    lock_idx <= '0;
    rr_ptr <= '0;
  end else begin
    for (state_o = 0; state_o < NP; state_o++) begin
      if (out_valid_o[state_o] && out_ready_i[state_o]) begin
        if (sw_flit[state_o*FW + TAIL_B]) begin
          locked[state_o] <= 1'b0;
          rr_ptr[state_o*IW +: IW] <=
            (win_idx[state_o*IW +: IW] == NP-1) ? '0
            : win_idx[state_o*IW +: IW] + 1'b1;
        end else begin
          locked[state_o] <= 1'b1;
          lock_idx[state_o*IW +: IW] <=
            win_idx[state_o*IW +: IW];
        end
      end
    end
  end
end
  
endmodule

// ---------------------------------------------------------------------------
// Multi-link wrapper: 3 independent physical routers (no virtual channels)
//   req  : narrow requests   (64-bit payload)
//   rsp  : narrow responses  (64-bit payload)
//   wide : bulk data         (512-bit payload)
// ---------------------------------------------------------------------------
module floo_router_multi #(
  parameter int NARROW_W = 64,
  parameter int WIDE_W   = 512,
  localparam int NP = 5,
  localparam int NFW = 13 + NARROW_W,
  localparam int WFW = 13 + WIDE_W
)(
  input  logic clk_i, rst_ni,
  input  logic [2:0] my_x_i, my_y_i,
  input  logic [NP-1:0] req_in_valid_i,  output logic [NP-1:0] req_in_ready_o,
  input  logic [NP*NFW-1:0] req_in_flit_i,
  output logic [NP-1:0] req_out_valid_o, input  logic [NP-1:0] req_out_ready_i,
  output logic [NP*NFW-1:0] req_out_flit_o,
  input  logic [NP-1:0] rsp_in_valid_i,  output logic [NP-1:0] rsp_in_ready_o,
  input  logic [NP*NFW-1:0] rsp_in_flit_i,
  output logic [NP-1:0] rsp_out_valid_o, input  logic [NP-1:0] rsp_out_ready_i,
  output logic [NP*NFW-1:0] rsp_out_flit_o,
  input  logic [NP-1:0] wide_in_valid_i, output logic [NP-1:0] wide_in_ready_o,
  input  logic [NP*WFW-1:0] wide_in_flit_i,
  output logic [NP-1:0] wide_out_valid_o, input logic [NP-1:0] wide_out_ready_i,
  output logic [NP*WFW-1:0] wide_out_flit_o
);
  floo_router #(.DATA_W(NARROW_W)) i_req (
    .clk_i, .rst_ni, .my_x_i, .my_y_i,
    .in_valid_i(req_in_valid_i), .in_ready_o(req_in_ready_o), .in_flit_i(req_in_flit_i),
    .out_valid_o(req_out_valid_o), .out_ready_i(req_out_ready_i), .out_flit_o(req_out_flit_o));
  floo_router #(.DATA_W(NARROW_W)) i_rsp (
    .clk_i, .rst_ni, .my_x_i, .my_y_i,
    .in_valid_i(rsp_in_valid_i), .in_ready_o(rsp_in_ready_o), .in_flit_i(rsp_in_flit_i),
    .out_valid_o(rsp_out_valid_o), .out_ready_i(rsp_out_ready_i), .out_flit_o(rsp_out_flit_o));
  floo_router #(.DATA_W(WIDE_W)) i_wide (
    .clk_i, .rst_ni, .my_x_i, .my_y_i,
    .in_valid_i(wide_in_valid_i), .in_ready_o(wide_in_ready_o), .in_flit_i(wide_in_flit_i),
    .out_valid_o(wide_out_valid_o), .out_ready_i(wide_out_ready_i), .out_flit_o(wide_out_flit_o));
endmodule
