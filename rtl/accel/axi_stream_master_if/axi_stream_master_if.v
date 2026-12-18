// ============================================================================
// Project      : 2D Systolic Array AI Accelerator (IEEE CASS Track 8)
// Module       : axi_stream_master_if
// Author       : Al-Baraa Makki - Member 5 (RTL - Standalone Egress & Regs)
// Created      : 2026-12-06
// Description  : Standalone Egress IP (Module 8). Depth-3 elastic skid FIFO
//                with registered pipe_en backpressure, sticky egress_pending
//                handshake flag, and ARM IHI0051 protocol-safe soft reset.
// Clock Domain : i_clk (50 MHz)
// Reset Type   : Synchronous active-low (i_rst_n) & safe clear (i_soft_rst)
// ============================================================================

// ------------------------------------------------------------------------
// Compiler Directives
// ------------------------------------------------------------------------
`timescale 1ns / 1ps
`default_nettype none

// ------------------------------------------------------------------------
// Module Declaration & Port List
// ------------------------------------------------------------------------
module axi_stream_master_if #(
    parameter integer N             = 4,
    parameter integer DATA_W        = 8,
    parameter integer EGRESS_FIFO_D = 3
) (
    // Clocks and Resets
    input  wire                i_clk,
    input  wire                i_rst_n,
    input  wire                i_soft_rst,

    // Control / Handshake
    input  wire                i_datapath_en,
    input  wire                i_ppu_valid_in,
    input  wire                i_ppu_tlast_in,
    input  wire                i_m_axis_tready,
    input  wire                i_egress_ack,
    output wire                o_m_axis_tvalid,
    output wire                o_m_axis_tlast,
    (* syn_maxfan = 16 *)
    output reg                 o_pipe_en,
    output reg                 o_egress_pending,

    // Data Inputs
    input  wire [N*DATA_W-1:0] i_ppu_data_in,

    // Data Outputs
    output wire [N*DATA_W-1:0] o_m_axis_tdata
);

    // ------------------------------------------------------------------------
    // Parameters & Localparams
    // ------------------------------------------------------------------------
    localparam integer PTR_W  = $clog2(EGRESS_FIFO_D);
    localparam integer OCC_W  = $clog2(EGRESS_FIFO_D + 1);
    localparam [PTR_W-1:0] PTR_ONE = {{(PTR_W-1){1'b0}}, 1'b1};
    localparam [OCC_W-1:0] OCC_ONE = {{(OCC_W-1){1'b0}}, 1'b1};

    // ------------------------------------------------------------------------
    // Internal Signal Declarations
    // ------------------------------------------------------------------------
    // Storage & Pointers (dedicated r_fifo_tlast avoids routing through 32b RAMREG)
    reg  [N*DATA_W-1:0] r_fifo_mem   [0:EGRESS_FIFO_D-1];
    reg                 r_fifo_tlast [0:EGRESS_FIFO_D-1];
    reg  [PTR_W-1:0]    r_wr_ptr;
    reg  [PTR_W-1:0]    r_rd_ptr;
    reg  [OCC_W-1:0]    r_occ;
    reg                 r_tvalid;

    // Soft-Reset Deferral State
    reg               r_soft_rst_pend;

    // Combinational Flow-Control & Next-State Wires
    wire              w_soft_rst_active;
    wire              w_soft_rst_exec;
    wire              w_fifo_we;
    wire              w_fifo_pop;
    wire              w_last_hs;
    wire [PTR_W-1:0]  w_wr_ptr_next;
    wire [PTR_W-1:0]  w_rd_ptr_next;
    wire [OCC_W-1:0]  w_occ_next;
    wire [N*DATA_W-1:0] w_fifo_head_data;
    wire                w_fifo_head_tlast;

    // ------------------------------------------------------------------------
    // Continuous Assignments
    // ------------------------------------------------------------------------
    assign w_soft_rst_active = i_soft_rst | r_soft_rst_pend;

    // Execute FIFO clear immediately if no valid beat is stalled on output,
    // or on the exact cycle the in-flight output handshake completes (R17.1).
    assign w_soft_rst_exec = w_soft_rst_active &&
                             (!o_m_axis_tvalid || i_m_axis_tready);

    // Push is qualified by datapath_en and blocked during soft-reset drain.
    assign w_fifo_we = i_ppu_valid_in && i_datapath_en &&
                       !w_soft_rst_active && (r_occ < EGRESS_FIFO_D[OCC_W-1:0]);

    // Pop is never gated by pipe_en or datapath_en.
    assign w_fifo_pop = o_m_axis_tvalid && i_m_axis_tready;

    assign w_last_hs = w_fifo_pop && o_m_axis_tlast;

    assign w_wr_ptr_next = (r_wr_ptr == (EGRESS_FIFO_D[PTR_W-1:0] - PTR_ONE)) ?
                           {PTR_W{1'b0}} : (r_wr_ptr + PTR_ONE);

    assign w_rd_ptr_next = (r_rd_ptr == (EGRESS_FIFO_D[PTR_W-1:0] - PTR_ONE)) ?
                           {PTR_W{1'b0}} : (r_rd_ptr + PTR_ONE);

    assign w_occ_next = (w_fifo_we && !w_fifo_pop) ? (r_occ + OCC_ONE) :
                        (!w_fifo_we && w_fifo_pop) ? (r_occ - OCC_ONE) :
                                                     r_occ;

    assign w_fifo_head_data  = r_fifo_mem[r_rd_ptr];
    assign w_fifo_head_tlast = r_fifo_tlast[r_rd_ptr];
    assign o_m_axis_tvalid   = r_tvalid;
    assign o_m_axis_tlast    = r_tvalid ? w_fifo_head_tlast : 1'b0;
    assign o_m_axis_tdata    = r_tvalid ? w_fifo_head_data  : {(N*DATA_W){1'b0}};

    // ------------------------------------------------------------------------
    // Sequential Always Blocks
    // ------------------------------------------------------------------------
    // Non-reset data storage write (w_fifo_we already checks !w_soft_rst_active)
    always @(posedge i_clk) begin
        if (w_fifo_we) begin
            r_fifo_mem[r_wr_ptr]   <= i_ppu_data_in;
            r_fifo_tlast[r_wr_ptr] <= i_ppu_tlast_in;
        end
    end

    // Depth-3 elastic skid FIFO pointers, occupancy, registered pipe_en,
    // sticky egress_pending, and protocol-safe soft_rst deferral.
    always @(posedge i_clk) begin
        if (!i_rst_n) begin
            r_wr_ptr         <= {PTR_W{1'b0}};
            r_rd_ptr         <= {PTR_W{1'b0}};
            r_occ            <= {OCC_W{1'b0}};
            r_tvalid         <= 1'b0;
            o_pipe_en        <= 1'b1;
            o_egress_pending <= 1'b0;
            r_soft_rst_pend  <= 1'b0;
        end else if (w_soft_rst_exec) begin
            r_wr_ptr         <= {PTR_W{1'b0}};
            r_rd_ptr         <= {PTR_W{1'b0}};
            r_occ            <= {OCC_W{1'b0}};
            r_tvalid         <= 1'b0;
            o_pipe_en        <= 1'b1;
            o_egress_pending <= 1'b0;
            r_soft_rst_pend  <= 1'b0;
        end else begin
            // Hold soft_rst pending while an unaccepted valid beat is on output.
            if (i_soft_rst && o_m_axis_tvalid && !i_m_axis_tready) begin
                r_soft_rst_pend <= 1'b1;
            end

            if (w_fifo_we) begin
                r_wr_ptr <= w_wr_ptr_next;
            end

            if (w_fifo_pop) begin
                r_rd_ptr <= w_rd_ptr_next;
            end

            r_occ     <= w_occ_next;
            r_tvalid  <= (w_occ_next != {OCC_W{1'b0}});
            o_pipe_en <= (w_occ_next <= OCC_ONE);

            // Set sticky egress_pending on final-beat handshake; clear only on ack (R7).
            if (w_last_hs) begin
                o_egress_pending <= 1'b1;
            end else if (i_egress_ack) begin
                o_egress_pending <= 1'b0;
            end
        end
    end

    // ------------------------------------------------------------------------
    // Sub-Module Instantiations & generate Blocks
    // ------------------------------------------------------------------------
    // None

// ------------------------------------------------------------------------
// endmodule & Nettype Restore
// ------------------------------------------------------------------------
endmodule
`default_nettype wire
