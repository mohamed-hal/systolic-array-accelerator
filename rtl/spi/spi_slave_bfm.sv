// ============================================================================
// Project      : 2D Systolic Array AI Accelerator (IEEE CASS Track 8)
// Module       : spi_slave_bfm
// Author       : Member 7
// Created      : 2026-12-03
// Description  : Behavioural SPI slave BFM for tests S1-S4 (simulation only).
//                MSB-first 8-bit transfers in all four CPOL/CPHA modes, with
//                queued MISO responses and procedural protocol checks.
// Clock Domain : i_sclk (event-driven; active edge selected by CPOL/CPHA)
// Reset Type   : None (behavioural; byte state restarts on each i_cs_n fall)
// ============================================================================
// Design Notes (original author):
//   - Edge rules follow R11: sample on rising SCLK when CPOL == CPHA,
//     else on falling SCLK.
//   - MSB first, 8-bit. CS_n may stay low across any number of bytes.
//   - Procedural checks only (no SVA, no covergroups).
// ============================================================================

// ------------------------------------------------------------------------
// Compiler Directives
// ------------------------------------------------------------------------
`timescale 1ns / 1ps
`default_nettype none

// ------------------------------------------------------------------------
// Module Declaration & Port List
// ------------------------------------------------------------------------
module spi_slave_bfm #(
    parameter int         T_CO_NS   = 0,     // MISO clock-to-out delay
    parameter logic [7:0] FILL_BYTE = 8'hFF  // sent when no response is queued
) (
    // Clocks
    input  wire i_sclk,                      // SPI serial clock from master

    // Control / Handshake
    input  wire i_cs_n,                      // active-low chip select

    // Data Inputs
    input  wire i_mosi,                      // master-out, slave-in

    // Data Outputs
    output reg  o_miso                       // master-in, slave-out
);

    // ------------------------------------------------------------------------
    // Parameters & Localparams
    // ------------------------------------------------------------------------
    // T_CO_NS and FILL_BYTE are declared in the module header.
    // No localparams.

    // ------------------------------------------------------------------------
    // Internal Signal Declarations
    // ------------------------------------------------------------------------
    // Mode Configuration (written by set_mode())
    logic       cpol        = 1'b0;
    logic       cpha        = 1'b0;

    // Byte Queues
    logic [7:0] tx_q[$];                     // responses still to send
    logic [7:0] rx_q[$];                     // complete bytes received on MOSI
    logic [7:0] sent_q[$];                   // complete bytes sent on MISO

    // Statistics (read by the testbench)
    int         error_count = 0;
    int         byte_count  = 0;
    int         idle_clocks = 0;             // SCLK pulses with CS_n high (SD wake-up)
    realtime    half_period = 0;             // last SCLK edge-to-edge time inside a byte

    // Shift / Byte State
    logic [7:0] cur_tx      = FILL_BYTE;
    logic [7:0] shreg       = '0;
    bit         from_q      = 1'b0;          // cur_tx was popped from tx_q
    bit         selected    = 1'b0;
    int         bit_cnt     = 0;

    // Timing-Check Timestamps
    realtime    t_mosi      = -1;
    realtime    t_edge      = -1;

    // ------------------------------------------------------------------------
    // Internal Helper Functions & Tasks
    // ------------------------------------------------------------------------
    // Count an error and report it with the current SPI mode and time.
    function void fail(string msg);
        error_count++;
        $error("[spi_bfm] %s (mode %0d, t=%0t)", msg, {cpol, cpha}, $time);
    endfunction

    // Load the next byte to send: queued response if any, else FILL_BYTE.
    function void load_tx();
        from_q = (tx_q.size() != 0);
        cur_tx = from_q ? tx_q.pop_front() : FILL_BYTE;
    endfunction

    // Drive one MISO bit after the clock-to-out delay.
    task drive(input logic b);
        o_miso <= #(T_CO_NS) b;
    endtask

    // ------------------------------------------------------------------------
    // Continuous Assignments
    // ------------------------------------------------------------------------
    // None.

    // ------------------------------------------------------------------------
    // Procedural Blocks (Bus Behaviour)
    // ------------------------------------------------------------------------
    // MISO idle level: models the board pull-up.
    initial o_miso = 1'b1;

    // MOSI change timestamp, used by the "changed on the sample edge" check.
    always @(i_mosi) t_mosi = $realtime;

    // CS_n fall: start a transfer and check the SCLK idle level.
    always @(negedge i_cs_n) begin
        selected = 1'b1;
        bit_cnt  = 0;
        t_edge   = -1;
        if (i_sclk !== cpol) fail("SCLK not at CPOL idle level when CS_n fell");
        if (!cpha) begin                     // CPHA=0: MSB must be out before the first edge
            load_tx();
            drive(cur_tx[7]);
        end
    end

    // CS_n rise: end the transfer, check byte alignment, release MISO.
    always @(posedge i_cs_n)
        if (selected) begin
            selected = 1'b0;
            if (bit_cnt != 0)
                fail($sformatf("CS_n rose in mid-byte after %0d bits", bit_cnt));
            // Return a preloaded response that was never sampled
            if (!cpha && bit_cnt == 0 && from_q) tx_q.push_front(cur_tx);
            from_q = 1'b0;
            drive(1'b1);
        end

    // SCLK edges: idle-clock counting, sample-edge shift-in, drive-edge shift-out.
    always @(i_sclk) begin
        if (i_cs_n !== 1'b0) begin
            if (i_sclk === ~cpol) idle_clocks++;
        end else if (selected) begin
            if ($isunknown(i_sclk)) begin
                fail("SCLK is X/Z while selected");
            end else begin
                if (bit_cnt != 0 && t_edge >= 0) half_period = $realtime - t_edge;
                t_edge = $realtime;

                if (i_sclk == (cpol == cpha)) begin  // sample edge
                    if ($isunknown(i_mosi)) fail("MOSI is X/Z at sample edge");
                    if (t_mosi == $realtime) fail("MOSI changed on the sample edge");
                    shreg = {shreg[6:0], i_mosi};
                    bit_cnt++;
                    if (bit_cnt == 8) begin
                        rx_q.push_back(shreg);
                        sent_q.push_back(cur_tx);
                        byte_count++;
                        bit_cnt = 0;
                        from_q  = 1'b0;
                    end
                end else begin                       // drive edge
                    if (bit_cnt == 0 && !from_q) load_tx();
                    drive(cur_tx[7 - bit_cnt]);
                end
            end
        end
    end

    // ------------------------------------------------------------------------
    // Sub-Module Instantiations & Generate Blocks
    // ------------------------------------------------------------------------
    // None.

    // ------------------------------------------------------------------------
    // Testbench API
    // ------------------------------------------------------------------------
    // Set the SPI mode. Call only while CS_n is high.
    task set_mode(input logic new_cpol, input logic new_cpha);
        if (i_cs_n === 1'b0) fail("set_mode called while selected");
        cpol = new_cpol;
        cpha = new_cpha;
    endtask

    // Queue one response byte.
    task push_miso(input logic [7:0] data);
        tx_q.push_back(data);
        // CPHA=0, between bytes with a fill byte preloaded: replace it
        if (selected && !cpha && bit_cnt == 0 && !from_q && i_sclk === cpol) begin
            load_tx();
            drive(cur_tx[7]);
        end
    endtask

    // Block until n bytes have been received since the last clear().
    task wait_bytes(input int n, input realtime timeout_ns = 1_000_000);
        realtime t0;
        t0 = $realtime;
        while (byte_count < n && $realtime - t0 < timeout_ns) #10;
        if (byte_count < n)
            fail($sformatf("timeout: got %0d of %0d bytes", byte_count, n));
    endtask

    // Pop the oldest received byte and compare.
    task expect_mosi(input logic [7:0] exp);
        logic [7:0] got;
        if (rx_q.size() == 0) begin
            fail($sformatf("expected 0x%02h, nothing received", exp));
        end else begin
            got = rx_q.pop_front();
            if (got !== exp)
                fail($sformatf("MOSI 0x%02h, expected 0x%02h", got, exp));
        end
    endtask

    // Flush all queues and statistics (error_count is kept).
    task clear();
        tx_q.delete();
        rx_q.delete();
        sent_q.delete();
        byte_count  = 0;
        idle_clocks = 0;
        half_period = 0;
    endtask

endmodule
`default_nettype wire