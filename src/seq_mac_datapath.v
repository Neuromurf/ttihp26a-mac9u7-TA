`default_nettype none
`timescale 1ns/1ns

//==============================================================================
//
//  Module:      seq_mac_datapath
//  Project:     SEQ_MAC_9U7 - 9-Tap Sequential MAC Accelerator
//  Target:      TinyTapeout / IHP sg13g2 130nm @ 50 MHz
//
//==============================================================================
//
//  DESCRIPTION
//  -----------
//  Datapath for a 9-tap sequential Multiply-Accumulate (MAC) accelerator.
//  This module contains all arithmetic and data storage elements:
//    • Weight register (8-bit)
//    • Input register (8-bit)
//    • Serial shift-add multiplier (8 cycles, 16-bit product)
//    • Accumulator (20-bit)
//    • Output shift register (24-bit, byte-wise readout)
//
//  The datapath is controlled by the FSM via single-cycle control pulses.
//
//  COMPUTATION
//  -----------
//  Result = Σ (weight[i] × input[i]) for i = 0 to 8
//
//  Maximum result: 9 × 255 × 255 = 585,225 (fits in 20 bits)
//  No overflow detection needed by construction.
//
//  SERIAL MULTIPLIER
//  -----------------
//  Uses shift-and-add algorithm for area efficiency:
//    • Takes 8 clock cycles to complete
//    • product = 0
//    • For each bit of multiplier (LSB first):
//        if (bit == 1) product += shifted_multiplicand
//        shift multiplicand left
//        shift multiplier right
//    • Result: 16-bit unsigned product
//
//  OUTPUT SHIFT REGISTER
//  ---------------------
//  The 20-bit result is stored in a 24-bit shift register:
//    • Bits [19:0] contain the result
//    • Bits [23:20] are zero-padded
//  Result is read byte-by-byte (LSB first):
//    • Byte 0: bits [7:0]   - Read first
//    • Byte 1: bits [15:8]  - After first shift
//    • Byte 2: bits [23:16] - After second shift (only [3:0] valid)
//
//  TIMING DIAGRAM (ONE TAP)
//  ------------------------
//
//  Clock:     _/‾\_/‾\_/‾\_/‾\_/‾\_/‾\_/‾\_/‾\_/‾\_/‾\_/‾\_/‾\_/‾\_/‾\_
//                                          
//  weight_load:     ‾‾‾‾\____________________________________________________
//  input_load:            ‾‾‾‾\_____________________________________________
//  mult_start:                  ‾‾‾‾\________________________________________
//  ser_run:                          ‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾\_________
//                                    |<---- 8 cycles ---->|
//  mult_done:                                              ‾‾‾‾\____________
//  acc_add:                                                     ‾‾‾‾\______
//
//  KNOWN RISKS (NOT FIXED - PRESERVED AS ORIGINAL DESIGN)
//  -------------------------------------------------------
//  ⚠️ RISK 1: soft_rst is unsynchronized
//     - Direct from external pin through top module
//     - Low severity: level signal, sampled on clock edge
//
//  ⚠️ RISK 2: No overflow protection
//     - By construction, max result (585,225) fits in 20 bits
//     - If used differently, overflow could occur undetected
//
//==============================================================================

module seq_mac_datapath (
    //==========================================================================
    // CLOCK AND RESET
    //==========================================================================
    input  wire        clk,          // System clock (50 MHz typical)
                                     // All sequential logic is synchronous to
                                     // the rising edge of this clock.

    input  wire        rst_n,        // Asynchronous active-low reset
                                     // When LOW, all registers are immediately
                                     // reset to their initial values.

    input  wire        soft_rst,     // Synchronous soft reset
                                     // When HIGH, clears all datapath registers.
                                     // Does not affect asynchronous reset path.

    input  wire        ena,          // Global clock enable
                                     // When LOW, all sequential logic holds
                                     // its current state.

    //==========================================================================
    // DATA INPUT
    //==========================================================================
    input  wire [7:0]  din,          // Shared input data bus (8-bit unsigned)
                                     // Used for both weights and inputs.
                                     // Data is captured on control pulse.

    //==========================================================================
    // CONTROL INPUTS FROM FSM (single-cycle pulses)
    //==========================================================================
    input  wire        weight_load,  // Load weight register from din
                                     // Asserted for 1 cycle by FSM.
                                     // Captures: weight_reg <= din

    input  wire        input_load,   // Load input register from din
                                     // Asserted for 1 cycle by FSM.
                                     // Captures: input_reg <= din

    input  wire        mult_start,   // Start serial multiplier
                                     // Asserted for 1 cycle by FSM.
                                     // Begins 8-cycle multiply operation.

    input  wire        acc_clear,    // Clear accumulator to zero
                                     // Asserted for 1 cycle by FSM.
                                     // Clears: acc_reg <= 0

    input  wire        acc_add,      // Add product to accumulator
                                     // Asserted for 1 cycle by FSM.
                                     // Adds: acc_reg <= acc_reg + ser_prod

    input  wire        result_load,  // Load accumulator to output register
                                     // Asserted for 1 cycle by FSM.
                                     // Loads: out_shift_reg <= {4'b0, acc_reg}

    input  wire        result_shift, // Shift output register right by 8 bits
                                     // Asserted for 1 cycle by FSM.
                                     // Shifts: out_shift_reg <= {8'b0, out_shift_reg[23:8]}

    //==========================================================================
    // STATUS OUTPUT TO FSM
    //==========================================================================
    output wire        mult_done,    // Multiplier completion signal
                                     // Pulses HIGH for exactly 1 cycle when
                                     // the 8-cycle multiply is complete.
                                     // Generated from falling edge of ser_run.

    //==========================================================================
    // DATA OUTPUT
    //==========================================================================
    output wire [7:0]  dout          // Result byte output
                                     // Lower 8 bits of output shift register.
                                     // Contains:
                                     //   Byte 0 (LSB): bits [7:0] of result
                                     //   Byte 1 (MID): bits [15:8] of result
                                     //   Byte 2 (MSB): bits [19:16] of result
);

    //==========================================================================
    // SECTION 1: INPUT REGISTERS
    //==========================================================================
    // These registers hold the weight and input values for multiplication.
    // Both are loaded from the shared data bus (din) at different times.
    //
    //   weight_reg: Loaded when weight_load=1, holds the weight value
    //   input_reg:  Loaded when input_load=1, holds the input value
    //
    // These values are used by the serial multiplier.
    //
    reg [7:0] weight_reg;
    reg [7:0] input_reg;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            //------------------------------------------------------------------
            // Asynchronous reset: Clear both registers
            //------------------------------------------------------------------
            weight_reg <= 8'd0;
            input_reg  <= 8'd0;
        end else if (ena) begin
            if (soft_rst) begin
                //--------------------------------------------------------------
                // Soft reset: Clear both registers
                //--------------------------------------------------------------
                weight_reg <= 8'd0;
                input_reg  <= 8'd0;
            end else begin
                //--------------------------------------------------------------
                // Normal operation: Load on control pulse
                //--------------------------------------------------------------
                if (weight_load) weight_reg <= din;
                if (input_load)  input_reg  <= din;
            end
        end
    end

    //==========================================================================
    // SECTION 2: SERIAL MULTIPLIER (8-bit × 8-bit = 16-bit)
    //==========================================================================
    // Implements shift-and-add multiplication algorithm.
    // Takes 8 clock cycles to complete.
    //
    // Algorithm:
    //   1. Load multiplicand (input_reg) into ser_a_shift, extended to 16 bits
    //   2. Load multiplier (weight_reg) into ser_b_shift
    //   3. Clear partial product (ser_prod)
    //   4. For 8 cycles:
    //      a. If LSB of ser_b_shift is 1, add ser_a_shift to ser_prod
    //      b. Shift ser_a_shift left by 1 (multiply by 2)
    //      c. Shift ser_b_shift right by 1 (next bit)
    //   5. Result is in ser_prod
    //
    // Registers:
    //   ser_a_shift: Shifted multiplicand (16-bit, grows with shifts)
    //   ser_b_shift: Shifted multiplier (8-bit, shrinks with shifts)
    //   ser_prod:    Partial product accumulator (16-bit)
    //   ser_cnt:     Cycle counter (0 to 7)
    //   ser_run:     Multiplier busy flag
    //   ser_run_d:   Delayed ser_run for done pulse generation
    //
    reg [15:0] ser_a_shift;
    reg [7:0]  ser_b_shift;
    reg [15:0] ser_prod;
    reg [3:0]  ser_cnt;
    reg        ser_run;
    reg        ser_run_d;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            //------------------------------------------------------------------
            // Asynchronous reset: Clear all multiplier state
            //------------------------------------------------------------------
            ser_a_shift <= 16'd0;
            ser_b_shift <= 8'd0;
            ser_prod    <= 16'd0;
            ser_cnt     <= 4'd0;
            ser_run     <= 1'b0;
            ser_run_d   <= 1'b0;
        end else if (ena) begin
            //------------------------------------------------------------------
            // Delayed run flag for done pulse generation
            // mult_done = ser_run_d && !ser_run (falling edge detection)
            //------------------------------------------------------------------
            ser_run_d <= ser_run;

            if (soft_rst) begin
                //--------------------------------------------------------------
                // Soft reset: Clear all multiplier state
                //--------------------------------------------------------------
                ser_a_shift <= 16'd0;
                ser_b_shift <= 8'd0;
                ser_prod    <= 16'd0;
                ser_cnt     <= 4'd0;
                ser_run     <= 1'b0;

            end else if (mult_start && !ser_run) begin
                //--------------------------------------------------------------
                // Start multiplication: Load operands and begin
                //--------------------------------------------------------------
                // Note: input_reg is the multiplicand, weight_reg is multiplier
                // This could be swapped - multiplication is commutative
                //
                ser_a_shift <= {8'd0, input_reg};  // Zero-extend to 16 bits
                ser_b_shift <= weight_reg;
                ser_prod    <= 16'd0;              // Clear product
                ser_cnt     <= 4'd0;               // Reset counter
                ser_run     <= 1'b1;               // Start running

            end else if (ser_run) begin
                //--------------------------------------------------------------
                // Multiply cycle: Shift-and-add
                //--------------------------------------------------------------
                
                // If LSB of multiplier is 1, add shifted multiplicand
                if (ser_b_shift[0])
                    ser_prod <= ser_prod + ser_a_shift;

                // Shift multiplicand left (equivalent to × 2)
                ser_a_shift <= {ser_a_shift[14:0], 1'b0};

                // Shift multiplier right (get next bit)
                ser_b_shift <= {1'b0, ser_b_shift[7:1]};

                // Check if this is the last cycle (cycle 7)
                if (ser_cnt == 4'd7)
                    ser_run <= 1'b0;  // Done
                else
                    ser_cnt <= ser_cnt + 4'd1;  // Continue
            end
        end
    end

    //--------------------------------------------------------------------------
    // Multiply Done Signal
    //--------------------------------------------------------------------------
    // Generates a single-cycle pulse when multiplication completes.
    // Uses falling edge detection of ser_run.
    //
    // ser_run:    ‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾\___________
    // ser_run_d:  _‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾\__________
    // mult_done:  __________________/‾\________
    //
    assign mult_done = ser_run_d && !ser_run;

    //==========================================================================
    // SECTION 3: ACCUMULATOR (20-bit)
    //==========================================================================
    // Accumulates the products from all 9 taps.
    //
    // Maximum possible value:
    //   9 taps × 255 × 255 = 9 × 65,025 = 585,225
    //   log2(585,225) ≈ 19.16 bits
    //   20 bits is sufficient with no overflow possible.
    //
    // Operations:
    //   acc_clear: acc_reg <= 0
    //   acc_add:   acc_reg <= acc_reg + ser_prod
    //
    reg [19:0] acc_reg;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            //------------------------------------------------------------------
            // Asynchronous reset: Clear accumulator
            //------------------------------------------------------------------
            acc_reg <= 20'd0;
        end else if (ena) begin
            if (soft_rst || acc_clear) begin
                //--------------------------------------------------------------
                // Soft reset or explicit clear: Zero the accumulator
                //--------------------------------------------------------------
                acc_reg <= 20'd0;
            end else if (acc_add) begin
                //--------------------------------------------------------------
                // Accumulate: Add current product to running sum
                //--------------------------------------------------------------
                // Note: No overflow check. Safe by construction for 9 taps
                // of 8-bit × 8-bit products.
                //
                acc_reg <= acc_reg + ser_prod;
            end
        end
    end

    //==========================================================================
    // SECTION 4: OUTPUT SHIFT REGISTER (24-bit, byte-wise readout)
    //==========================================================================
    // Stores the final result for byte-by-byte readout.
    //
    // The 20-bit result is loaded into a 24-bit register:
    //   [19:0]  = Result from accumulator
    //   [23:20] = Zero padding
    //
    // Byte readout sequence:
    //   1. result_load: Load accumulator value
    //   2. Read dout (LSB, bits 7:0)
    //   3. result_shift: Shift right by 8
    //   4. Read dout (MID, bits 15:8 → now at 7:0)
    //   5. result_shift: Shift right by 8
    //   6. Read dout (MSB, bits 23:16 → now at 7:0)
    //
    // After second shift, bits [23:20] contain zeros, [19:16] contain result.
    //
    reg [23:0] out_shift_reg;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            //------------------------------------------------------------------
            // Asynchronous reset: Clear output register
            //------------------------------------------------------------------
            out_shift_reg <= 24'd0;
        end else if (ena) begin
            if (soft_rst) begin
                //--------------------------------------------------------------
                // Soft reset: Clear output register
                //--------------------------------------------------------------
                out_shift_reg <= 24'd0;
            end else if (result_load) begin
                //--------------------------------------------------------------
                // Load result: Transfer accumulator to shift register
                //--------------------------------------------------------------
                // Zero-pad upper 4 bits (result is only 20 bits)
                //
                out_shift_reg <= {4'd0, acc_reg};
            end else if (result_shift) begin
                //--------------------------------------------------------------
                // Shift result: Move next byte to output position
                //--------------------------------------------------------------
                // Shift right by 8 bits, zero-fill from left
                //
                out_shift_reg <= {8'd0, out_shift_reg[23:8]};
            end
        end
    end

    //--------------------------------------------------------------------------
    // Data Output
    //--------------------------------------------------------------------------
    // Lower 8 bits of shift register are always available on dout.
    // FSM controls when this byte is valid via byte_valid signal.
    //
    assign dout = out_shift_reg[7:0];

endmodule

`default_nettype wire