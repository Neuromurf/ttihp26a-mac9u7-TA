`default_nettype none
`timescale 1ns/1ns

//==============================================================================
//
//  Module:      seq_mac_fsm
//  Project:     SEQ_MAC_9U7 - 9-Tap Sequential MAC Accelerator
//  Target:      TinyTapeout / IHP sg13g2 130nm @ 50 MHz
//
//==============================================================================
//
//  DESCRIPTION
//  -----------
//  Finite State Machine controller for a 9-tap sequential Multiply-Accumulate
//  (MAC) accelerator. This FSM orchestrates the loading of weights and inputs,
//  controls the serial multiplier, manages accumulation, and handles byte-wise
//  result output.
//
//  The MAC computes: Result = Σ (weight[i] × input[i]) for i = 0 to 8
//
//  FEATURES
//  --------
//  • 11-state FSM with binary encoding
//  • Any-edge detection for data_toggle (toggle protocol)
//  • Rising-edge detection for next_byte
//  • Level-sensitive start signal (see KNOWN RISKS)
//  • Single-cycle control pulses to datapath
//  • Registered status outputs (busy, byte_valid)
//  • Combinational status outputs (done, ready)
//  • Level-sensitive synchronous soft reset
//
//  INTERFACE PROTOCOL
//  ------------------
//  1. Assert 'start' HIGH to begin a MAC operation
//  2. For each of 9 taps:
//     a. Set data_type=0 (weight), place weight on data bus, toggle data_toggle
//     b. Set data_type=1 (input), place input on data bus, toggle data_toggle
//  3. After 9 taps, FSM enters output phase (done=1, byte_valid=1)
//  4. Read result byte, pulse next_byte to shift (repeat 3 times for 3 bytes)
//  5. Final next_byte pulse returns FSM to IDLE
//
//  STATE MACHINE DIAGRAM
//  ---------------------
//
//    ┌─────────┐
//    │  IDLE   │◄─────────────────────────────────────────┐
//    │  (0)    │                                          │
//    └────┬────┘                                          │
//         │ start=1                                       │
//         ▼                                               │
//    ┌─────────┐                                          │
//    │  CLEAR  │  acc_clear=1                             │
//    │  (1)    │                                          │
//    └────┬────┘                                          │
//         │                                               │
//         ▼                                               │
//    ┌─────────┐◄────────────────────────┐                │
//    │  WAIT   │  ready=1                │                │
//    │ WEIGHT  │                         │                │
//    │  (2)    │                         │                │
//    └────┬────┘                         │                │
//         │ toggle_event && !data_type   │                │
//         ▼                              │                │
//    ┌─────────┐                         │                │
//    │  WAIT   │  weight_load=1          │                │
//    │  INPUT  │                         │                │
//    │  (3)    │                         │                │
//    └────┬────┘                         │                │
//         │ toggle_event && data_type    │                │
//         ▼                              │                │
//    ┌─────────┐                         │                │
//    │  START  │  mult_start=1           │                │
//    │  MULT   │  input_load=1           │                │
//    │  (4)    │                         │                │
//    └────┬────┘                         │                │
//         │                              │                │
//         ▼                              │                │
//    ┌─────────┐                         │                │
//    │MULTIPLY │  (8 cycles)             │                │
//    │  (5)    │                         │                │
//    └────┬────┘                         │                │
//         │ mult_done=1                  │                │
//         ▼                              │                │
//    ┌─────────┐                         │                │
//    │  ACCUM  │  acc_add=1              │                │
//    │  (6)    │                         │                │
//    └────┬────┘                         │                │
//         │                              │                │
//         ▼                              │                │
//    ┌─────────┐     tap_cnt < 8         │                │
//    │  NEXT   │─────────────────────────┘                │
//    │  TAP    │                                          │
//    │  (7)    │                                          │
//    └────┬────┘                                          │
//         │ tap_cnt == 8                                  │
//         ▼                                               │
//    ┌─────────┐                                          │
//    │ FINISH  │  result_load=1, byte_valid=1             │
//    │  (8)    │                                          │
//    └────┬────┘                                          │
//         │                                               │
//         ▼                                               │
//    ┌─────────┐◄────────────────────────┐                │
//    │ OUTPUT  │  byte_valid=1           │                │
//    │  (9)    │                         │                │
//    └────┬────┘                         │                │
//         │ next_event                   │                │
//         ├──────────────────────────────┼────────────────┘
//         │ byte_cnt < 2                 │ byte_cnt == 2
//         ▼                              │
//    ┌─────────┐                         │
//    │  BYTE   │  result_shift=1         │
//    │  ACK    │  byte_valid=1           │
//    │  (10)   │                         │
//    └────┬────┘                         │
//         │                              │
//         └──────────────────────────────┘
//
//  TIMING CHARACTERISTICS
//  ----------------------
//  • Inputs are expected to be pre-synchronized (2-FF in top module)
//  • Edge detection adds 1 cycle latency
//  • Total: 3 cycles from pin change to FSM response
//  • Serial multiply: 8 clock cycles
//  • Full 9-tap operation: ~150-180 cycles depending on input timing
//
//  KNOWN RISKS (NOT FIXED - PRESERVED AS ORIGINAL DESIGN)
//  -------------------------------------------------------
//  ⚠️ RISK 1: 'start' uses LEVEL detection, not RISING EDGE
//     - If MCU holds start=1 too long, FSM may re-trigger after completion
//     - Mitigation: MCU should pulse start briefly (<10 cycles)
//
//  ⚠️ RISK 2: 'soft_rst' is not synchronized
//     - Direct from pin, potential metastability
//     - Low severity: level signal, sampled repeatedly
//
//  ⚠️ RISK 3: 'done' and 'ready' are combinational (not registered)
//     - May have glitches during state transitions
//     - Low severity: FSM outputs are stable when sampled
//
//==============================================================================

module seq_mac_fsm (
    //==========================================================================
    // CLOCK AND RESET
    //==========================================================================
    input  wire        clk,          // System clock (50 MHz typical)
                                     // All sequential logic is synchronous to
                                     // the rising edge of this clock.

    input  wire        rst_n,        // Asynchronous active-low reset
                                     // When LOW, all registers are immediately
                                     // reset to their initial values.
                                     // Should be synchronized externally.

    input  wire        soft_rst,     // Synchronous soft reset (level-sensitive)
                                     // When HIGH, FSM returns to IDLE state
                                     // and clears all counters. Does not affect
                                     // the asynchronous reset path.

    input  wire        ena,          // Global clock enable
                                     // When LOW, all sequential logic holds
                                     // its current state. Used for clock gating.

    //==========================================================================
    // EXTERNAL CONTROL INPUTS (directly memory-mapped on TT demo board directly pre-synchronized by top module)
    //==========================================================================
    input  wire        start,        // Start MAC operation
                                     // ⚠️ LEVEL-SENSITIVE (not edge-detected)
                                     // When HIGH in S_IDLE, FSM begins operation.
                                     // MCU should pulse briefly to avoid re-trigger.

    input  wire        data_toggle,  // Data transfer toggle signal
                                     // ANY EDGE (0→1 or 1→0) indicates new data.
                                     // Must alternate: 0,1,0,1,0,1...
                                     // Combined with data_type to determine
                                     // whether weight or input is being sent.

    input  wire        data_type,    // Data type selector (level signal)
                                     // 0 = Weight data on bus
                                     // 1 = Input data on bus
                                     // Must be stable when toggle occurs.

    input  wire        next_byte,    // Shift result register
                                     // RISING EDGE detected
                                     // Pulse to advance to next result byte.
                                     // Three pulses needed to read all bytes.

    //==========================================================================
    // DATAPATH INTERFACE
    //==========================================================================
    input  wire        mult_done,    // Multiplier completion signal
                                     // Synchronous to clk, generated by datapath.
                                     // Pulses HIGH for 1 cycle when 8-cycle
                                     // serial multiply is complete.

    //--------------------------------------------------------------------------
    // Control Pulses to Datapath (single-cycle, active HIGH)
    //--------------------------------------------------------------------------
    output reg         weight_load,  // Load weight register from data bus
                                     // Asserted in S_WAIT_WEIGHT when toggle
                                     // detected with data_type=0.

    output reg         input_load,   // Load input register from data bus
                                     // Asserted in S_WAIT_INPUT when toggle
                                     // detected with data_type=1.

    output reg         mult_start,   // Start serial multiplier
                                     // Asserted in S_START_MULT for 1 cycle.
                                     // Datapath begins 8-cycle multiply.

    output reg         acc_clear,    // Clear accumulator to zero
                                     // Asserted in S_CLEAR at start of operation.

    output reg         acc_add,      // Add product to accumulator
                                     // Asserted in S_MULTIPLY when mult_done=1.
                                     // Accumulator captures: acc += product

    output reg         result_load,  // Load accumulator to output shift register
                                     // Asserted in S_NEXT_TAP when tap_cnt=8.
                                     // Prepares result for byte-wise readout.

    output reg         result_shift, // Shift output register right by 8 bits
                                     // Asserted in S_OUTPUT on next_event.
                                     // Exposes next byte on dout[7:0].

    //==========================================================================
    // STATUS OUTPUTS
    //==========================================================================
    output reg         busy,         // Operation in progress (REGISTERED)
                                     // HIGH from start until all bytes read.
                                     // LOW only in S_IDLE state.

    output wire        done,         // Operation complete (COMBINATIONAL)
                                     // HIGH during output phase:
                                     // S_FINISH, S_OUTPUT, S_BYTE_ACK
                                     // ⚠️ Combinational - may glitch on transitions

    output reg         byte_valid,   // Result byte available (REGISTERED)
                                     // HIGH when valid byte on dout[7:0].
                                     // Briefly LOW during byte shift.

    output wire        ready         // Ready for weight (COMBINATIONAL)
                                     // HIGH only in S_WAIT_WEIGHT state.
                                     // Indicates FSM is waiting for first weight.
                                     // ⚠️ Combinational - may glitch on transitions
);

    //==========================================================================
    // FSM STATE ENCODING
    //==========================================================================
    // Binary encoding used (4 bits for 11 states)
    // This minimizes flip-flop count compared to one-hot encoding.
    //
    localparam [3:0]
        S_IDLE        = 4'd0,   // Idle state, waiting for start
        S_CLEAR       = 4'd1,   // Clear accumulator before computation
        S_WAIT_WEIGHT = 4'd2,   // Wait for weight data (ready=1 here)
        S_WAIT_INPUT  = 4'd3,   // Wait for input data
        S_START_MULT  = 4'd4,   // Trigger serial multiplier
        S_MULTIPLY    = 4'd5,   // Wait for mult_done (8 cycles)
        S_ACCUM       = 4'd6,   // Add product to accumulator
        S_NEXT_TAP    = 4'd7,   // Check tap count, loop or finish
        S_FINISH      = 4'd8,   // Load result, prepare for output
        S_OUTPUT      = 4'd9,   // Byte ready for reading
        S_BYTE_ACK    = 4'd10;  // Acknowledge byte shift

    //==========================================================================
    // STATE AND COUNTER REGISTERS
    //==========================================================================
    reg [3:0] state;        // Current FSM state (4-bit encoded)

    reg [3:0] tap_cnt;      // Tap counter: counts 0 to 8 (9 taps total)
                            // Incremented in S_NEXT_TAP after each tap.
                            // When tap_cnt reaches 8, all taps are done.

    reg [1:0] byte_cnt;     // Byte counter: counts 0 to 2 (3 bytes total)
                            // Incremented in S_OUTPUT on each next_event.
                            // When byte_cnt reaches 2, this is the last byte.

    //==========================================================================
    // EDGE DETECTION REGISTERS
    //==========================================================================
    reg       toggle_last;  // Previous value of data_toggle
                            // Used to detect ANY edge (XOR comparison).
                            // Updated when toggle is consumed.

    reg       next_last;    // Previous value of next_byte
                            // Used to detect RISING edge only.
                            // Updated every clock cycle.

    //==========================================================================
    // EDGE DETECTION LOGIC
    //==========================================================================
    
    // Toggle event: ANY edge detection using XOR
    // Fires when current value differs from last captured value.
    // This implements a "toggle protocol" where each toggle = one data transfer.
    wire toggle_event = (data_toggle != toggle_last);

    // Next event: RISING edge detection
    // Fires when current is HIGH and previous was LOW.
    wire next_event = (next_byte && !next_last);

    //==========================================================================
    // COMBINATIONAL STATUS OUTPUTS
    //==========================================================================
    
    // ready: HIGH only when FSM is waiting for weight data
    // Used by MCU to know when to send the first weight of a tap.
    assign ready = (state == S_WAIT_WEIGHT);

    // done: HIGH during the entire output phase
    // Indicates computation is complete and result is available.
    // Stays HIGH until FSM returns to IDLE.
    assign done = (state == S_FINISH) ||
                  (state == S_OUTPUT) ||
                  (state == S_BYTE_ACK);

    //==========================================================================
    // MAIN FSM - SEQUENTIAL LOGIC
    //==========================================================================
    always @(posedge clk or negedge rst_n) begin
        
        //----------------------------------------------------------------------
        // ASYNCHRONOUS RESET
        //----------------------------------------------------------------------
        // When rst_n is LOW, immediately reset all registers to known state.
        // This is the power-on reset path.
        //
        if (!rst_n) begin
            state        <= S_IDLE;
            tap_cnt      <= 4'd0;
            byte_cnt     <= 2'd0;
            toggle_last  <= 1'b0;
            next_last    <= 1'b0;
            weight_load  <= 1'b0;
            input_load   <= 1'b0;
            mult_start   <= 1'b0;
            acc_clear    <= 1'b0;
            acc_add      <= 1'b0;
            result_load  <= 1'b0;
            result_shift <= 1'b0;
            busy         <= 1'b0;
            byte_valid   <= 1'b0;

        //----------------------------------------------------------------------
        // CLOCK-ENABLED OPERATION
        //----------------------------------------------------------------------
        end else if (ena) begin

            //------------------------------------------------------------------
            // DEFAULT PULSE CLEARING
            //------------------------------------------------------------------
            // All control pulses are cleared at the start of each clock cycle.
            // They are only asserted for exactly one cycle when needed.
            // This ensures clean single-cycle pulses to the datapath.
            //
            weight_load  <= 1'b0;
            input_load   <= 1'b0;
            mult_start   <= 1'b0;
            acc_clear    <= 1'b0;
            acc_add      <= 1'b0;
            result_load  <= 1'b0;
            result_shift <= 1'b0;

            //------------------------------------------------------------------
            // NEXT_BYTE EDGE DETECTION UPDATE
            //------------------------------------------------------------------
            // Update previous value for rising edge detection.
            // Done every cycle regardless of state.
            //
            next_last <= next_byte;

            //------------------------------------------------------------------
            // SYNCHRONOUS SOFT RESET
            //------------------------------------------------------------------
            // When soft_rst is HIGH, return FSM to IDLE and clear counters.
            // Does not affect hardware reset path.
            // Captures current toggle value to prevent false edge after reset.
            //
            if (soft_rst) begin
                state       <= S_IDLE;
                tap_cnt     <= 4'd0;
                byte_cnt    <= 2'd0;
                busy        <= 1'b0;
                byte_valid  <= 1'b0;
                toggle_last <= data_toggle;  // Prevent false edge

            //------------------------------------------------------------------
            // NORMAL FSM OPERATION
            //------------------------------------------------------------------
            end else begin
                case (state)

                    //==========================================================
                    // S_IDLE (State 0): Wait for start
                    //==========================================================
                    // FSM is idle, waiting for a new MAC operation to begin.
                    // All status flags are cleared.
                    //
                    // Transitions:
                    //   start=1 → S_CLEAR
                    //
                    // ⚠️ WARNING: start is LEVEL-detected, not edge-detected.
                    // If start remains HIGH after operation completes, FSM
                    // will immediately restart. MCU must pulse start briefly.
                    //
                    S_IDLE: begin
                        byte_valid <= 1'b0;
                        if (start) begin
                            busy    <= 1'b1;
                            tap_cnt <= 4'd0;
                            state   <= S_CLEAR;
                        end
                    end

                    //==========================================================
                    // S_CLEAR (State 1): Clear accumulator
                    //==========================================================
                    // Clears the accumulator to zero before starting computation.
                    // Also captures the current toggle value to establish baseline.
                    //
                    // Actions:
                    //   acc_clear = 1 (clears accumulator)
                    //   toggle_last = data_toggle (capture baseline)
                    //
                    // Transitions:
                    //   Unconditional → S_WAIT_WEIGHT
                    //
                    S_CLEAR: begin
                        acc_clear   <= 1'b1;
                        toggle_last <= data_toggle;
                        state       <= S_WAIT_WEIGHT;
                    end

                    //==========================================================
                    // S_WAIT_WEIGHT (State 2): Wait for weight data
                    //==========================================================
                    // FSM waits for MCU to provide weight data.
                    // The 'ready' output is HIGH in this state.
                    //
                    // Waits for:
                    //   toggle_event (any edge) AND data_type=0 (weight)
                    //
                    // Actions on transition:
                    //   weight_load = 1 (capture weight from data bus)
                    //   toggle_last = data_toggle (consume the edge)
                    //
                    // Transitions:
                    //   toggle_event && !data_type → S_WAIT_INPUT
                    //
                    S_WAIT_WEIGHT: begin
                        if (toggle_event && !data_type) begin
                            weight_load <= 1'b1;
                            toggle_last <= data_toggle;
                            state       <= S_WAIT_INPUT;
                        end
                    end

                    //==========================================================
                    // S_WAIT_INPUT (State 3): Wait for input data
                    //==========================================================
                    // FSM waits for MCU to provide input data.
                    //
                    // Waits for:
                    //   toggle_event (any edge) AND data_type=1 (input)
                    //
                    // Actions on transition:
                    //   input_load = 1 (capture input from data bus)
                    //   toggle_last = data_toggle (consume the edge)
                    //
                    // Transitions:
                    //   toggle_event && data_type → S_START_MULT
                    //
                    S_WAIT_INPUT: begin
                        if (toggle_event && data_type) begin
                            input_load  <= 1'b1;
                            toggle_last <= data_toggle;
                            state       <= S_START_MULT;
                        end
                    end

                    //==========================================================
                    // S_START_MULT (State 4): Start serial multiplier
                    //==========================================================
                    // Triggers the serial multiplier in the datapath.
                    // The multiplier will run for 8 clock cycles.
                    //
                    // Actions:
                    //   mult_start = 1 (start 8-cycle multiply)
                    //
                    // Transitions:
                    //   Unconditional → S_MULTIPLY
                    //
                    S_START_MULT: begin
                        mult_start <= 1'b1;
                        state      <= S_MULTIPLY;
                    end

                    //==========================================================
                    // S_MULTIPLY (State 5): Wait for multiply to complete
                    //==========================================================
                    // FSM waits for the serial multiplier to complete.
                    // This takes 8 clock cycles.
                    //
                    // Waits for:
                    //   mult_done = 1 (from datapath)
                    //
                    // Actions on transition:
                    //   acc_add = 1 (add product to accumulator)
                    //
                    // Transitions:
                    //   mult_done → S_ACCUM
                    //
                    S_MULTIPLY: begin
                        if (mult_done) begin
                            acc_add <= 1'b1;
                            state   <= S_ACCUM;
                        end
                    end

                    //==========================================================
                    // S_ACCUM (State 6): Accumulate product
                    //==========================================================
                    // One-cycle state to allow accumulator to update.
                    // The acc_add signal was asserted in S_MULTIPLY.
                    //
                    // Transitions:
                    //   Unconditional → S_NEXT_TAP
                    //
                    S_ACCUM: begin
                        state <= S_NEXT_TAP;
                    end

                    //==========================================================
                    // S_NEXT_TAP (State 7): Check tap counter
                    //==========================================================
                    // Decides whether to process another tap or finish.
                    // tap_cnt counts from 0 to 8 (9 taps total).
                    //
                    // If tap_cnt == 8 (all 9 taps done):
                    //   result_load = 1 (load accumulator to shift register)
                    //   Transition → S_FINISH
                    //
                    // If tap_cnt < 8 (more taps to go):
                    //   tap_cnt++ (increment counter)
                    //   Transition → S_WAIT_WEIGHT
                    //
                    S_NEXT_TAP: begin
                        if (tap_cnt == 4'd8) begin
                            result_load <= 1'b1;
                            state       <= S_FINISH;
                        end else begin
                            tap_cnt <= tap_cnt + 4'd1;
                            state   <= S_WAIT_WEIGHT;
                        end
                    end

                    //==========================================================
                    // S_FINISH (State 8): Prepare for output
                    //==========================================================
                    // Result has been loaded into shift register.
                    // Initialize byte counter and set byte_valid.
                    //
                    // Actions:
                    //   byte_valid = 1 (first byte is ready)
                    //   byte_cnt = 0 (reset byte counter)
                    //
                    // Transitions:
                    //   Unconditional → S_OUTPUT
                    //
                    S_FINISH: begin
                        byte_valid <= 1'b1;
                        byte_cnt   <= 2'd0;
                        state      <= S_OUTPUT;
                    end

                    //==========================================================
                    // S_OUTPUT (State 9): Byte ready for reading
                    //==========================================================
                    // A result byte is available on dout[7:0].
                    // MCU reads the byte, then pulses next_byte to advance.
                    //
                    // byte_cnt tracks which byte we're on:
                    //   0 = LSB (bits 7:0)
                    //   1 = MID (bits 15:8)
                    //   2 = MSB (bits 19:16, upper 4 bits zero)
                    //
                    // On next_event:
                    //   If byte_cnt == 2: All bytes read → S_IDLE
                    //   Else: Shift register, increment counter → S_BYTE_ACK
                    //
                    S_OUTPUT: begin
                        byte_valid <= 1'b1;
                        if (next_event) begin
                            if (byte_cnt == 2'd2) begin
                                // All 3 bytes read, operation complete
                                state      <= S_IDLE;
                                busy       <= 1'b0;
                                byte_valid <= 1'b0;
                            end else begin
                                // More bytes to read, shift and continue
                                result_shift <= 1'b1;
                                byte_cnt     <= byte_cnt + 2'd1;
                                byte_valid   <= 1'b0;  // Brief LOW during shift
                                state        <= S_BYTE_ACK;
                            end
                        end
                    end

                    //==========================================================
                    // S_BYTE_ACK (State 10): Acknowledge byte shift
                    //==========================================================
                    // One-cycle state to allow shift register to update.
                    // Re-asserts byte_valid after shift completes.
                    //
                    // Actions:
                    //   byte_valid = 1 (next byte is now ready)
                    //
                    // Transitions:
                    //   Unconditional → S_OUTPUT
                    //
                    S_BYTE_ACK: begin
                        byte_valid <= 1'b1;
                        state      <= S_OUTPUT;
                    end

                    //==========================================================
                    // DEFAULT: Safety catch
                    //==========================================================
                    // Should never be reached in normal operation.
                    // Returns FSM to safe IDLE state.
                    //
                    default: begin
                        state <= S_IDLE;
                        busy  <= 1'b0;
                    end

                endcase
            end
        end
    end

endmodule

`default_nettype wire