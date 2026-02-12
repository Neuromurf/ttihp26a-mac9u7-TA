`default_nettype none
`timescale 1ns/1ns

//==============================================================================
//
//  Module:      seq_mac_top
//  Project:     SEQ_MAC_9U7 - 9-Tap Sequential MAC Accelerator
//  Target:      TinyTapeout / IHP sg13g2 130nm @ 50 MHz
//
//==============================================================================
//
//  DESCRIPTION
//  -----------
//  Top-level wrapper for a 9-tap sequential Multiply-Accumulate (MAC)
//  accelerator. This module provides the interface to the TinyTapeout
//  standard pinout and instantiates the FSM and datapath submodules.
//
//  The MAC computes: Result = Σ (weight[i] × input[i]) for i = 0 to 8
//
//  FEATURES
//  --------
//  • Reset synchronizer (async assert, sync deassert)
//  • 2-FF CDC synchronizers for all async control inputs
//  • Unused pins properly sunk (antenna-safe)
//  • Glitch-free status byte output
//  • Output mux for result/status selection
//  • TinyTapeout compatible interface
//
//  PIN MAPPING
//  -----------
//  ┌─────────────┬──────────────┬─────────────────────────────────────────┐
//  │ Pin         │ Name         │ Description                             │
//  ├─────────────┼──────────────┼─────────────────────────────────────────┤
//  │ ui_in[7:0]  │ data_in      │ Weight/input data bus (8-bit unsigned)  │
//  ├─────────────┼──────────────┼─────────────────────────────────────────┤
//  │ uio_in[0]   │ data_toggle  │ Toggle ANY edge for data transfer       │
//  │ uio_in[1]   │ data_type    │ 0=weight, 1=input                       │
//  │ uio_in[2]   │ start        │ Start MAC operation (level-sensitive)   │
//  │ uio_in[3]   │ (unused)     │ Internally sunk for antenna safety      │
//  │ uio_in[4]   │ next_byte    │ Shift result (rising edge detected)     │
//  │ uio_in[5]   │ soft_rst     │ Synchronous reset (level-sensitive)     │
//  │ uio_in[6]   │ (unused)     │ Internally sunk for antenna safety      │
//  │ uio_in[7]   │ status_sel   │ 0=result byte, 1=status byte            │
//  ├─────────────┼──────────────┼─────────────────────────────────────────┤
//  │ uo_out[7:0] │ output       │ Result byte or status byte              │
//  ├─────────────┼──────────────┼─────────────────────────────────────────┤
//  │ uio_out[7:0]│ (not used)   │ Directly memory-mapped on TT demo board directly                         │
//  │ uio_oe[7:0] │ (all inputs) │ Always 0x00                             │
//  └─────────────┴──────────────┴─────────────────────────────────────────┘
//
//  STATUS BYTE FORMAT (when status_sel=1)
//  --------------------------------------
//  ┌─────┬───────────────┬───────────────────────────────────────────────┐
//  │ Bit │ Name          │ Description                                   │
//  ├─────┼───────────────┼───────────────────────────────────────────────┤
//  │ [0] │ busy          │ 1 = Operation in progress                     │
//  │ [1] │ done          │ 1 = Operation complete, in output phase       │
//  │ [2] │ ready         │ 1 = Waiting for weight (S_WAIT_WEIGHT)        │
//  │ [3] │ byte_valid    │ 1 = Valid result byte on output               │
//  │ [4] │ unused_sink   │ Antenna tie-off indicator (always valid)      │
//  │[7:5]│ reserved      │ Always 0                                      │
//  └─────┴───────────────┴───────────────────────────────────────────────┘
//
//  OPERATION PROTOCOL
//  ------------------
//  1. RESET
//     - Assert rst_n LOW for at least 2 clock cycles
//     - Release rst_n HIGH, wait 10+ cycles for initialization
//
//  2. START OPERATION
//     - Assert start HIGH (uio_in[2] = 1)
//     - Wait for ready=1 (check status byte bit 2)
//     - Release start (MCU should not hold start too long!)
//
//  3. SEND DATA (repeat 9 times for 9 taps)
//     a. Send weight:
//        - Set ui_in = weight value
//        - Set data_type = 0 (uio_in[1] = 0)
//        - Toggle data_toggle (flip uio_in[0])
//        - Wait 4+ cycles for synchronization
//     b. Send input:
//        - Set ui_in = input value
//        - Set data_type = 1 (uio_in[1] = 1)
//        - Toggle data_toggle (flip uio_in[0])
//        - Wait 15+ cycles for multiply to complete
//
//  4. READ RESULT
//     - Wait for byte_valid=1 (check status byte bit 3)
//     - Set status_sel=0 (uio_in[7] = 0) to read result
//     - Read uo_out (LSB, bits 7:0 of result)
//     - Pulse next_byte HIGH then LOW (uio_in[4])
//     - Wait 8+ cycles, read uo_out (MID, bits 15:8)
//     - Pulse next_byte HIGH then LOW
//     - Wait 8+ cycles, read uo_out (MSB, bits 19:16)
//     - Pulse next_byte HIGH then LOW (returns to IDLE)
//
//  TIMING DIAGRAM (SIMPLIFIED)
//  ---------------------------
//
//    Phase:    IDLE | START |  TAP 0  |  TAP 1  | ... |  TAP 8  | OUTPUT |
//              _____|_______|_________|_________|_____|_________|________|
//    start:    _____|‾‾‾‾‾‾‾|_________|_________|_____|_________|________|
//    toggle:   _____|_______|_/‾\_/‾\_|_/‾\_/‾\_|_____|_/‾\_/‾\_|________|
//    type:     _____|_______|_/‾‾‾\___|_/‾‾‾\___|_____|_/‾‾‾\___|________|
//    busy:     _____|‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾|________|
//    ready:    _____|_______|‾\_______|‾\_______|_____|‾\_______|________|
//    done:     _____|_______|_________|_________|_____|_________|‾‾‾‾‾‾‾‾|
//
//  SYNCHRONIZATION ARCHITECTURE
//  ----------------------------
//  External signals from MCU are asynchronous to the ASIC clock.
//  This design uses 2-stage flip-flop synchronizers:
//
//    MCU Pin → Sync FF1 → Sync FF2 → FSM Edge Detection → FSM Logic
//               (capture)  (stable)
//
//  Total latency: 2 cycles (sync) + 1 cycle (edge detect) = 3 cycles
//
//  Synchronized signals: data_toggle, start, next_byte, data_type
//  Unsynchronized (level): soft_rst, status_sel (metastability-tolerant)
//
//  KNOWN RISKS (NOT FIXED - PRESERVED AS ORIGINAL DESIGN)
//  -------------------------------------------------------
//  ⚠️ RISK 1: 'start' is LEVEL-detected in FSM, not EDGE-detected
//     - If MCU holds start=1 after operation completes, FSM re-triggers
//     - Mitigation: MCU must release start before operation completes
//
//  ⚠️ RISK 2: 'soft_rst' and 'status_sel' are not synchronized
//     - Direct from pin, potential metastability
//     - Low severity: level signals, sampled repeatedly, effect is idempotent
//
//  ⚠️ RISK 3: 'done' and 'ready' outputs from FSM are combinational
//     - May glitch during state transitions
//     - Low severity: Status byte is stable when MCU samples it
//
//  ⚠️ RISK 4: 'ena' is hardwired to 1'b1
//     - Clock enable from TinyTapeout mux is not used
//     - May cause issues if TT infrastructure relies on ena gating
//
//==============================================================================

module seq_mac_top (
    //==========================================================================
    // SYSTEM SIGNALS
    //==========================================================================
    input  wire        clk,          // System clock (50 MHz typical)
                                     // All logic is synchronous to rising edge.
                                     // Directly memory-mapped on TT demo board directlyly from TinyTapeout clock mux.

    input  wire        rst_n,        // Asynchronous active-low reset
                                     // When LOW, all registers are reset.
                                     // Directly memory-mapped on TT demo board directlyly from TinyTapeout reset.
                                     // Directly connected to internal synchronizer.

    // NOTE: 'ena' input from TinyTapeout is NOT used in this design.
    // It is internally hardwired to 1'b1. See Section 0 below.
    // This may be a risk if TT infrastructure relies on ena gating.

    //==========================================================================
    // TINYTAPEOUT STANDARD INTERFACE
    //==========================================================================
    input  wire [7:0]  ui_in,        // User input data bus
                                     // Used for weight and input data.
                                     // directly connected to datapath din.

    output wire [7:0]  uo_out,       // User output data bus
                                     // Contains result byte or status byte
                                     // depending on status_sel.

    input  wire [7:0]  uio_in,       // Bidirectional pins (input mode only)
                                     // See pin mapping above for bit assignments.

    output wire [7:0]  uio_out,      // Bidirectional pins output value
                                     // Not used, driven to 0.

    output wire [7:0]  uio_oe        // Bidirectional pins output enable
                                     // Not used, all pins are inputs (0x00).
);

    //==========================================================================
    // SECTION 0: INTERNAL ENABLE SIGNAL
    //==========================================================================
    // The TinyTapeout 'ena' signal is not connected in this design.
    // Instead, we hardwire ena to 1 internally.
    //
    // ⚠️ RISK: This may cause issues if the TinyTapeout infrastructure
    // expects 'ena' to gate the design when it's not selected.
    //
    wire ena = 1'b1;

    //==========================================================================
    // SECTION 1: BIDIRECTIONAL PIN CONFIGURATION
    //==========================================================================
    // All uio pins are configured as INPUTS.
    //
    // TinyTapeout rules require:
    //   - uio_oe = 0 for all input pins
    //   - uio_out = 0 for unused outputs
    //
    // This ensures no bus contention on the bidirectional pins.
    //
    assign uio_oe  = 8'b0000_0000;  // All pins are inputs
    assign uio_out = 8'b0000_0000;  // Drive low (no effect when oe=0)

    //==========================================================================
    // SECTION 2: RESET SYNCHRONIZER
    //==========================================================================
    // Implements async-assert, sync-deassert reset synchronization.
    //
    // This is a standard technique to prevent metastability issues when
    // releasing reset. The reset assertion is asynchronous (immediate),
    // but the release is synchronized to the clock edge.
    //
    // Behavior:
    //   rst_n = 0 → rst_sync_1 = 0, rst_sync_2 = 0 (immediate)
    //   rst_n = 1 → rst_sync_1 = 1 (next cycle)
    //             → rst_sync_2 = 1 (cycle after)
    //             → internal_rst_n = 1 (design released from reset)
    //
    // Timing: 2 clock cycles from rst_n release to design operation.
    //
    reg rst_sync_1;  // First synchronizer stage
    reg rst_sync_2;  // Second synchronizer stage (stable output)

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            // Async reset: Both stages immediately go LOW
            rst_sync_1 <= 1'b0;
            rst_sync_2 <= 1'b0;
        end else begin
            // Sync release: Ripple through both stages
            rst_sync_1 <= 1'b1;
            rst_sync_2 <= rst_sync_1;
        end
    end

    // Internal reset signal (synchronized)
    wire internal_rst_n = rst_sync_2;

    //==========================================================================
    // SECTION 3: CDC SYNCHRONIZERS FOR CONTROL INPUTS
    //==========================================================================
    // 2-stage flip-flop synchronizers for all edge-detected async inputs.
    //
    // These synchronizers prevent metastability from propagating into
    // the FSM logic. Each signal passes through two flip-flops before
    // being used by the FSM.
    //
    // Synchronized signals:
    //   - data_toggle: Any-edge detected in FSM (toggle protocol)
    //   - start:       Used as level in FSM (see risk)
    //   - next_byte:   Rising-edge detected in FSM
    //   - data_type:   Level signal, sampled with toggle
    //
    // Latency: 2 clock cycles through synchronizer
    //
    // Note: soft_rst and status_sel are NOT synchronized here.
    // They are level signals that are considered metastability-tolerant
    // because they are sampled repeatedly and their effect is idempotent.
    //
    reg toggle_sync_1, toggle_sync_2;  // data_toggle synchronizer
    reg start_sync_1,  start_sync_2;   // start synchronizer
    reg next_sync_1,   next_sync_2;    // next_byte synchronizer
    reg type_sync_1,   type_sync_2;    // data_type synchronizer

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            // Reset: Clear all synchronizer stages
            toggle_sync_1 <= 1'b0;
            toggle_sync_2 <= 1'b0;
            start_sync_1  <= 1'b0;
            start_sync_2  <= 1'b0;
            next_sync_1   <= 1'b0;
            next_sync_2   <= 1'b0;
            type_sync_1   <= 1'b0;
            type_sync_2   <= 1'b0;
        end else if (ena) begin
            // Stage 1: Capture from external pins
            // These flip-flops may capture metastable values
            toggle_sync_1 <= uio_in[0];
            start_sync_1  <= uio_in[2];
            next_sync_1   <= uio_in[4];
            type_sync_1   <= uio_in[1];
            
            // Stage 2: Stable output for FSM
            // These flip-flops provide stable values
            toggle_sync_2 <= toggle_sync_1;
            start_sync_2  <= start_sync_1;
            next_sync_2   <= next_sync_1;
            type_sync_2   <= type_sync_1;
        end
    end

    //==========================================================================
    // SECTION 4: CONTROL SIGNAL MAPPING
    //==========================================================================
    // Map synchronized signals and direct signals to named wires.
    // This improves code readability and documents signal sources.
    //
    
    //--------------------------------------------------------------------------
    // Data bus (direct connection, no synchronization needed)
    //--------------------------------------------------------------------------
    wire [7:0] data_in = ui_in;

    //--------------------------------------------------------------------------
    // Synchronized control signals (from 2-FF synchronizers)
    //--------------------------------------------------------------------------
    wire data_toggle = toggle_sync_2;  // Any-edge detected in FSM
    wire data_type   = type_sync_2;    // Level: 0=weight, 1=input
    wire start       = start_sync_2;   // Level: triggers operation (see risk)
    wire next_byte   = next_sync_2;    // Rising-edge detected in FSM

    //--------------------------------------------------------------------------
    // Level signals (direct from pins, not synchronized)
    //--------------------------------------------------------------------------
    // ⚠️ RISK: These signals may cause metastability issues.
    // However, they are level signals with idempotent effects:
    //   - soft_rst: Returns FSM to IDLE (same effect if sampled 0 or 1 extra time)
    //   - status_sel: Selects output mux (glitch during transition is brief)
    //
    wire soft_rst   = uio_in[5];  // Synchronous reset (level-sensitive)
    wire status_sel = uio_in[7];  // Output mux select

    //==========================================================================
    // SECTION 5: UNUSED PIN SINK (ANTENNA SAFETY)
    //==========================================================================
    // uio_in[3] and uio_in[6] are unused in this design.
    // However, they must not float for antenna rule compliance in ASIC.
    //
    // We OR them together and register the result. This provides:
    //   1. A load for the pins (prevents antenna violations)
    //   2. Logic that synthesis cannot optimize away
    //
    // The result is included in the status byte to ensure it cannot
    // be removed by the optimizer.
    //
    wire unused_comb = uio_in[3] | uio_in[6];
    
    reg unused_sink;
    always @(posedge clk or negedge internal_rst_n) begin
        if (!internal_rst_n)
            unused_sink <= 1'b0;
        else if (ena)
            unused_sink <= unused_comb;
    end

    //==========================================================================
    // SECTION 6: INTERNAL SIGNAL DECLARATIONS
    //==========================================================================
    // These wires connect the FSM to the datapath.
    //
    
    //--------------------------------------------------------------------------
    // Control signals from FSM to datapath (single-cycle pulses)
    //--------------------------------------------------------------------------
    wire weight_load;   // Load weight register from data bus
    wire input_load;    // Load input register from data bus
    wire mult_start;    // Start serial multiplier
    wire acc_clear;     // Clear accumulator to zero
    wire acc_add;       // Add product to accumulator
    wire result_load;   // Load accumulator to output register
    wire result_shift;  // Shift output register right by 8 bits

    //--------------------------------------------------------------------------
    // Status signals from FSM
    //--------------------------------------------------------------------------
    wire busy;          // Operation in progress (registered in FSM)
    wire done;          // Operation complete (combinational in FSM)
    wire ready;         // Waiting for weight (combinational in FSM)
    wire byte_valid;    // Result byte available (registered in FSM)

    //--------------------------------------------------------------------------
    // Datapath signals
    //--------------------------------------------------------------------------
    wire mult_done;     // Multiplier completion (from datapath)
    wire [7:0] result_byte;  // Result byte output (from datapath)

    //==========================================================================
    // SECTION 7: STATUS BYTE CONSTRUCTION
    //==========================================================================
    // The status byte is a combinational function of FSM outputs.
    // Since busy and byte_valid are registered in the FSM, and done/ready
    // are stable in their respective states, the status byte is effectively
    // glitch-free when sampled at the right time.
    //
    // Bit assignment (active HIGH):
    //   [0] busy       - 1 when operation in progress
    //   [1] done       - 1 when in output phase
    //   [2] ready      - 1 when waiting for weight
    //   [3] byte_valid - 1 when result byte is valid
    //   [4] unused_sink- Always valid (antenna tie-off)
    //   [7:5] reserved - Always 0
    //
    wire [7:0] status_byte = {
        3'b000,         // [7:5] Reserved
        unused_sink,    // [4]   Unused pin sink
        byte_valid,     // [3]   Result byte ready
        ready,          // [2]   Waiting for weight
        done,           // [1]   Operation complete
        busy            // [0]   Operation in progress
    };

    //==========================================================================
    // SECTION 8: OUTPUT MULTIPLEXER
    //==========================================================================
    // Selects between result byte and status byte based on status_sel.
    //
    // status_sel = 0: Output is result byte (from datapath shift register)
    // status_sel = 1: Output is status byte (FSM status flags)
    //
    // ⚠️ Note: status_sel is not synchronized. If it changes asynchronously,
    // there may be a brief glitch on uo_out. This is acceptable because
    // the MCU should wait after changing status_sel before reading.
    //
    assign uo_out = status_sel ? status_byte : result_byte;

    //==========================================================================
    // SECTION 9: DATAPATH INSTANTIATION
    //==========================================================================
    // The datapath module contains:
    //   - Weight register (8-bit)
    //   - Input register (8-bit)
    //   - Serial multiplier (8 cycles, 16-bit product)
    //   - Accumulator (20-bit)
    //   - Output shift register (24-bit, 8-bit output)
    //
    // Control is via single-cycle pulses from the FSM.
    // mult_done is generated internally and is synchronous to clk.
    //
    seq_mac_datapath u_dp (
        .clk          (clk),
        .rst_n        (internal_rst_n),
        .soft_rst     (soft_rst),
        .ena          (ena),
        
        // Data input
        .din          (data_in),
        
        // Control inputs from FSM
        .weight_load  (weight_load),
        .input_load   (input_load),
        .mult_start   (mult_start),
        .acc_clear    (acc_clear),
        .acc_add      (acc_add),
        .result_load  (result_load),
        .result_shift (result_shift),
        
        // Status output to FSM
        .mult_done    (mult_done),
        
        // Data output
        .dout         (result_byte)
    );

    //==========================================================================
    // SECTION 10: FSM INSTANTIATION
    //==========================================================================
    // The FSM module handles:
    //   - Edge detection (any for toggle, rising for next_byte)
    //   - 11-state control sequence
    //   - Registered status outputs (busy, byte_valid)
    //   - Combinational status outputs (done, ready)
    //
    // Inputs are pre-synchronized by this top module.
    // The FSM adds 1 cycle of latency for edge detection.
    // Total latency from pin to FSM response: 3 cycles.
    //
    seq_mac_fsm u_fsm (
        .clk          (clk),
        .rst_n        (internal_rst_n),
        .soft_rst     (soft_rst),
        .ena          (ena),
        
        // Synchronized control inputs
        .start        (start),
        .data_toggle  (data_toggle),
        .data_type    (data_type),
        .next_byte    (next_byte),
        
        // Datapath feedback (synchronous)
        .mult_done    (mult_done),
        
        // Datapath control pulses
        .weight_load  (weight_load),
        .input_load   (input_load),
        .mult_start   (mult_start),
        .acc_clear    (acc_clear),
        .acc_add      (acc_add),
        .result_load  (result_load),
        .result_shift (result_shift),
        
        // Status outputs
        .busy         (busy),
        .done         (done),
        .byte_valid   (byte_valid),
        .ready        (ready)
    );

endmodule

`default_nettype wire