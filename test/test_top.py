"""
================================================================================
test_top.py - Testbench for SEQ_MAC_9U7
================================================================================

Target Design: SEQ_MAC_9U7 - 9-Tap Sequential MAC Accelerator
              TinyTapeout / IHP sg13g2 130nm @ 50 MHz

Description:
  This testbench verifies the seq_mac_top module by simulating real MCU
  behavior. It respects all timing constraints and synchronization latencies.

Design Characteristics:
  - 2-FF CDC synchronizers in top module (2 cycle latency)
  - Edge detection in FSM (1 cycle latency)
  - Total sync latency: 3 cycles from pin to FSM response
  - Serial multiplier: 8 cycles
  - start signal is LEVEL-detected (not edge) - must pulse briefly!

Pin Mapping:
  ui_in[7:0]   - Data bus (weights and inputs)
  uio_in[0]    - data_toggle (any edge)
  uio_in[1]    - data_type (0=weight, 1=input)
  uio_in[2]    - start (level-sensitive!)
  uio_in[3]    - unused
  uio_in[4]    - next_byte (rising edge)
  uio_in[5]    - soft_rst (level)
  uio_in[6]    - unused
  uio_in[7]    - status_sel (0=result, 1=status)

Status Byte (when status_sel=1):
  [0] busy       - Operation in progress
  [1] done       - In output phase
  [2] ready      - Waiting for weight
  [3] byte_valid - Result byte available
  [4] unused_sink
  [7:5] reserved

Test Cases:
  1. test_reset       - Verify reset behavior
  2. test_all_zeros   - 9×(0×0) = 0
  3. test_all_ones    - 9×(1×1) = 9
  4. test_bist        - 9×(3×5) = 135
  5. test_max_values  - 9×(255×255) = 585225
  6. test_sequential  - Σ(i×(10-i)) = 165
  7. test_soft_reset  - Mid-operation reset
  8. test_back_to_back - Two consecutive operations

================================================================================
"""

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge, ClockCycles, Timer

#===============================================================================
# TIMING CONSTANTS
#===============================================================================
CLK_PERIOD_NS = 20  # 50 MHz clock

# Synchronization latency:
#   2 cycles (2-FF sync in top) + 1 cycle (edge detect in FSM) + 1 margin
SYNC_CYCLES = 4

# Multiply + accumulate time:
#   8 cycles (serial multiply) + 2 cycles (FSM states) + margin
MULT_CYCLES = 12

# Result shift settle time:
#   SYNC_CYCLES + 2 cycles for FSM to update byte_valid
READ_CYCLES = 6


#===============================================================================
# UIO_IN BIT DEFINITIONS
#===============================================================================
BIT_TOGGLE   = 0   # data_toggle: any edge triggers data transfer
BIT_TYPE     = 1   # data_type: 0=weight, 1=input
BIT_START    = 2   # start: level-sensitive (pulse briefly!)
BIT_UNUSED3  = 3   # unused (internally sunk)
BIT_NEXT     = 4   # next_byte: rising edge shifts result
BIT_SOFT_RST = 5   # soft_rst: level-sensitive sync reset
BIT_UNUSED6  = 6   # unused (internally sunk)
BIT_STATUS   = 7   # status_sel: 0=result, 1=status


#===============================================================================
# STATUS BYTE BIT DEFINITIONS
#===============================================================================
ST_BUSY       = 0  # Operation in progress
ST_DONE       = 1  # In output phase (S_FINISH, S_OUTPUT, S_BYTE_ACK)
ST_READY      = 2  # Waiting for weight (S_WAIT_WEIGHT)
ST_BYTE_VALID = 3  # Result byte available


#===============================================================================
# HELPER FUNCTIONS
#===============================================================================

def build_uio(toggle=0, dtype=0, start=0, next_byte=0, soft_rst=0, status_sel=0):
    """
    Build uio_in control byte from individual signals.
    
    Args:
        toggle:     data_toggle value (0 or 1)
        dtype:      data_type (0=weight, 1=input)
        start:      start signal (1 to begin operation)
        next_byte:  next_byte pulse (1 to shift result)
        soft_rst:   soft reset (1 to reset FSM)
        status_sel: output select (0=result, 1=status)
    
    Returns:
        8-bit control byte for uio_in
    """
    return (
        (status_sel << BIT_STATUS) |
        (soft_rst   << BIT_SOFT_RST) |
        (next_byte  << BIT_NEXT) |
        (start      << BIT_START) |
        (dtype      << BIT_TYPE) |
        (toggle     << BIT_TOGGLE)
    )


def decode_status(status):
    """
    Decode status byte into human-readable flags.
    
    Args:
        status: 8-bit status byte from uo_out
    
    Returns:
        Dictionary with flag names and values
    """
    return {
        'busy':       (status >> ST_BUSY) & 1,
        'done':       (status >> ST_DONE) & 1,
        'ready':      (status >> ST_READY) & 1,
        'byte_valid': (status >> ST_BYTE_VALID) & 1,
    }


#===============================================================================
# MAC DRIVER CLASS
#===============================================================================

class MacDriver:
    """
    Driver class for seq_mac_9u7.
    Encapsulates all low-level operations with proper timing.
    """
    
    def __init__(self, dut):
        """Initialize driver with DUT reference."""
        self.dut = dut
        self.toggle_state = 0  # Track toggle state for alternating
    
    #---------------------------------------------------------------------------
    # Reset Operations
    #---------------------------------------------------------------------------
    
    async def hard_reset(self):
        """
        Apply hard reset to DUT.
        Resets all internal state and synchronizers.
        """
        self.dut.rst_n.value = 0
        self.dut.ui_in.value = 0
        self.dut.uio_in.value = 0
        self.toggle_state = 0
        
        # Hold reset for 100ns (5 clock cycles at 50MHz)
        await Timer(100, units="ns")
        
        # Release reset
        self.dut.rst_n.value = 1
        
        # Wait for reset synchronizer (2-stage) + FSM initialization
        await ClockCycles(self.dut.clk, 10)
        
        self.dut._log.info("Hard reset complete")
    
    async def soft_reset(self):
        """
        Apply soft reset to FSM.
        Returns FSM to IDLE without affecting clock domain.
        """
        self.dut.uio_in.value = build_uio(soft_rst=1)
        await ClockCycles(self.dut.clk, 5)
        
        self.dut.uio_in.value = build_uio(soft_rst=0)
        await ClockCycles(self.dut.clk, 5)
        
        # Reset toggle state to match FSM (captures current toggle on soft_rst)
        self.toggle_state = 0
        
        self.dut._log.info("Soft reset complete")
    
    #---------------------------------------------------------------------------
    # Status Operations
    #---------------------------------------------------------------------------
    
    async def read_status(self):
        """
        Read status byte from DUT.
        
        Returns:
            Dictionary with decoded status flags
        """
        # Set status_sel=1, preserve toggle state
        self.dut.uio_in.value = build_uio(
            toggle=self.toggle_state,
            status_sel=1
        )
        await ClockCycles(self.dut.clk, 2)  # Let output settle
        
        status = int(self.dut.uo_out.value)
        return decode_status(status)
    
    async def wait_for_ready(self, timeout=100):
        """
        Wait for FSM to reach S_WAIT_WEIGHT state (ready=1).
        
        Args:
            timeout: Maximum cycles to wait
        
        Returns:
            True if ready, False if timeout
        """
        for _ in range(timeout):
            status = await self.read_status()
            if status['ready']:
                return True
            await RisingEdge(self.dut.clk)
        
        self.dut._log.error("Timeout waiting for ready")
        return False
    
    async def wait_for_done(self, timeout=500):
        """
        Wait for operation to complete (byte_valid=1).
        
        Args:
            timeout: Maximum cycles to wait
        
        Returns:
            True if done, False if timeout
        """
        for _ in range(timeout):
            status = await self.read_status()
            if status['byte_valid']:
                return True
            await RisingEdge(self.dut.clk)
        
        self.dut._log.error("Timeout waiting for done")
        return False
    
    #---------------------------------------------------------------------------
    # MAC Operations
    #---------------------------------------------------------------------------
    
    async def start_operation(self):
        """
        Start a new MAC operation.
        
        IMPORTANT: The FSM uses LEVEL detection for start, not edge detection!
        We must pulse start briefly and release it before operation completes,
        otherwise the FSM will re-trigger.
        """
        self.dut._log.info("Starting MAC operation...")
        
        # Initialize toggle state
        self.toggle_state = 0
        
        # Assert start HIGH
        # Note: start is LEVEL-detected in FSM, so we must release it
        self.dut.uio_in.value = build_uio(toggle=0, start=1)
        await ClockCycles(self.dut.clk, SYNC_CYCLES)
        
        # Release start (IMPORTANT: must release before operation completes!)
        self.dut.uio_in.value = build_uio(toggle=0, start=0)
        await ClockCycles(self.dut.clk, 2)
        
        # Wait for FSM to reach WAIT_WEIGHT (ready=1)
        ready = await self.wait_for_ready(50)
        if not ready:
            self.dut._log.error("FSM did not reach ready state after start")
            return False
        
        self.dut._log.info("  FSM ready for data")
        return True
    
    async def send_weight(self, weight):
        """
        Send weight value to datapath.
        
        Args:
            weight: 8-bit unsigned weight value (0-255)
        """
        # 1. Set data on bus FIRST (setup time)
        self.dut.ui_in.value = weight
        
        # 2. Set data_type=0 (weight) with current toggle
        self.dut.uio_in.value = build_uio(
            toggle=self.toggle_state,
            dtype=0  # weight
        )
        await ClockCycles(self.dut.clk, 2)  # Data setup time
        
        # 3. Toggle data_toggle (any edge triggers transfer)
        self.toggle_state = 1 - self.toggle_state
        self.dut.uio_in.value = build_uio(
            toggle=self.toggle_state,
            dtype=0  # weight
        )
        
        # 4. Wait for synchronization latency
        await ClockCycles(self.dut.clk, SYNC_CYCLES)
    
    async def send_input(self, input_val):
        """
        Send input value to datapath.
        Includes wait for multiply to complete.
        
        Args:
            input_val: 8-bit unsigned input value (0-255)
        """
        # 1. Set data on bus FIRST (setup time)
        self.dut.ui_in.value = input_val
        
        # 2. Set data_type=1 (input) with current toggle
        self.dut.uio_in.value = build_uio(
            toggle=self.toggle_state,
            dtype=1  # input
        )
        await ClockCycles(self.dut.clk, 2)  # Data setup time
        
        # 3. Toggle data_toggle (any edge triggers transfer)
        self.toggle_state = 1 - self.toggle_state
        self.dut.uio_in.value = build_uio(
            toggle=self.toggle_state,
            dtype=1  # input
        )
        
        # 4. Wait for sync + multiply (8 cycles) + accumulate
        await ClockCycles(self.dut.clk, MULT_CYCLES)
    
    async def send_tap(self, weight, input_val):
        """
        Send one complete weight-input pair (one tap).
        
        Args:
            weight: 8-bit unsigned weight value
            input_val: 8-bit unsigned input value
        """
        await self.send_weight(weight)
        await self.send_input(input_val)
    
    async def read_result(self):
        """
        Read 20-bit result as 3 bytes (LSB first).
        
        Returns:
            20-bit unsigned result value
        
        Protocol:
          1. After 9 taps, FSM is in S_OUTPUT with byte_valid=1
          2. First byte (LSB) is ALREADY on uo_out - just read it
          3. Pulse next_byte to shift, wait, read byte 1 (MID)
          4. Pulse next_byte to shift, wait, read byte 2 (MSB)
          5. Pulse next_byte to return FSM to IDLE
        """
        self.dut._log.info("Reading result...")
        
        # Switch to result mode (status_sel=0)
        self.dut.uio_in.value = build_uio(
            toggle=self.toggle_state,
            status_sel=0
        )
        await ClockCycles(self.dut.clk, 4)  # Let output settle
        
        # Read byte 0 (LSB) - already present on output
        byte0 = int(self.dut.uo_out.value)
        self.dut._log.info(f"  Byte0 (LSB): 0x{byte0:02X}")
        
        # Pulse next_byte to shift to byte 1
        self.dut.uio_in.value = build_uio(
            toggle=self.toggle_state,
            next_byte=1
        )
        await ClockCycles(self.dut.clk, SYNC_CYCLES)
        self.dut.uio_in.value = build_uio(
            toggle=self.toggle_state,
            next_byte=0
        )
        await ClockCycles(self.dut.clk, READ_CYCLES)
        
        # Read byte 1 (MID)
        byte1 = int(self.dut.uo_out.value)
        self.dut._log.info(f"  Byte1 (MID): 0x{byte1:02X}")
        
        # Pulse next_byte to shift to byte 2
        self.dut.uio_in.value = build_uio(
            toggle=self.toggle_state,
            next_byte=1
        )
        await ClockCycles(self.dut.clk, SYNC_CYCLES)
        self.dut.uio_in.value = build_uio(
            toggle=self.toggle_state,
            next_byte=0
        )
        await ClockCycles(self.dut.clk, READ_CYCLES)
        
        # Read byte 2 (MSB) - only lower 4 bits valid
        byte2 = int(self.dut.uo_out.value)
        self.dut._log.info(f"  Byte2 (MSB): 0x{byte2:02X}")
        
        # Final next_byte to return FSM to IDLE
        self.dut.uio_in.value = build_uio(
            toggle=self.toggle_state,
            next_byte=1
        )
        await ClockCycles(self.dut.clk, SYNC_CYCLES)
        self.dut.uio_in.value = build_uio(
            toggle=self.toggle_state,
            next_byte=0
        )
        await ClockCycles(self.dut.clk, READ_CYCLES)
        
        # Reconstruct 20-bit result
        result = byte0 | (byte1 << 8) | ((byte2 & 0x0F) << 16)
        
        return result
    
    async def run_mac9(self, weights, inputs):
        """
        Run complete 9-tap MAC operation.
        
        Args:
            weights: List of 9 weight values (8-bit unsigned)
            inputs:  List of 9 input values (8-bit unsigned)
        
        Returns:
            20-bit unsigned result value
        """
        assert len(weights) == 9, "Must provide exactly 9 weights"
        assert len(inputs) == 9, "Must provide exactly 9 inputs"
        
        # Start operation
        started = await self.start_operation()
        assert started, "Failed to start MAC operation"
        
        # Send all 9 taps
        for i, (w, x) in enumerate(zip(weights, inputs)):
            self.dut._log.info(f"  Tap {i}: W={w}, X={x}")
            await self.send_tap(w, x)
        
        # Wait for operation to complete
        await ClockCycles(self.dut.clk, 5)  # FSM transitions to S_OUTPUT
        
        done = await self.wait_for_done(200)
        assert done, "Timeout waiting for operation to complete"
        
        # Read and return result
        return await self.read_result()


#===============================================================================
# TEST CASES
#===============================================================================

@cocotb.test()
async def test_reset(dut):
    """
    Test: Verify hard reset initializes DUT correctly.
    
    Checks:
      - uio_oe = 0 (all inputs)
      - busy = 0 (idle)
      - ready = 0 (not started)
    """
    cocotb.start_soon(Clock(dut.clk, CLK_PERIOD_NS, units="ns").start())
    
    drv = MacDriver(dut)
    await drv.hard_reset()
    
    # Check bidirectional pins are all inputs
    assert dut.uio_oe.value == 0, "uio_oe should be 0 (all inputs)"
    
    # Check status (should be idle)
    status = await drv.read_status()
    assert not status['busy'], "busy should be 0 after reset"
    assert not status['ready'], "ready should be 0 (not started yet)"
    
    dut._log.info("✓ PASS: Reset")


@cocotb.test()
async def test_all_zeros(dut):
    """
    Test: 9 × (0 × 0) = 0
    
    Verifies basic operation with zero inputs.
    """
    cocotb.start_soon(Clock(dut.clk, CLK_PERIOD_NS, units="ns").start())
    
    drv = MacDriver(dut)
    await drv.hard_reset()
    
    result = await drv.run_mac9([0]*9, [0]*9)
    expected = 0
    
    dut._log.info(f"Result: {result}, Expected: {expected}")
    assert result == expected, f"Expected {expected}, got {result}"
    dut._log.info("✓ PASS: All zeros")


@cocotb.test()
async def test_all_ones(dut):
    """
    Test: 9 × (1 × 1) = 9
    
    Verifies basic operation with minimum non-zero inputs.
    """
    cocotb.start_soon(Clock(dut.clk, CLK_PERIOD_NS, units="ns").start())
    
    drv = MacDriver(dut)
    await drv.hard_reset()
    
    result = await drv.run_mac9([1]*9, [1]*9)
    expected = 9
    
    dut._log.info(f"Result: {result}, Expected: {expected}")
    assert result == expected, f"Expected {expected}, got {result}"
    dut._log.info("✓ PASS: All ones")


@cocotb.test()
async def test_bist(dut):
    """
    Test: BIST Pattern - 9 × (3 × 5) = 135
    
    Standard built-in self-test pattern.
    Expected result: 135 (0x000087)
    Expected bytes: [0x87, 0x00, 0x00]
    """
    cocotb.start_soon(Clock(dut.clk, CLK_PERIOD_NS, units="ns").start())
    
    drv = MacDriver(dut)
    await drv.hard_reset()
    
    result = await drv.run_mac9([3]*9, [5]*9)
    expected = 135
    
    dut._log.info(f"Result: {result} (0x{result:06X}), Expected: {expected} (0x{expected:06X})")
    assert result == expected, f"Expected {expected}, got {result}"
    dut._log.info("✓ PASS: BIST pattern")


@cocotb.test()
async def test_max_values(dut):
    """
    Test: Max Values - 9 × (255 × 255) = 585225
    
    Verifies maximum possible result.
    Expected result: 585225 (0x08EE09)
    Expected bytes: [0x09, 0xEE, 0x08]
    """
    cocotb.start_soon(Clock(dut.clk, CLK_PERIOD_NS, units="ns").start())
    
    drv = MacDriver(dut)
    await drv.hard_reset()
    
    result = await drv.run_mac9([255]*9, [255]*9)
    expected = 585225
    
    dut._log.info(f"Result: {result} (0x{result:06X}), Expected: {expected} (0x{expected:06X})")
    assert result == expected, f"Expected {expected}, got {result}"
    dut._log.info("✓ PASS: Max values")


@cocotb.test()
async def test_sequential(dut):
    """
    Test: Sequential pattern - Σ(i × (10-i)) for i=1..9
    
    weights = [1, 2, 3, 4, 5, 6, 7, 8, 9]
    inputs  = [9, 8, 7, 6, 5, 4, 3, 2, 1]
    
    Calculation:
      1×9 + 2×8 + 3×7 + 4×6 + 5×5 + 6×4 + 7×3 + 8×2 + 9×1
      = 9 + 16 + 21 + 24 + 25 + 24 + 21 + 16 + 9
      = 165
    """
    cocotb.start_soon(Clock(dut.clk, CLK_PERIOD_NS, units="ns").start())
    
    drv = MacDriver(dut)
    await drv.hard_reset()
    
    weights = [1, 2, 3, 4, 5, 6, 7, 8, 9]
    inputs  = [9, 8, 7, 6, 5, 4, 3, 2, 1]
    expected = sum(w * x for w, x in zip(weights, inputs))
    
    result = await drv.run_mac9(weights, inputs)
    
    dut._log.info(f"Result: {result}, Expected: {expected}")
    assert result == expected, f"Expected {expected}, got {result}"
    dut._log.info("✓ PASS: Sequential pattern")


@cocotb.test()
async def test_soft_reset(dut):
    """
    Test: Soft reset returns FSM to idle mid-operation.
    
    Starts an operation, sends some data, then applies soft reset.
    Verifies FSM returns to idle (busy=0).
    """
    cocotb.start_soon(Clock(dut.clk, CLK_PERIOD_NS, units="ns").start())
    
    drv = MacDriver(dut)
    await drv.hard_reset()
    
    # Start operation and send some data
    await drv.start_operation()
    await drv.send_tap(100, 100)
    await drv.send_tap(50, 50)
    
    # Verify we're busy
    status = await drv.read_status()
    assert status['busy'], "Should be busy during operation"
    
    # Apply soft reset
    await drv.soft_reset()
    
    # Verify we're back to idle
    status = await drv.read_status()
    assert not status['busy'], "Should not be busy after soft reset"
    
    dut._log.info("✓ PASS: Soft reset")


@cocotb.test()
async def test_back_to_back(dut):
    """
    Test: Two consecutive MAC operations.
    
    Verifies FSM correctly returns to idle and can start a new operation.
    
    Operation 1: 9 × (2 × 3) = 54
    Operation 2: 9 × (4 × 5) = 180
    """
    cocotb.start_soon(Clock(dut.clk, CLK_PERIOD_NS, units="ns").start())
    
    drv = MacDriver(dut)
    await drv.hard_reset()
    
    # First operation
    result1 = await drv.run_mac9([2]*9, [3]*9)
    expected1 = 54
    dut._log.info(f"Op1 result: {result1}, expected: {expected1}")
    assert result1 == expected1, f"Op1: expected {expected1}, got {result1}"
    
    # Small gap between operations
    await ClockCycles(dut.clk, 10)
    
    # Verify FSM is idle
    status = await drv.read_status()
    assert not status['busy'], "FSM should be idle between operations"
    
    # Second operation
    result2 = await drv.run_mac9([4]*9, [5]*9)
    expected2 = 180
    dut._log.info(f"Op2 result: {result2}, expected: {expected2}")
    assert result2 == expected2, f"Op2: expected {expected2}, got {result2}"
    
    dut._log.info("✓ PASS: Back-to-back operations")