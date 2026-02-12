"""
================================================================================
test.py - Testbench for tt_um_neuromurf_seq_mac9u7
================================================================================

TinyTapeout cocotb testbench for the 9-Tap Sequential MAC Accelerator.
Tests the design through the standard TinyTapeout interface.

Note: The DUT is accessed through tb.dut hierarchy when using tb.v wrapper.
================================================================================
"""

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge, ClockCycles, Timer

CLK_PERIOD_NS = 20  # 50 MHz

# Timing constants
SYNC_CYCLES = 4
MULT_CYCLES = 12
READ_CYCLES = 6

# Control bit positions
BIT_TOGGLE   = 0
BIT_TYPE     = 1
BIT_START    = 2
BIT_NEXT     = 4
BIT_SOFT_RST = 5
BIT_STATUS   = 7

# Status bit positions
ST_BUSY       = 0
ST_DONE       = 1
ST_READY      = 2
ST_BYTE_VALID = 3


def build_uio(toggle=0, dtype=0, start=0, next_byte=0, soft_rst=0, status_sel=0):
    """Build uio_in control byte."""
    return (
        (status_sel << BIT_STATUS) |
        (soft_rst   << BIT_SOFT_RST) |
        (next_byte  << BIT_NEXT) |
        (start      << BIT_START) |
        (dtype      << BIT_TYPE) |
        (toggle     << BIT_TOGGLE)
    )


def decode_status(status):
    """Decode status byte into flags."""
    return {
        'busy':       (status >> ST_BUSY) & 1,
        'done':       (status >> ST_DONE) & 1,
        'ready':      (status >> ST_READY) & 1,
        'byte_valid': (status >> ST_BYTE_VALID) & 1,
    }


class MacDriver:
    """Driver class for seq_mac through TinyTapeout interface."""
    
    def __init__(self, tb):
        """
        Initialize with testbench top level.
        Access signals through tb directly (not tb.dut) as tb.v defines signals at top.
        """
        self.tb = tb
        self.toggle_state = 0
    
    async def reset(self):
        """Apply hard reset."""
        self.tb.rst_n.value = 0
        self.tb.ena.value = 1
        self.tb.ui_in.value = 0
        self.tb.uio_in.value = 0
        self.toggle_state = 0
        
        await Timer(100, units="ns")
        self.tb.rst_n.value = 1
        await ClockCycles(self.tb.clk, 10)
        
        self.tb._log.info("Reset complete")
    
    async def read_status(self):
        """Read status byte."""
        self.tb.uio_in.value = build_uio(toggle=self.toggle_state, status_sel=1)
        await ClockCycles(self.tb.clk, 2)
        return decode_status(int(self.tb.uo_out.value))
    
    async def wait_ready(self, timeout=100):
        """Wait for ready flag."""
        for _ in range(timeout):
            status = await self.read_status()
            if status['ready']:
                return True
            await RisingEdge(self.tb.clk)
        return False
    
    async def wait_done(self, timeout=500):
        """Wait for byte_valid flag."""
        for _ in range(timeout):
            status = await self.read_status()
            if status['byte_valid']:
                return True
            await RisingEdge(self.tb.clk)
        return False
    
    async def start_operation(self):
        """Start MAC operation."""
        self.tb._log.info("Starting MAC...")
        self.toggle_state = 0
        
        self.tb.uio_in.value = build_uio(toggle=0, start=1)
        await ClockCycles(self.tb.clk, SYNC_CYCLES)
        self.tb.uio_in.value = build_uio(toggle=0, start=0)
        await ClockCycles(self.tb.clk, 2)
        
        return await self.wait_ready(50)
    
    async def send_weight(self, weight):
        """Send weight value."""
        self.tb.ui_in.value = weight
        self.tb.uio_in.value = build_uio(toggle=self.toggle_state, dtype=0)
        await ClockCycles(self.tb.clk, 2)
        
        self.toggle_state = 1 - self.toggle_state
        self.tb.uio_in.value = build_uio(toggle=self.toggle_state, dtype=0)
        await ClockCycles(self.tb.clk, SYNC_CYCLES)
    
    async def send_input(self, input_val):
        """Send input value."""
        self.tb.ui_in.value = input_val
        self.tb.uio_in.value = build_uio(toggle=self.toggle_state, dtype=1)
        await ClockCycles(self.tb.clk, 2)
        
        self.toggle_state = 1 - self.toggle_state
        self.tb.uio_in.value = build_uio(toggle=self.toggle_state, dtype=1)
        await ClockCycles(self.tb.clk, MULT_CYCLES)
    
    async def send_tap(self, weight, input_val):
        """Send one weight-input pair."""
        await self.send_weight(weight)
        await self.send_input(input_val)
    
    async def read_result(self):
        """Read 3-byte result."""
        self.tb._log.info("Reading result...")
        
        self.tb.uio_in.value = build_uio(toggle=self.toggle_state, status_sel=0)
        await ClockCycles(self.tb.clk, 4)
        
        byte0 = int(self.tb.uo_out.value)
        self.tb._log.info(f"  Byte0: 0x{byte0:02X}")
        
        self.tb.uio_in.value = build_uio(toggle=self.toggle_state, next_byte=1)
        await ClockCycles(self.tb.clk, SYNC_CYCLES)
        self.tb.uio_in.value = build_uio(toggle=self.toggle_state, next_byte=0)
        await ClockCycles(self.tb.clk, READ_CYCLES)
        
        byte1 = int(self.tb.uo_out.value)
        self.tb._log.info(f"  Byte1: 0x{byte1:02X}")
        
        self.tb.uio_in.value = build_uio(toggle=self.toggle_state, next_byte=1)
        await ClockCycles(self.tb.clk, SYNC_CYCLES)
        self.tb.uio_in.value = build_uio(toggle=self.toggle_state, next_byte=0)
        await ClockCycles(self.tb.clk, READ_CYCLES)
        
        byte2 = int(self.tb.uo_out.value)
        self.tb._log.info(f"  Byte2: 0x{byte2:02X}")
        
        # Final next_byte to return to IDLE
        self.tb.uio_in.value = build_uio(toggle=self.toggle_state, next_byte=1)
        await ClockCycles(self.tb.clk, SYNC_CYCLES)
        self.tb.uio_in.value = build_uio(toggle=self.toggle_state, next_byte=0)
        await ClockCycles(self.tb.clk, READ_CYCLES)
        
        return byte0 | (byte1 << 8) | ((byte2 & 0x0F) << 16)
    
    async def run_mac9(self, weights, inputs):
        """Run complete 9-tap MAC."""
        assert len(weights) == 9 and len(inputs) == 9
        
        started = await self.start_operation()
        assert started, "Failed to start"
        
        for i, (w, x) in enumerate(zip(weights, inputs)):
            self.tb._log.info(f"  Tap {i}: W={w}, X={x}")
            await self.send_tap(w, x)
        
        await ClockCycles(self.tb.clk, 5)
        done = await self.wait_done(200)
        assert done, "Timeout"
        
        return await self.read_result()


@cocotb.test()
async def test_reset(dut):
    """Test reset behavior."""
    # dut here is the 'tb' module from tb.v
    cocotb.start_soon(Clock(dut.clk, CLK_PERIOD_NS, units="ns").start())
    drv = MacDriver(dut)
    await drv.reset()
    
    assert dut.uio_oe.value == 0, "uio_oe should be 0"
    status = await drv.read_status()
    assert not status['busy'], "busy should be 0"
    
    dut._log.info("✓ PASS: Reset")


@cocotb.test()
async def test_bist(dut):
    """Test BIST pattern: 9×(3×5) = 135."""
    cocotb.start_soon(Clock(dut.clk, CLK_PERIOD_NS, units="ns").start())
    drv = MacDriver(dut)
    await drv.reset()
    
    result = await drv.run_mac9([3]*9, [5]*9)
    expected = 135
    
    dut._log.info(f"Result: {result}, Expected: {expected}")
    assert result == expected, f"Expected {expected}, got {result}"
    dut._log.info("✓ PASS: BIST")


@cocotb.test()
async def test_max_values(dut):
    """Test max values: 9×(255×255) = 585225."""
    cocotb.start_soon(Clock(dut.clk, CLK_PERIOD_NS, units="ns").start())
    drv = MacDriver(dut)
    await drv.reset()
    
    result = await drv.run_mac9([255]*9, [255]*9)
    expected = 585225
    
    dut._log.info(f"Result: {result} (0x{result:06X}), Expected: {expected} (0x{expected:06X})")
    assert result == expected, f"Expected {expected}, got {result}"
    dut._log.info("✓ PASS: Max values")