<!---

This file is used to generate your project datasheet. Please fill in the information below and delete any unused
sections.

You can also include images in this folder and reference them in the markdown. Each image must be less than
512 kb in size, and the combined size of all images must be less than 1 MB.
-->

## How it works

 This project is a 9-tap sequential Multiply-Accumulate (MAC) accelerator designed for neural network inference applications. The design architecutre consists of three main mdoules: top-level wrapper, 11-state control FSM and arithmetic datapath module.

## How to test

Interface with MCU (e.g., TT on-board RP2040/RP2350 MCU), assert 'rst_n' LOW, start MAC, send data (either weights or test values) through ui_in pins (controll data type throuhg 'data_type' and 'data_toggle' pins), read results (select between status and results) to feed back to MCU for classification.

## External hardware

RP2040/RP2350 or any other MCU for controlling the design. For example, using TinyTapeout demo board for convenient interfacing (optional).
