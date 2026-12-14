# Parallel SOR Hardware Accelerator on PYNQ-Z2

An 8-lane parallel hardware accelerator for the **Successive Over-Relaxation (SOR)** iterative linear solver, implemented in Verilog and deployed on a **TUL PYNQ-Z2 (Zynq-7000 XC7Z020)** FPGA.

## Architecture Highlights

- **8-Lane Parallel Datapath:** Computes 8 grid updates concurrently per cycle using dedicated processing elements (PEs) with conflict-free BRAM banking.
- **Q16.16 Fixed-Point Arithmetic:** Balances numerical precision and DSP48E1 slice utilization, matching the floating-point software reference with zero error on target test grids.
- **PS–PL Integration:** Controlled from the ARM Cortex-A9 Processing System (PS) via AXI4-Lite registers and high-throughput BRAM/DMA data transfers.

## Performance Summary

| Metric | Programmable Logic (PL) Accelerator | Notes |
| :--- | :--- | :--- |
| **Target Device** | Xilinx Zynq-7000 (`xc7z020clg400-1`) | PYNQ-Z2 Board |
| **Parallelism** | 8 lanes | Q16.16 fixed-point |
| **PL Clock Frequency** | 50 MHz | 20 ns clock period |
| **Convergence Latency** | 624 clock cycles (12.48 µs) | Verified against ARM Cortex-A9 PS baseline |

## Repository Layout

- `rtl/` — Synthesizable Verilog modules and simulation testbenches.
- `vivado/` — TCL scripts to regenerate the Vivado project and block design.
- `overlay/` — Pre-built `.bit` bitstream and `.hwh` hardware handoff files.
- `sw/` — PYNQ Python overlay driver, Jupyter verification notebook, and C reference implementation.
- `docs/` — Architecture diagrams, Vivado utilization/timing reports, and logic analyzer captures.

## Quickstart on PYNQ-Z2

1. Copy the `overlay/` and `sw/` directories onto your PYNQ-Z2 board (e.g., `/home/xilinx/jupyter_notebooks/sor_accelerator/`).
2. Open `sw/sor_pynq_demo.ipynb` in Jupyter on the board.
3. Load the overlay and run the benchmark cells:
   ```python
   from pynq import Overlay
   ol = Overlay("../overlay/sor_accel.bit")
