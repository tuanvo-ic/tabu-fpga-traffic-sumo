# FPGA READINESS ASSESSMENT (`tabu_fpga_core`)

## 1. Current Hardware-Readiness Level
- **Verified Software-to-Hardware Golden Model (`READY`):**
  - Multiplier-free iteration kernel: $\Delta E_{s:a\to b} = G_b - G_a$, sparse $O(d_{\max})$ field update, zero PRNG (`(s, b)` priority tie-breaking).
  - Proven two's-complement register bounds enforced per iteration:
    - $B = 8$ bit $\implies B_G = 10$ bit, $B_{\Delta E} = 11$ bit, $B_E = 13$ bit (`0` overflows verified).
    - $B = 12$ bit $\implies B_G = 14$ bit, $B_{\Delta E} = 15$ bit, $B_E = 17$ bit (`0` overflows verified).
  - Fixed-degree Sparse ELLPACK tables exported to `.mem` (`J_sparse_deg.mem`, `J_sparse_idx.mem`, `J_sparse_val.mem`), compressing `Grid 2×2` (`N_free=112`) by **`6.588×`** (`1,904` vs `12,544` words) for standard 36/72-bit Dual-Port BRAM ports.
  - Standalone `HardwareSafetyFSM` + `combinational_conflict_lut` covering 2-phase and 4-phase NEMA masks plus `max_red = 90 s` anti-starvation and watchdog fallback.

## 2. Not Yet Completed (`NOT SYNTHESIZED`)
- **No RTL (`.v`/`.sv`) or Vitis HLS (`.cpp`) implementation** is included yet in this repository.
- **No FPGA synthesis metrics** (`LUT`, `FF`, `BRAM`, `Fmax`, `WNS`, `Power`) are claimed as measured values; latency figures (`~60–80 us` for 200 iterations at `100 MHz`) are architectural cycle-budget estimates (`~2*d_max + 6` cycles/iteration with a 2-stage pipelined comparator tree).
