# Parameterized N×N Signed MAC Systolic Array (SystemVerilog + DPI-C)

A hardware **matrix multiplication accelerator** written in SystemVerilog and verified with a closed-loop SystemVerilog testbench paired with a portable **C golden reference model (DPI-C)** in **Siemens QuestaSim 10.7c**.

> **Project Stage:** **Phase 1 Complete** — Clean RTL, portable DPI-C C golden model, closed-loop self-checking testbench, protocol corner tests, reset recovery, and 500-transaction weighted-random verification passing at `N = 4`, `DATA_W = 8`, `ACC_W = 32` (`0` errors). SystemVerilog Assertions (SVA), functional coverage, and UVM are planned for **Phase 2**.

---

## Table of Contents

1. [What Is This Project? (Plain-English Guide)](#1-what-is-this-project-plain-english-guide)
2. [Why Matrix Multiplication & Systolic Arrays Matter](#2-why-matrix-multiplication--systolic-arrays-matter)
3. [Key Features](#3-key-features)
4. [Architecture Overview](#4-architecture-overview)
5. [How the Numbers Flow (Wavefront & Timing Math)](#5-how-the-numbers-flow-wavefront--timing-math)
6. [File Structure](#6-file-structure)
7. [Parameters & Top-Level Ports](#7-parameters--top-level-ports)
8. [Module-by-Module Breakdown](#8-module-by-module-breakdown)
9. [How Verification Works (SV + DPI-C Golden Model)](#9-how-verification-works-sv--dpi-c-golden-model)
10. [What Tests Are Included (and Why)](#10-what-tests-are-included-and-why)
11. [Build & Run It Yourself (Step-by-Step)](#11-build--run-it-yourself-step-by-step)
12. [Verified Simulation Results](#12-verified-simulation-results)
13. [Common Errors & Troubleshooting](#13-common-errors--troubleshooting)
14. [Known v1 Limitations](#14-known-v1-limitations)
15. [Phase 2 Roadmap (Next Steps)](#15-phase-2-roadmap-next-steps)
16. [Author](#16-author)

---

## 1. What Is This Project? (Plain-English Guide)

Think of **matrix multiplication** as multiplying two grids of numbers (**Matrix A** and **Matrix B**) to produce a third grid (**Matrix C**). Every modern AI system—from voice assistants to image recognition—spends most of its time doing millions of these multiplications.

A normal processor reads numbers from memory one at a time, multiplies them, writes the result back, and repeats. A **systolic array** works more like a **bucket brigade or factory assembly line**:

* Instead of one worker running back and forth to storage, you arrange tiny identical calculator tiles (**Processing Elements**, or **PEs**) into an `N × N` grid.
* Numbers from **Matrix A** enter from the left edge and pass **right**, one tile per heartbeat (clock cycle).
* Numbers from **Matrix B** enter from the top edge and pass **down**, one tile per heartbeat.
* Every time two numbers meet inside a tile, that tile **multiplies them and adds the product to its running total** (a **MAC** — Multiply-Accumulate operation).
* Once the final heartbeat finishes, every tile holds one finished cell of **Matrix C**, which streams out one row at a time.

> **Why is it called "systolic"?** The word comes from *systole* (a heartbeat). Just like your heart pumps blood rhythmically through vessels, the chip's clock pumps data rhythmically through neighboring tiles.

And what is **verification**? Before spending millions of dollars manufacturing a chip, engineers simulate the hardware design (**DUT** — Design Under Test) and test it with hundreds of tricky inputs. Here, a plain **C program** acts as the trusted calculator (the **golden reference model**), and a **SystemVerilog testbench** compares every single hardware answer against the C answer automatically.

---

## 2. Why Matrix Multiplication & Systolic Arrays Matter

* **Data Reuse:** Each input value entering the grid is reused across an entire row or column of tiles, cutting down expensive memory fetches.
* **Regular, Scalable Layout:** Connecting only immediate neighbors keeps wires short and makes it easy to scale the grid from `2 × 2` to `4 × 4`, `8 × 8`, and beyond by changing a single parameter (`N`).
* **AI Hardware Foundation:** Google TPUs and modern NPUs use signed **INT8** inputs accumulated into **INT32** outputs to keep power low without overflowing intermediate sums—the exact data precision used here (`DATA_W = 8`, `ACC_W = 32`).

*(Note: This project implements the pure matrix-multiplication core `C = A × B`. Full neural network layers typically add quantization/scaling and non-linear activation blocks such as ReLU or Softmax after accumulation.)*

---

## 3. Key Features

* **Parameterized RTL:** Configurable matrix size `N` (`N >= 2`), signed operand width `DATA_W` (default `8`), and accumulator width `ACC_W` (default `32`).
* **Time-0 Parameter Safety Guards:** Fails fast with `$fatal` if `N < 2` or if `ACC_W < 2 * DATA_W + $clog2(N)` (prevents illegal `[-1:0]` bit vectors and silent accumulator overflow).
* **Registered Moore `CLEAR` State:** Dedicated `CLEAR` state in `controller_fsm` drives `clear_acc` purely from flip-flop state rather than combinationally from the external `start` pin, avoiding high-fanout input-to-register glitch paths.
* **Fully Registered Input Skew Buffers:** Every lane `i` uses `i + 1` register stages (no combinational bypass on Lane 0), breaking the primary-input → multiplier → accumulator timing path.
* **Explicit Signed Width Casting:** Uses `ACC_W'(product)` inside each PE so signed products sign-extend cleanly without implicit-width lint warnings.
* **Input Zero-Gating:** After the `N`-cycle accept window (`in_ready == 1`), external inputs are gated to `0` automatically so leftover data on the pins cannot corrupt ongoing accumulations.
* **Downstream Backpressure Support:** Output drain pauses cleanly whenever `out_ready == 0`, holding `valid_out` and `c_row_out` steady until the receiver is ready.
* **Portable DPI-C Golden Reference Model:** Decoupled C function `MatrixMul` guarded with `extern "C"`, `const int *` inputs, and `DPI_DLLESPEC` for compatibility across Windows QuestaSim and C++ simulation flows.
* **Defensive Closed-Loop Testbench:** Releases reset on `negedge clk` (avoiding posedge race conditions), waits on `in_ready` with watchdogs, injects deliberate garbage inputs post-window, tests hostile `start` and long stall scenarios, verifies mid-compute and mid-drain reset recovery, prints full 2D matrices on failure, and exits with `$fatal(1, ...)` on any mismatch.

---

## 4. Architecture Overview

```text
                       b_in[0..N-1] (Rows of B, fed cycle k = 0..N-1)
                                     |
                                     v
                         +-----------------------+
                         |  Input Zero-Gating    | <--- in_ready
                         +-----------------------+
                                     |
                                     v
                         +-----------------------+
                         |  Skew Buffer B        |  (Lane c delay = c + 1 cycles)
                         +-----------------------+
                                     | b_skewed[0..N-1]
                                     v
a_in[0..N-1] ---> [Zero-Gate] ---> [Skew Buffer A] ---> +--------+--------+--------+
(Cols of A)           ^          (Lane r delay = r+1)   | PE(0,0)| PE(0,1)|  ...   |
                      |                                 +--------+--------+--------+
                      |                                 | PE(1,0)| PE(1,1)|  ...   |
               +-------------+                          +--------+--------+--------+
  start -----> | controller_ | -- pe_en / clear_acc --> |  ...   |  ...   |PE(N-1, |
  out_ready -> |     fsm     |                          |        |        |  N-1)  |
  rst_n -----> |  (5-state)  | -- drain_row_idx ------> +--------+--------+--------+
               +-------------+                                       | c_matrix[N][N]
                  |   |   |                                          v
            in_ready busy done  valid_out <---          +--------------------------+
                                                        |   Output Drain Row Mux   |
                                                        +--------------------------+
                                                                     |
                                                                     v
                                                           c_row_out[0..N-1]
```

### Control FSM State Diagram (`controller_fsm.sv`)

```text
          start == 1                         cycle_cnt == 3N - 2
+------+ -----------> +-------+ -----------> +---------+ -----------> +-------+
| IDLE |              | CLEAR |   1 cycle    | COMPUTE |              | DRAIN |
+------+ <----------- +-------+              +---------+              +-------+
   ^       1 cycle    (clear_acc = 1)        (pe_en = 1;                  |
   |                                          in_ready = 1 for            | out_ready &&
   |                  +-------+               first N cycles)             | row_cnt == N - 1
   +----------------- | DONE  | <-----------------------------------------+
                      +-------+
                      (done = 1)

* Async active-low rst_n == 0 forces IDLE, cycle_cnt = 0, and row_cnt = 0 from any state.
* busy is high in CLEAR, COMPUTE, DRAIN, and DONE (busy = (state != IDLE)).
* Start pulses arriving while busy are ignored until the FSM returns to IDLE.
```

---

## 5. How the Numbers Flow (Wavefront & Timing Math)

### Why Skew Buffers Are Needed

Inside `PE(r, c)`, we want element **`A[r][k]`** (moving right) and element **`B[k][c]`** (moving down) to meet on the **exact same clock edge** for every `k = 0 .. N-1`.

During the `N` input cycles (`in_ready = 1`), the producer feeds:
* `a_in[r] = A[r][k]` (Column `k` of `A`, entering Row `r` from the left)
* `b_in[c] = B[k][c]` (Row `k` of `B`, entering Column `c` from the top)

Without skewing, `PE(0, 1)` would receive `A[0][0]` one cycle late while receiving `B[0][1]` right away—wrong match! Registering lane `i` by **`i + 1`** cycles turns both streams into a diagonal wavefront:

| Lane `i` | Shift-Register Stages (`shift_reg [i+1]`) | Delay Before Array Edge |
|---|---|---|
| Lane 0 | 1 stage | 1 clock cycle (no combinational bypass) |
| Lane 1 | 2 stages | 2 clock cycles |
| Lane 2 | 3 stages | 3 clock cycles |
| Lane `i` | `i + 1` stages | `i + 1` clock cycles |

Tracing arrival at any tile `PE(r, c)` for inner index `k`:
* `A[r][k]` enters skew lane `r` at cycle `k`, waits `r + 1` cycles, hops `c` tiles right → arrives at cycle **`k + r + c + 1`**.
* `B[k][c]` enters skew lane `c` at cycle `k`, waits `c + 1` cycles, hops `r` tiles down → arrives at cycle **`k + c + r + 1`**.

Both arrive on the exact same cycle!

### Total Latency Math

* Last tile to finish is `PE(N-1, N-1)` on index `k = N - 1`:
  `cycle_cnt = (N - 1) + (N - 1) + (N - 1) + 1 = 3N - 2`
* Because `cycle_cnt` counts `0` through `3N - 2`, **`COMPUTE_CYCLES = 3N - 1`**:
  * `N = 2` → `5` compute cycles
  * `N = 3` → `8` compute cycles
  * `N = 4` → `11` compute cycles
  * `N = 8` → `23` compute cycles
* **Un-stalled end-to-end transaction latency:**
  `1 (IDLE start) + 1 (CLEAR) + (3N - 1) (COMPUTE) + N (DRAIN) + 1 (DONE)` = **`4N + 2` cycles** (`18` cycles at `N = 4`).

### Accumulator Bit-Width Safety Math

For signed two's complement operands of width `DATA_W`:
* Value range is `[-2^(DATA_W-1), +2^(DATA_W-1) - 1]` (for `DATA_W = 8`: `-128` to `+127`).
* Largest single product is `(-128) × (-128) = +16,384`.
* Worst-case sum across `N` terms is `N × 2^(2·DATA_W - 2)`.
* Required minimum signed accumulator width: **`ACC_W >= 2 * DATA_W + $clog2(N)`**.
  * At `N = 4`, `DATA_W = 8`: max sum is `4 × 16,384 = 65,536`, which exceeds signed 17-bit max (`65,535`), so at least **18 bits** are required (`16 + 2 = 18`). Default `ACC_W = 32` provides wide headroom.

---

## 6. File Structure

```text
Systolic_Array/
├── controller_fsm.sv    # 5-state Moore control FSM (IDLE, CLEAR, COMPUTE, DRAIN, DONE)
├── pe.sv                # Single signed Multiply-Accumulate (MAC) Processing Element
├── skew_buffer.sv       # Fully registered diagonal input skew buffer (delay i + 1)
├── systolic_array.sv    # N x N PE mesh using N+1 wire-grid interconnect
├── systolic_top.sv      # Top-level integration, param guards, zero-gating, drain mux
├── sample_DPI_test.c    # Portable C golden reference model (MatrixMul via DPI-C)
├── tb_systolic_top.sv   # Self-checking closed-loop SystemVerilog testbench
└── run.do               # Optional QuestaSim compile & run script (create locally)
```

---

## 7. Parameters & Top-Level Ports

### Design Parameters (`systolic_top`)

| Parameter | Default | Constraint | Description |
|---|---|---|---|
| `N` | `4` | `N >= 2` | Matrix dimension (`N × N` grid of PEs; `$clog2(1) = 0` makes `N = 1` illegal) |
| `DATA_W` | `8` | `>= 2` | Signed input operand bit width (INT8 by default) |
| `ACC_W` | `32` | `>= 2*DATA_W + $clog2(N)` | Signed accumulator & output bit width (INT32 by default) |

### Testbench-Only Parameters (`tb_systolic_top`)

| Parameter | Default | Description |
|---|---|---|
| `NUM_RAND_TESTS` | `500` | Number of weighted constrained-random matrices executed per run |
| `VERBOSE` | `1'b0` | Set `-GVERBOSE=1` to print full 2D matrices on passing runs too (failures print automatically) |

### Top-Level Ports (`systolic_top`)

| Port | Direction | Width / Type | Description |
|---|---|---|---|
| `clk` | Input | `logic` | System clock (`100 MHz` / `10 ns` period in testbench) |
| `rst_n` | Input | `logic` | Active-low asynchronous reset |
| `start` | Input | `logic` | Starts a new matrix multiplication when sampled high in `IDLE` |
| `out_ready` | Input | `logic` | Downstream ready signal; `0` stalls the drain row counter |
| `a_in` | Input | `logic signed [DATA_W-1:0] [N]` | Column `k` of Matrix A (active during the `N`-cycle `in_ready` window) |
| `b_in` | Input | `logic signed [DATA_W-1:0] [N]` | Row `k` of Matrix B (active during the `N`-cycle `in_ready` window) |
| `in_ready` | Output | `logic` | High for the first `N` cycles of `COMPUTE`, marking the valid input window |
| `valid_out` | Output | `logic` | High during `DRAIN` indicating `c_row_out` holds a valid output row |
| `busy` | Output | `logic` | High in `CLEAR`, `COMPUTE`, `DRAIN`, and `DONE` |
| `done` | Output | `logic` | Single-cycle pulse after the last row drains before returning to `IDLE` |
| `c_row_out` | Output | `logic signed [ACC_W-1:0] [N]` | Output row `drain_row_idx` of Matrix C |

---

## 8. Module-by-Module Breakdown

* **`controller_fsm.sv`** — Coordinates all phases across `IDLE → CLEAR → COMPUTE → DRAIN → DONE`. Uses a 3-bit state enum, maintains `cycle_cnt` (`0..3N-2`) and `row_cnt` (`0..N-1`), asserts `clear_acc` strictly as a Moore output during `CLEAR`, keeps `pe_en = 0` outside `COMPUTE`, pauses `row_cnt` whenever `out_ready == 0`, and checks `N >= 2` at Time 0.
* **`skew_buffer.sv`** — Instantiated twice in `systolic_top` (`u_skew_a` and `u_skew_b`). Every lane `i` implements an `i + 1`-stage shift register (`shift_reg [i+1]`) with separate `if (!rst_n)` and `else if (clear)` reset branches, avoiding combinational bypass paths and mixed async/sync reset lint patterns.
* **`pe.sv`** — Computes `product = a_in * b_in` (`logic signed [2*DATA_W-1:0]`), forwards `a_in → a_out` and `b_in → b_out` when `en` is high, and accumulates `c_out <= c_out + ACC_W'(product)`.
* **`systolic_array.sv`** — Connects `N × N` instances of `pe` using `N+1`-sized wire meshes (`a_wire [N][N+1]` and `b_wire [N+1][N]`), eliminating messy boundary `if/else` generate logic.
* **`systolic_top.sv`** — Enforces Time-0 parameter checks (`N >= 2`, `ACC_W >= 2*DATA_W + $clog2(N)`), gates `a_in`/`b_in` with `in_ready`, connects the FSM, both skew buffers, and the array, and drives `c_row_out` via a combinational row mux.
* **`sample_DPI_test.c`** — Implements `MatrixMul(const int *A, const int *B, int *C, int N)` in plain C, accumulating each dot product into a local `sum`. Wrapped in `#ifdef __cplusplus extern "C"` and decorated with `DPI_DLLESPEC` for clean cross-tool linkage.
* **`tb_systolic_top.sv`** — Drives stimulus, calls `MatrixMul` via DPI-C to obtain `exp_c`, drains DUT outputs into `act_c`, verifies handshakes and reset recovery, and reports failures with full 2D matrix dumps.

---

## 9. How Verification Works (SV + DPI-C Golden Model)

DPI-C (Direct Programming Interface for C) lets SystemVerilog call standard C functions directly during simulation—no intermediate files or sockets needed.

```text
+-----------------------------------+        A[N][N], B[N][N], N        +------------------------+
|        tb_systolic_top.sv         | --------------------------------> |   sample_DPI_test.c    |
|  1. Generate A and B matrices     |                                   |                        |
|  2. Drive A, B into DUT           | <-------------------------------- |   MatrixMul(A, B, C, N)|
|  3. Drain act_c from systolic_top |           exp_c (C[N][N])         |   (Golden C Reference) |
|  4. Compare act_c vs. exp_c       |                                   +------------------------+
+-----------------------------------+
```

* **Zero duplicate math in SV:** `tb_systolic_top.sv` copies 4-state `logic signed [DATA_W-1:0]` arrays into 2-state `int` arrays, calls `MatrixMul(a_dpi, b_dpi, c_dpi, N)`, and compares every DUT output against `exp_c`.
* **Why `import "DPI-C"` only (no `export`):** Here, SystemVerilog acts as the testbench master controlling clocks, resets, and stimulus, calling C purely for reference math. `export "DPI-C"` (where C drives SV tasks) is unnecessary for this architecture.
* **Width note for experiments:** `sample_DPI_test.c` uses a 32-bit signed `int` accumulator, which matches `ACC_W = 32` for `DATA_W = 8`. If you experiment with `DATA_W = 16` and `N >= 4`, widen `sum` in C to `int64_t` (with a matching SV type) to avoid C overflow.

---

## 10. What Tests Are Included (and Why)

| Category | Test Case | What Bug It Targets |
|---|---|---|
| **Reset** | Power-on, mid-compute, and mid-drain reset checks | Verifies `rst_n` released on `negedge clk` clears `busy`, `done`, `in_ready`, and `valid_out` before release, and wipes partial sums/skew regs/counters |
| **Directed 1** | Identity matrix (`A × I = A`) | Basic sanity check (alone, identity hides swaps and transposes because `A×I = I×A = A×Iᵀ`) |
| **Directed 2** | Asymmetric signed matrix | Catches operand swaps (`A×B` vs `B×A`), transposes, and sign bugs |
| **Directed 3** | Extreme signed corner (alternating `-128` / `127`) | Non-constant rows/cols hitting `65,536` and `-65,024`—stresses sign-extension past 16-bit and 17-bit signed limits |
| **Directed 4** | Sparse matrix (mostly `0`s with `-128` / `127`) | Ensures sparse non-zero terms land in exact output positions without ghost leakage |
| **Directed 5** | Permutation / one-hot row shift | Exposes row/column misrouting and skew-lane indexing errors |
| **Protocol 1** | Medium stall (`5` cycles with `out_ready = 0` on row 0) | Checks that `row_cnt` freezes and data remains steady under backpressure |
| **Protocol 2** | Long stall (`12` cycles on row 0 + `8` cycles on last row) | Verifies no premature `done` pulse or row drop on the final boundary |
| **Protocol 3** | Multi-cycle `start` held (`4` cycles) | Ensures held `start` does not double-trigger `CLEAR` or restart the array |
| **Protocol 4** | Hostile `start` while `busy` (in `COMPUTE` and `DRAIN`) | Confirms mid-transaction `start` pulses are ignored safely |
| **Protocol 5** | `start` asserted on the `DONE` cycle | Verifies clean return to `IDLE` after `done` without glitching |
| **Post-Window** | Extreme garbage (`MAX_VAL` / `MIN_VAL`) driven after `N` cycles | Executed on every matrix test to prove `in_ready` zero-gating blocks stray inputs |
| **Random** | `500` weighted constrained-random matrices + `0–5` cycle idle gaps | Uses `rand_weighted_val()` (50% from `{MIN_VAL, -1, 0, 1, MAX_VAL}`, 50% full range) with random `out_ready` stalls |

### Why Reset Is Released on `negedge clk`

Every flip-flop in `controller_fsm`, `pe`, and `skew_buffer` triggers on `posedge clk` or `negedge rst_n`. Releasing `rst_n = 1'b1;` right after `@(posedge clk)` creates a simulation race at the same timestamp (some simulators release reset one cycle earlier than others). Releasing `rst_n` inside `apply_reset()` on `@(negedge clk)` provides a full half clock cycle (`5 ns` at `100 MHz`) of clean recovery margin before the next rising clock edge.

### Why `rand_weighted_val()` Matters

With plain uniform random INT8 values (`256` possibilities from `-128` to `+127`), hitting `-128` or `+127` happens only ~`0.8%` of the time per cell—so most `4 × 4` matrices contain no extremes at all. `rand_weighted_val()` flips a coin for each entry: half the time it picks from `{-128, -1, 0, 1, 127}`, and half the time it picks uniformly across the full signed range.

---

## 11. Build & Run It Yourself (Step-by-Step)

### Prerequisites

* **Siemens QuestaSim** (tested on `Questa Sim-64 vsim 10.7c Simulator 2018.08`, Windows 64-bit) with built-in DPI-C compilation support.
* Any plain text editor or HDL IDE to inspect or tweak parameters.

### Step 1: Prepare Your Working Folder

Create a folder named `Systolic_Array` and place all 7 source files inside it:
`controller_fsm.sv`, `pe.sv`, `skew_buffer.sv`, `systolic_array.sv`, `systolic_top.sv`, `sample_DPI_test.c`, and `tb_systolic_top.sv`.

Open QuestaSim and point its working directory to that folder (**File → Change Directory...** or `cd` in the Transcript window).

### Step 2: Compile and Simulate (Manual Commands in Transcript)

Run these commands one by one in the **Transcript** window:

```tcl
# 1. Stop any running simulation and ensure the work library exists
quit -sim
if {![file exists work]} { vlib work }

# 2. Compile RTL, testbench, and C DPI-C model together
vlog -sv -suppress 13314 controller_fsm.sv pe.sv skew_buffer.sv systolic_array.sv systolic_top.sv tb_systolic_top.sv sample_DPI_test.c

# 3. Launch simulation (N=4, seeded random run)
vsim -gui -voptargs="+acc" -GN=4 -sv_seed 12345 work.tb_systolic_top

# 4. Run until $finish / $fatal
run -all
```

### Step 3: Optional One-Command Script (`run.do`)

Save this as `run.do` in the same folder, then simply run `do run.do` in the Transcript:

```tcl
if {![file exists work]} {
    vlib work
}

quit -sim
vlog -sv -suppress 13314 controller_fsm.sv pe.sv skew_buffer.sv systolic_array.sv systolic_top.sv tb_systolic_top.sv sample_DPI_test.c
vsim -gui -voptargs="+acc" -GN=4 -sv_seed 12345 work.tb_systolic_top
run -all
```

### Step 4: Useful Run Overrides (No Code Edits Required)

```tcl
# Print full 2D matrices on PASS (use a small NUM_RAND_TESTS to keep the log readable)
vsim -gui -voptargs="+acc" -GN=4 -GVERBOSE=1 -GNUM_RAND_TESTS=5 -sv_seed 12345 work.tb_systolic_top
run -all

# Sweep multiple matrix sizes in batch mode (even and odd N)
foreach n {2 3 4 8} {
    vsim -c -GN=$n -sv_seed 12345 work.tb_systolic_top -do "run -all; quit -f"
}
```

### Step 5: What to Inspect in the Waveform (Optional Learning Tip)

Add `dut/clk`, `dut/rst_n`, `dut/start`, `dut/in_ready`, `dut/out_ready`, `dut/valid_out`, `dut/done`, `dut/u_ctrl/state`, `dut/u_ctrl/cycle_cnt`, `dut/a_skewed`, `dut/b_skewed`, and `dut/c_row_out` to the Wave window. Watch how `start` steps the FSM `IDLE → CLEAR → COMPUTE`, how `in_ready` opens for exactly `N` cycles, how lanes `0..N-1` leave the skew buffers staggered by one cycle each, and how `row_cnt` holds still whenever `out_ready` drops during `DRAIN`.

---

## 12. Verified Simulation Results

Tested with **QuestaSim-64 10.7c** at `N = 4`, `DATA_W = 8`, `ACC_W = 32`, `sv_seed = 12345`:

| Run Configuration | Matrix Transactions | Reset Checks | Errors | Finish Time |
|---|---:|---:|---:|---:|
| Full Regression (`NUM_RAND_TESTS = 500`, `VERBOSE = 0`) | 512 | 3 | **0** | `115,110 ns` |
| Verbose Sample Run (`NUM_RAND_TESTS = 5`, `VERBOSE = 1`) | 17 | 3 | **0** | `3,870 ns` |

### Summary Log Excerpt (500-Matrix Regression)

```text
# [RST_PASS] Reset | rst_n released after 3 cycles
# [PASS] Directed 1: Identity Matrix
# [PASS] Directed 2: Asymmetric Signed Matrix
# [PASS] Directed 3: Extreme Signed Corner
# [PASS] Directed 4: Sparse Matrix
# [PASS] Directed 5: Permutation / One-Hot Shift
# [PASS] Protocol: Medium Stall (5 cycles on row 0)
# [PASS] Protocol: Long Stall (12 cycles) + Last-Row Stall (8 cycles)
# [PASS] Protocol: Multi-Cycle Start Held (4 cycles)
# [PASS] Protocol: Hostile Start While Busy
# [PASS] Protocol: Start Asserted on DONE Cycle
# [RST_PASS] Reset | rst_n released after 3 cycles
# [PASS] Protocol: Mid-Compute Reset Recovery
# [RST_PASS] Reset | rst_n released after 3 cycles
# [PASS] Protocol: Mid-Drain Reset Recovery
# [RAND SUMMARY] 500 randomized matrices finished (0 error(s))
# =================================================
# ALL 4x4 SYSTOLIC ARRAY TESTS PASSED! (0 errors)
# =================================================
# ** Note: $finish    : tb_systolic_top.sv(512)
#    Time: 115110 ns  Iteration: 1  Instance: /tb_systolic_top
```

### Sample Matrix Dump (`VERBOSE = 1`, Directed 3)

```text
# TEST: Directed 3: Extreme Signed Corner (Matrix Size = 4x4)
#
# Matrix A (4x4):
#   [  -128  -128  -128  -128 ]
#   [   127   127   127   127 ]
#   [  -128  -128  -128  -128 ]
#   [   127   127   127   127 ]
#
# Matrix B (4x4):
#   [  -128   127  -128   127 ]
#   [  -128   127  -128   127 ]
#   [  -128   127  -128   127 ]
#   [  -128   127  -128   127 ]
#
# Matrix C (Actual DUT) (4x4):
#   [     65536    -65024     65536    -65024 ]
#   [    -65024     64516    -65024     64516 ]
#   [     65536    -65024     65536    -65024 ]
#   [    -65024     64516    -65024     64516 ]
#
# Matrix C (Expected)   (4x4):
#   [     65536    -65024     65536    -65024 ]
#   [    -65024     64516    -65024     64516 ]
#   [     65536    -65024     65536    -65024 ]
#   [    -65024     64516    -65024     64516 ]
#
# [PASS] Directed 3: Extreme Signed Corner | All 4x4 outputs matched Golden Model!
```

*Note: Reaching `65536` and `-65024` confirms proper signed extension beyond both 16-bit (`32,767`) and 17-bit (`65,535`) signed limits.*

---

## 13. Common Errors & Troubleshooting

| Symptom / Error | Cause | Fix |
|---|---|---|
| `vlog-7: Failed to open "sample_DPI_test.sv"` | Passed `.sv` instead of `.c` for the C DPI-C file | Change the filename in `vlog` to `sample_DPI_test.c` |
| `vlog-13314: Defaulting port '...' kind to 'var'` | QuestaSim warning on unpacked array `input logic` ports under `-svinputport=relaxed` | Harmless for simulation; pass `-suppress 13314` to `vlog` for a clean log without modifying RTL |
| `vsim-3770` or locked DLL on recompile | Old simulation is still holding the compiled DPI-C library open | Always run `quit -sim` before re-running `vlog` |
| C++ linker errors under Verilator | Missing `extern "C"` name-mangling guard | Already handled in `sample_DPI_test.c` via `#ifdef __cplusplus extern "C"` |
| Passing matrices or `Random_0..499` lines don't print | Default `VERBOSE = 1'b0` and `quiet_pass = 1'b1` keep regression logs compact | Override `-GVERBOSE=1` for full matrix dumps (failures always print automatically) |

---

## 14. Known v1 Limitations

Documented honestly as current v1 design boundaries:

* **Square matrices only (`K = N`):** Does not yet support rectangular/tiled GEMM (`M × K` multiplied by `K × N`).
* **Fixed `N`-cycle input window:** `in_ready` indicates the active accept window without an accompanying `in_valid` upstream stall handshake.
* **Non-overlapped compute and drain:** Accumulators double as the output buffer, so peak MAC utilization approaches ~`25%` (`N / (4N + 2)`: ~`22.2%` at `N = 4`, ~`23.5%` at `N = 8` without stalls).
* **Combinational drain mux:** `c_row_out` is muxed directly from `c_matrix` without an output skid buffer/register stage.
* **No synthesis/STA numbers yet:** Verified in behavioral RTL simulation; FPGA/ASIC area and Fmax benchmarks are planned later.
* **No SVA, functional coverage, or UVM yet:** Current results reflect self-checking directed, protocol, and weighted-random regression tests only (`N = 4` logged so far).

---

## 15. Phase 2 Roadmap (Next Steps)

1. **Multi-`N`, Multi-Seed Regression Sweep:** Run and archive pass logs for `N = 2, 3, 4, 8` across multiple `-sv_seed` values (and widen C accumulation to `int64_t` if sweeping `DATA_W = 16`).
2. **SystemVerilog Assertions (SVA):** Add black-box top-level interface assertions (`valid_out`/`c_row_out` stall stability, single-cycle `done`, X/Z checks) plus white-box `bind` assertions on `controller_fsm` and `pe`.
3. **Functional Coverage:** Track operand corners (`MIN_VAL`, `-1`, `0`, `1`, `MAX_VAL`), cross coverage, FSM transitions, stall lengths, and `start`-while-`busy`.
4. **UVM Verification Environment:** Migrate stimulus, checking, and coverage into a layered UVM environment while reusing `MatrixMul` directly inside the UVM scoreboard.
5. **Optional v2 Hardware Upgrades:** Output shadow-register bank (to overlap drain and compute), `in_valid` / AXI-Stream wrapper, configurable `K`, post-MAC quantization + ReLU, and synthesis/timing comparisons.

---

## 16. Author

**Lijin Wilson** — M.Tech in VLSI Design  
GitHub: [@LijinWilson](https://github.com/LijinWilson)

---

## Appendix A: Additional Verification Evidence — Complete Verbose Sample Run (`N = 4`, `VERBOSE = 1`, `NUM_RAND_TESTS = 5`)

This appendix records the exact transcript output and verified measurements from the full verbose `4 × 4` sample simulation run so readers can inspect every input matrix, golden expected output, DUT actual output, protocol check, and randomized sample directly.

### A.1 Run Summary (From Transcript)

| Field | Observed Value |
|---|---|
| **Matrix Size** | `4 × 4` |
| **Reset Checks (`[RST_PASS]`)** | `3 / 3` passed (`rst_n` released after `3` cycles each) |
| **Directed Matrix Tests** | `5 / 5` passed (`0` errors) |
| **Protocol Corner Tests** | `5 / 5` passed (`0` errors) |
| **Reset Recovery Tests** | `2 / 2` passed (`0` errors) |
| **Randomized Matrices** | `5 / 5` passed (`[RAND SUMMARY] 5 randomized matrices finished (0 error(s))`) |
| **Total Matrix Transactions** | `17 / 17` passed (`0` errors) |
| **Finish Statement** | `$finish : tb_systolic_top.sv(512)` |
| **Finish Time** | `3870 ns` (`Iteration: 1`, `Instance: /tb_systolic_top`) |
| **Random Seed** | Not printed in this transcript excerpt |

### A.2 Per-Test Matrix Range & Status Breakdown

| # | Test Name | Matrix Input Source | Observed `C` Min | Observed `C` Max | Result |
|---:|---|---|---:|---:|---|
| R1 | `[RST_PASS] Reset` | Power-on reset (`3` cycles) | — | — | PASS |
| 1 | `Directed 1: Identity Matrix` | `A = 1..16`, `B = I₄` | `1` | `16` | PASS |
| 2 | `Directed 2: Asymmetric Signed Matrix` | `A ∈ [-14, 10]`, `B ∈ [-14, 13]` | `-236` | `296` | PASS |
| 3 | `Directed 3: Extreme Signed Corner` | Alternating `-128` / `127` | `-65024` | `65536` | PASS |
| 4 | `Directed 4: Sparse Matrix` | `3/16` non-zeros in `A`, `B`, `C` | `-16256` | `0` | PASS |
| 5 | `Directed 5: Permutation / One-Hot Shift` | Scaled shifted row-selector `A` | `-28` | `15` | PASS |
| 6 | `Protocol: Medium Stall (5 cycles on row 0)` | Reuses Directed 2 (`A`, `B`) | `-236` | `296` | PASS |
| 7 | `Protocol: Long Stall (12 cycles) + Last-Row Stall (8 cycles)` | Reuses Directed 2 (`A`, `B`) | `-236` | `296` | PASS |
| 8 | `Protocol: Multi-Cycle Start Held (4 cycles)` | Reuses Directed 2 (`A`, `B`) | `-236` | `296` | PASS |
| 9 | `Protocol: Hostile Start While Busy` | Reuses Directed 2 (`A`, `B`) | `-236` | `296` | PASS |
| 10 | `Protocol: Start Asserted on DONE Cycle` | Reuses Directed 2 (`A`, `B`) | `-236` | `296` | PASS |
| R2 | `[RST_PASS] Reset` | Mid-compute reset (`3` cycles) | — | — | PASS |
| 11 | `Protocol: Mid-Compute Reset Recovery` | Reuses Directed 2 (`A`, `B`) | `-236` | `296` | PASS |
| R3 | `[RST_PASS] Reset` | Mid-drain reset (`3` cycles) | — | — | PASS |
| 12 | `Protocol: Mid-Drain Reset Recovery` | Reuses Directed 2 (`A`, `B`) | `-236` | `296` | PASS |
| 13 | `Random_0` | Weighted random (`A`, `B`) | `-8447` | `31074` | PASS |
| 14 | `Random_1` | Weighted random (`A`, `B`) | `-17362` | `10816` | PASS |
| 15 | `Random_2` | Weighted random (`A`, `B`) | `-16129` | `23488` | PASS |
| 16 | `Random_3` | Weighted random (`A`, `B`) | `-32384` | `12532` | PASS |
| 17 | `Random_4` | Weighted random (`A`, `B`) | `-21120` | `33353` | PASS |

### A.3 Observed Corner-Value Density in `Random_0` – `Random_4`

Counting how many entries in each `4 × 4` input matrix belong to the corner set `{-128, -1, 0, 1, 127}`:

| Random Test | Matrix `A` Corner Hits | Matrix `B` Corner Hits | Combined Corner Hits |
|---|---:|---:|---:|
| `Random_0` | `10 / 16` | `8 / 16` | `18 / 32` |
| `Random_1` | `7 / 16` | `7 / 16` | `14 / 32` |
| `Random_2` | `11 / 16` | `11 / 16` | `22 / 32` |
| `Random_3` | `9 / 16` | `8 / 16` | `17 / 32` |
| `Random_4` | `11 / 16` | `7 / 16` | `18 / 32` |
| **Total** | **`48 / 80` (`60.0%`)** | **`41 / 80` (`51.25%`)** | **`89 / 160` (`55.6%`)** |

### A.4 Key Verified Observations From This Transcript

* **Directed 2 math sanity check:** Every entry in Column 1 of `C` equals `30` because Column 1 of `B` is `[-3, -1, 1, 3]` (sum `= 0`), while each successive row of `A` shifts upward by `+5` in every position—so `5 × 0 = 0` change down the column, confirming proper row-by-column dot products.
* **Directed 3 overflow-margin proof:** `4 × (-128) × (-128) = 65,536`, exceeding the signed 17-bit maximum (`65,535`), while `4 × (-128) × 127 = -65,024` and `4 × 127 × 127 = 64,516` all match the golden C model.
* **Directed 4 sparsity:** Both `A` and `B` contain `13 / 16` zeros (`81.25%`) and `3 / 16` non-zeros (`-128` in `A`, `127` in `B`), producing exactly `3 / 16` non-zero outputs of `-16,256` at `C[0][0]`, `C[1][1]`, and `C[3][3]`.
* **Directed 5 row routing:** Each row of `A` selects a single row of `B` and scales it by `1`, `2`, `3`, or `4` (shifted circularly: row 0 picks `B` row 1 × `1`, row 1 picks `B` row 2 × `2`, row 2 picks `B` row 3 × `3`, row 3 picks `B` row 0 × `4`), verifying lane-to-row indexing.
* **Random output range exceeds 16-bit signed width:** In `Random_4`, `C[0][3] = 33,353` (`127×106 + 66×57 + 127×127 + 0×87`), exceeding signed 16-bit max (`32,767`). In `Random_3`, `C[1][2] = -32,384` (`1×1 + 127×1 + 127×(-128) + 127×(-128)`), approaching signed 16-bit min (`-32,768`).
* **Protocol/reset test inputs & labels:** All 5 protocol tests and both reset-recovery tests reuse the `Directed 2` asymmetric matrix (`A`, `B`, `C`), and all 3 `[RST_PASS]` lines display the default label `Reset` from `apply_reset()`.

### A.5 Complete Verbatim Transcript Output (`VERBOSE = 1`, `NUM_RAND_TESTS = 5`)

```text
 [RST_PASS] Reset | rst_n released after 3 cycles
# -------------------------------------------------
# TEST: Directed 1: Identity Matrix (Matrix Size = 4x4)
# 
# Matrix A (4x4):
#   [     1     2     3     4 ]
#   [     5     6     7     8 ]
#   [     9    10    11    12 ]
#   [    13    14    15    16 ]
# 
# Matrix B (4x4):
#   [     1     0     0     0 ]
#   [     0     1     0     0 ]
#   [     0     0     1     0 ]
#   [     0     0     0     1 ]
# 
# Matrix C (Actual DUT) (4x4):
#   [         1         2         3         4 ]
#   [         5         6         7         8 ]
#   [         9        10        11        12 ]
#   [        13        14        15        16 ]
# 
# Matrix C (Expected)   (4x4):
#   [         1         2         3         4 ]
#   [         5         6         7         8 ]
#   [         9        10        11        12 ]
#   [        13        14        15        16 ]
# 
# [PASS] Directed 1: Identity Matrix | All 4x4 outputs matched Golden Model!
# -------------------------------------------------
# 
# -------------------------------------------------
# TEST: Directed 2: Asymmetric Signed Matrix (Matrix Size = 4x4)
# 
# Matrix A (4x4):
#   [   -14   -11    -8    -5 ]
#   [    -9    -6    -3     0 ]
#   [    -4    -1     2     5 ]
#   [     1     4     7    10 ]
# 
# Matrix B (4x4):
#   [   -10    -3     4    11 ]
#   [    -8    -1     6    13 ]
#   [    -6     1     8   -14 ]
#   [    -4     3    10   -12 ]
# 
# Matrix C (Actual DUT) (4x4):
#   [       296        30      -236      -125 ]
#   [       156        30       -96      -135 ]
#   [        16        30        44      -145 ]
#   [      -124        30       184      -155 ]
# 
# Matrix C (Expected)   (4x4):
#   [       296        30      -236      -125 ]
#   [       156        30       -96      -135 ]
#   [        16        30        44      -145 ]
#   [      -124        30       184      -155 ]
# 
# [PASS] Directed 2: Asymmetric Signed Matrix | All 4x4 outputs matched Golden Model!
# -------------------------------------------------
# 
# -------------------------------------------------
# TEST: Directed 3: Extreme Signed Corner (Matrix Size = 4x4)
# 
# Matrix A (4x4):
#   [  -128  -128  -128  -128 ]
#   [   127   127   127   127 ]
#   [  -128  -128  -128  -128 ]
#   [   127   127   127   127 ]
# 
# Matrix B (4x4):
#   [  -128   127  -128   127 ]
#   [  -128   127  -128   127 ]
#   [  -128   127  -128   127 ]
#   [  -128   127  -128   127 ]
# 
# Matrix C (Actual DUT) (4x4):
#   [     65536    -65024     65536    -65024 ]
#   [    -65024     64516    -65024     64516 ]
#   [     65536    -65024     65536    -65024 ]
#   [    -65024     64516    -65024     64516 ]
# 
# Matrix C (Expected)   (4x4):
#   [     65536    -65024     65536    -65024 ]
#   [    -65024     64516    -65024     64516 ]
#   [     65536    -65024     65536    -65024 ]
#   [    -65024     64516    -65024     64516 ]
# 
# [PASS] Directed 3: Extreme Signed Corner | All 4x4 outputs matched Golden Model!
# -------------------------------------------------
# 
# -------------------------------------------------
# TEST: Directed 4: Sparse Matrix (Matrix Size = 4x4)
# 
# Matrix A (4x4):
#   [  -128     0     0     0 ]
#   [     0     0  -128     0 ]
#   [     0     0     0     0 ]
#   [     0  -128     0     0 ]
# 
# Matrix B (4x4):
#   [   127     0     0     0 ]
#   [     0     0     0   127 ]
#   [     0   127     0     0 ]
#   [     0     0     0     0 ]
# 
# Matrix C (Actual DUT) (4x4):
#   [    -16256         0         0         0 ]
#   [         0    -16256         0         0 ]
#   [         0         0         0         0 ]
#   [         0         0         0    -16256 ]
# 
# Matrix C (Expected)   (4x4):
#   [    -16256         0         0         0 ]
#   [         0    -16256         0         0 ]
#   [         0         0         0         0 ]
#   [         0         0         0    -16256 ]
# 
# [PASS] Directed 4: Sparse Matrix | All 4x4 outputs matched Golden Model!
# -------------------------------------------------
# 
# -------------------------------------------------
# TEST: Directed 5: Permutation / One-Hot Shift (Matrix Size = 4x4)
# 
# Matrix A (4x4):
#   [     0     1     0     0 ]
#   [     0     0     2     0 ]
#   [     0     0     0     3 ]
#   [     4     0     0     0 ]
# 
# Matrix B (4x4):
#   [    -7    -6    -5    -4 ]
#   [    -4    -3    -2    -1 ]
#   [    -1     0     1     2 ]
#   [     2     3     4     5 ]
# 
# Matrix C (Actual DUT) (4x4):
#   [        -4        -3        -2        -1 ]
#   [        -2         0         2         4 ]
#   [         6         9        12        15 ]
#   [       -28       -24       -20       -16 ]
# 
# Matrix C (Expected)   (4x4):
#   [        -4        -3        -2        -1 ]
#   [        -2         0         2         4 ]
#   [         6         9        12        15 ]
#   [       -28       -24       -20       -16 ]
# 
# [PASS] Directed 5: Permutation / One-Hot Shift | All 4x4 outputs matched Golden Model!
# -------------------------------------------------
# 
# -------------------------------------------------
# TEST: Protocol: Medium Stall (5 cycles on row 0) (Matrix Size = 4x4)
# 
# Matrix A (4x4):
#   [   -14   -11    -8    -5 ]
#   [    -9    -6    -3     0 ]
#   [    -4    -1     2     5 ]
#   [     1     4     7    10 ]
# 
# Matrix B (4x4):
#   [   -10    -3     4    11 ]
#   [    -8    -1     6    13 ]
#   [    -6     1     8   -14 ]
#   [    -4     3    10   -12 ]
# 
# Matrix C (Actual DUT) (4x4):
#   [       296        30      -236      -125 ]
#   [       156        30       -96      -135 ]
#   [        16        30        44      -145 ]
#   [      -124        30       184      -155 ]
# 
# Matrix C (Expected)   (4x4):
#   [       296        30      -236      -125 ]
#   [       156        30       -96      -135 ]
#   [        16        30        44      -145 ]
#   [      -124        30       184      -155 ]
# 
# [PASS] Protocol: Medium Stall (5 cycles on row 0) | All 4x4 outputs matched Golden Model!
# -------------------------------------------------
# 
# -------------------------------------------------
# TEST: Protocol: Long Stall (12 cycles) + Last-Row Stall (8 cycles) (Matrix Size = 4x4)
# 
# Matrix A (4x4):
#   [   -14   -11    -8    -5 ]
#   [    -9    -6    -3     0 ]
#   [    -4    -1     2     5 ]
#   [     1     4     7    10 ]
# 
# Matrix B (4x4):
#   [   -10    -3     4    11 ]
#   [    -8    -1     6    13 ]
#   [    -6     1     8   -14 ]
#   [    -4     3    10   -12 ]
# 
# Matrix C (Actual DUT) (4x4):
#   [       296        30      -236      -125 ]
#   [       156        30       -96      -135 ]
#   [        16        30        44      -145 ]
#   [      -124        30       184      -155 ]
# 
# Matrix C (Expected)   (4x4):
#   [       296        30      -236      -125 ]
#   [       156        30       -96      -135 ]
#   [        16        30        44      -145 ]
#   [      -124        30       184      -155 ]
# 
# [PASS] Protocol: Long Stall (12 cycles) + Last-Row Stall (8 cycles) | All 4x4 outputs matched Golden Model!
# -------------------------------------------------
# 
# -------------------------------------------------
# TEST: Protocol: Multi-Cycle Start Held (4 cycles) (Matrix Size = 4x4)
# 
# Matrix A (4x4):
#   [   -14   -11    -8    -5 ]
#   [    -9    -6    -3     0 ]
#   [    -4    -1     2     5 ]
#   [     1     4     7    10 ]
# 
# Matrix B (4x4):
#   [   -10    -3     4    11 ]
#   [    -8    -1     6    13 ]
#   [    -6     1     8   -14 ]
#   [    -4     3    10   -12 ]
# 
# Matrix C (Actual DUT) (4x4):
#   [       296        30      -236      -125 ]
#   [       156        30       -96      -135 ]
#   [        16        30        44      -145 ]
#   [      -124        30       184      -155 ]
# 
# Matrix C (Expected)   (4x4):
#   [       296        30      -236      -125 ]
#   [       156        30       -96      -135 ]
#   [        16        30        44      -145 ]
#   [      -124        30       184      -155 ]
# 
# [PASS] Protocol: Multi-Cycle Start Held (4 cycles) | All 4x4 outputs matched Golden Model!
# -------------------------------------------------
# 
# -------------------------------------------------
# TEST: Protocol: Hostile Start While Busy (Matrix Size = 4x4)
# 
# Matrix A (4x4):
#   [   -14   -11    -8    -5 ]
#   [    -9    -6    -3     0 ]
#   [    -4    -1     2     5 ]
#   [     1     4     7    10 ]
# 
# Matrix B (4x4):
#   [   -10    -3     4    11 ]
#   [    -8    -1     6    13 ]
#   [    -6     1     8   -14 ]
#   [    -4     3    10   -12 ]
# 
# Matrix C (Actual DUT) (4x4):
#   [       296        30      -236      -125 ]
#   [       156        30       -96      -135 ]
#   [        16        30        44      -145 ]
#   [      -124        30       184      -155 ]
# 
# Matrix C (Expected)   (4x4):
#   [       296        30      -236      -125 ]
#   [       156        30       -96      -135 ]
#   [        16        30        44      -145 ]
#   [      -124        30       184      -155 ]
# 
# [PASS] Protocol: Hostile Start While Busy | All 4x4 outputs matched Golden Model!
# -------------------------------------------------
# 
# -------------------------------------------------
# TEST: Protocol: Start Asserted on DONE Cycle (Matrix Size = 4x4)
# 
# Matrix A (4x4):
#   [   -14   -11    -8    -5 ]
#   [    -9    -6    -3     0 ]
#   [    -4    -1     2     5 ]
#   [     1     4     7    10 ]
# 
# Matrix B (4x4):
#   [   -10    -3     4    11 ]
#   [    -8    -1     6    13 ]
#   [    -6     1     8   -14 ]
#   [    -4     3    10   -12 ]
# 
# Matrix C (Actual DUT) (4x4):
#   [       296        30      -236      -125 ]
#   [       156        30       -96      -135 ]
#   [        16        30        44      -145 ]
#   [      -124        30       184      -155 ]
# 
# Matrix C (Expected)   (4x4):
#   [       296        30      -236      -125 ]
#   [       156        30       -96      -135 ]
#   [        16        30        44      -145 ]
#   [      -124        30       184      -155 ]
# 
# [PASS] Protocol: Start Asserted on DONE Cycle | All 4x4 outputs matched Golden Model!
# -------------------------------------------------
# 
# [RST_PASS] Reset | rst_n released after 3 cycles
# -------------------------------------------------
# TEST: Protocol: Mid-Compute Reset Recovery (Matrix Size = 4x4)
# 
# Matrix A (4x4):
#   [   -14   -11    -8    -5 ]
#   [    -9    -6    -3     0 ]
#   [    -4    -1     2     5 ]
#   [     1     4     7    10 ]
# 
# Matrix B (4x4):
#   [   -10    -3     4    11 ]
#   [    -8    -1     6    13 ]
#   [    -6     1     8   -14 ]
#   [    -4     3    10   -12 ]
# 
# Matrix C (Actual DUT) (4x4):
#   [       296        30      -236      -125 ]
#   [       156        30       -96      -135 ]
#   [        16        30        44      -145 ]
#   [      -124        30       184      -155 ]
# 
# Matrix C (Expected)   (4x4):
#   [       296        30      -236      -125 ]
#   [       156        30       -96      -135 ]
#   [        16        30        44      -145 ]
#   [      -124        30       184      -155 ]
# 
# [PASS] Protocol: Mid-Compute Reset Recovery | All 4x4 outputs matched Golden Model!
# -------------------------------------------------
# 
# [RST_PASS] Reset | rst_n released after 3 cycles
# -------------------------------------------------
# TEST: Protocol: Mid-Drain Reset Recovery (Matrix Size = 4x4)
# 
# Matrix A (4x4):
#   [   -14   -11    -8    -5 ]
#   [    -9    -6    -3     0 ]
#   [    -4    -1     2     5 ]
#   [     1     4     7    10 ]
# 
# Matrix B (4x4):
#   [   -10    -3     4    11 ]
#   [    -8    -1     6    13 ]
#   [    -6     1     8   -14 ]
#   [    -4     3    10   -12 ]
# 
# Matrix C (Actual DUT) (4x4):
#   [       296        30      -236      -125 ]
#   [       156        30       -96      -135 ]
#   [        16        30        44      -145 ]
#   [      -124        30       184      -155 ]
# 
# Matrix C (Expected)   (4x4):
#   [       296        30      -236      -125 ]
#   [       156        30       -96      -135 ]
#   [        16        30        44      -145 ]
#   [      -124        30       184      -155 ]
# 
# [PASS] Protocol: Mid-Drain Reset Recovery | All 4x4 outputs matched Golden Model!
# -------------------------------------------------
# 
# -------------------------------------------------
# TEST: Random_0 (Matrix Size = 4x4)
# 
# Matrix A (4x4):
#   [    -1   127    18   117 ]
#   [    80     0     0    -1 ]
#   [    -1     1    -1     1 ]
#   [    72     0    38    24 ]
# 
# Matrix B (4x4):
#   [  -104   127   -72    27 ]
#   [   127    -1    26  -128 ]
#   [    -1   113    66   118 ]
#   [   127   127   113   127 ]
# 
# Matrix C (Actual DUT) (4x4):
#   [     31074     16639     17783       700 ]
#   [     -8447     10033     -5873      2033 ]
#   [       359      -114       145      -146 ]
#   [     -4478     16486        36      9476 ]
# 
# Matrix C (Expected)   (4x4):
#   [     31074     16639     17783       700 ]
#   [     -8447     10033     -5873      2033 ]
#   [       359      -114       145      -146 ]
#   [     -4478     16486        36      9476 ]
# 
# [PASS] Random_0 | All 4x4 outputs matched Golden Model!
# -------------------------------------------------
# 
# -------------------------------------------------
# TEST: Random_1 (Matrix Size = 4x4)
# 
# Matrix A (4x4):
#   [    -1     0    74   -56 ]
#   [   127   127   -96     1 ]
#   [    -1   -16    29  -128 ]
#   [    10    45   125   -92 ]
# 
# Matrix B (4x4):
#   [  -128   -41     1  -119 ]
#   [   -12    -1  -128   -33 ]
#   [  -128   -83     0  -117 ]
#   [  -111    71    27    -1 ]
# 
# Matrix C (Actual DUT) (4x4):
#   [     -3128    -10077     -1513     -8483 ]
#   [     -5603      2705    -16102     -8073 ]
#   [     10816    -11438     -1409     -2618 ]
#   [     -7608    -17362     -8234    -17208 ]
# 
# Matrix C (Expected)   (4x4):
#   [     -3128    -10077     -1513     -8483 ]
#   [     -5603      2705    -16102     -8073 ]
#   [     10816    -11438     -1409     -2618 ]
#   [     -7608    -17362     -8234    -17208 ]
# 
# [PASS] Random_1 | All 4x4 outputs matched Golden Model!
# -------------------------------------------------
# 
# -------------------------------------------------
# TEST: Random_2 (Matrix Size = 4x4)
# 
# Matrix A (4x4):
#   [   127     1     0     0 ]
#   [   -72   116     0  -115 ]
#   [    -1    -1  -124  -113 ]
#   [    -1    -1  -128  -128 ]
# 
# Matrix B (4x4):
#   [    -1    -1    45  -128 ]
#   [  -128    -1    -1   127 ]
#   [     0     0   -53     1 ]
#   [   -19    34     0     4 ]
# 
# Matrix C (Actual DUT) (4x4):
#   [      -255      -128      5714    -16129 ]
#   [    -12591     -3954     -3356     23488 ]
#   [      2276     -3840      6528      -575 ]
#   [      2561     -4350      6740      -639 ]
# 
# Matrix C (Expected)   (4x4):
#   [      -255      -128      5714    -16129 ]
#   [    -12591     -3954     -3356     23488 ]
#   [      2276     -3840      6528      -575 ]
#   [      2561     -4350      6740      -639 ]
# 
# [PASS] Random_2 | All 4x4 outputs matched Golden Model!
# -------------------------------------------------
# 
# -------------------------------------------------
# TEST: Random_3 (Matrix Size = 4x4)
# 
# Matrix A (4x4):
#   [    -1    81    27   127 ]
#   [     1   127   127   127 ]
#   [  -102   116   119   127 ]
#   [   -68  -128    18     1 ]
# 
# Matrix B (4x4):
#   [    86   -87     1    82 ]
#   [   127     0     1   121 ]
#   [    31    47  -128   -69 ]
#   [   -60  -128  -128    -1 ]
# 
# Matrix C (Actual DUT) (4x4):
#   [      3418    -14900    -19632      7729 ]
#   [     12532    -10374    -32384      6559 ]
#   [      2029     -1789    -31474     -2666 ]
#   [    -21606      6634     -2628    -22307 ]
# 
# Matrix C (Expected)   (4x4):
#   [      3418    -14900    -19632      7729 ]
#   [     12532    -10374    -32384      6559 ]
#   [      2029     -1789    -31474     -2666 ]
#   [    -21606      6634     -2628    -22307 ]
# 
# [PASS] Random_3 | All 4x4 outputs matched Golden Model!
# -------------------------------------------------
# 
# -------------------------------------------------
# TEST: Random_4 (Matrix Size = 4x4)
# 
# Matrix A (4x4):
#   [   127    66   127     0 ]
#   [     0     1    -1    -1 ]
#   [     0   105  -128   127 ]
#   [    69    -7    -1   -15 ]
# 
# Matrix B (4x4):
#   [    60     1   -42   106 ]
#   [   127   -59     0    57 ]
#   [   -89  -113    38   127 ]
#   [    -1     1  -128    87 ]
# 
# Matrix C (Actual DUT) (4x4):
#   [      4699    -18118      -508     33353 ]
#   [       217        53        90      -157 ]
#   [     24600      8396    -21120       778 ]
#   [      3355       580     -1016      5483 ]
# 
# Matrix C (Expected)   (4x4):
#   [      4699    -18118      -508     33353 ]
#   [       217        53        90      -157 ]
#   [     24600      8396    -21120       778 ]
#   [      3355       580     -1016      5483 ]
# 
# [PASS] Random_4 | All 4x4 outputs matched Golden Model!
# -------------------------------------------------
# 
# [RAND SUMMARY] 5 randomized matrices finished (0 error(s))
# =================================================
# ALL 4x4 SYSTOLIC ARRAY TESTS PASSED! (0 errors)
# =================================================
# ** Note: $finish    : tb_systolic_top.sv(512)
#    Time: 3870 ns  Iteration: 1  Instance: /tb_systolic_top
# 1
# Break in Module tb_systolic_top at tb_systolic_top.sv line 512
```
