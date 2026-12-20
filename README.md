# INT8 MAC Systolic Array with DPI-C Golden Reference Verification

A parameterized **INT8 Matrix Multiplication Systolic Array** designed in SystemVerilog RTL and verified using a self-checking SystemVerilog testbench integrated with a **C-based Golden Reference Model via DPI-C**.

---

## 📌 Project Overview

This project implements a hardware accelerator core that computes matrix multiplication:

$$C = A \times B$$

- **Input Precision:** Signed 8-bit integers (`INT8`, range `[-128, +127]`)
- **Accumulator / Output Precision:** Signed 32-bit integers (`INT32`) to prevent intermediate overflow
- **Parameterizable Size:** Supports arbitrary square matrix dimensions (`N × N`), verified for `N = 4` and scalable to `N = 8`
- **Verification Methodology:** Hybrid SystemVerilog + C verification using **DPI-C (`import "DPI-C"`)** where the C model computes the golden expected matrix independently of the RTL testbench

---

## 🏗️ Project Structure

```text
Systolic_Array/
├── controller_fsm.sv       # Control FSM managing IDLE, COMPUTE, DRAIN, and DONE states
├── pe.sv                   # Processing Element (INT8 signed MAC unit)
├── skew_buffer.sv          # Input skewing logic for diagonal systolic data alignment
├── systolic_array.sv       # 2D N x N grid of interconnected PEs
├── systolic_top.sv         # Top-level wrapper integrating FSM, skew buffer, and array
├── tb_systolic_top.sv      # Self-checking SystemVerilog testbench with DPI-C import
├── sample_DPI_test.c       # C Golden Reference Model (MatrixMul via DPI-C)
└── README.md               # Project documentation
```

---

## ⚙️ Architecture & Interface

### Top-Level Parameters (`systolic_top`)
| Parameter | Default | Description |
| :--- | :---: | :--- |
| `N` | `4` | Matrix dimension (`N × N` systolic array; can be set to `8`) |
| `DATA_W` | `8` | Input element bit-width (signed `INT8`) |
| `ACC_W` | `32` | Accumulator/output element bit-width (signed `INT32`) |

### Top-Level Ports
| Signal | Direction | Width | Description |
| :--- | :---: | :---: | :--- |
| `clk` | Input | 1 | System clock (100 MHz in testbench) |
| `rst_n` | Input | 1 | Active-low synchronous/asynchronous reset |
| `start` | Input | 1 | 1-cycle pulse to initiate matrix computation |
| `out_ready` | Input | 1 | Downstream ready signal (supports drain backpressure) |
| `a_in [N]` | Input | `N × DATA_W` | Column-wise streaming input for Matrix A |
| `b_in [N]` | Input | `N × DATA_W` | Row-wise streaming input for Matrix B |
| `in_ready` | Output | 1 | High when ready to accept input columns/rows |
| `valid_out` | Output | 1 | High when a computed output row is valid on `c_row_out` |
| `busy` | Output | 1 | High during active compute/drain operations |
| `done` | Output | 1 | 1-cycle pulse asserted after all `N` rows are drained |
| `c_row_out [N]` | Output | `N × ACC_W` | Output matrix row streamed out during drain |

---

## 🔄 Verification Flow & DPI-C Integration

Rather than computing golden expected results in SystemVerilog, the testbench delegates all reference math to C through **DPI-C**:

1. **Testbench Stimulus (`tb_systolic_top.sv`):** Generates signed `INT8` input matrices `A` and `B` and converts them to 2-state `int` arrays (`a_dpi`, `b_dpi`) for clean C compatibility.
2. **DPI-C Call:** Invokes `MatrixMul(a_dpi, b_dpi, c_dpi, N)` imported via `import "DPI-C"`.
3. **C Golden Model (`sample_DPI_test.c`):** Receives contiguous row-major pointers (`const int *A`, `const int *B`, `int *C`) and computes $C = A \times B$ for any dimension `mat_size`.
4. **DUT Execution:** Drives column `k` of `A` and row `k` of `B` into `systolic_top` for `N` cycles, appends deliberate garbage inputs afterward to verify zero-gating, and captures `N` rows from `c_row_out` with optional random `out_ready` backpressure.
5. **Scoreboard Check:** Compares the hardware output matrix (`act_c`) element-by-element against the C-generated golden matrix (`exp_c`), checks the `done` pulse, and prints formatted 2D matrices on pass.

### Included Directed & Random Tests
| Test | Description | Backpressure |
| :--- | :--- | :---: |
| **Test 1** | Identity Matrix ($A \times I = A$) | Disabled |
| **Test 2** | Signed Random `INT8` Matrix | Enabled (random `out_ready` stalls) |
| **Test 3** | Back-to-Back Extreme `INT8` Corner Cases (`-128` and `+127`, no reset between runs) | Disabled |

### DPI-C Interface Signature

**SystemVerilog (`tb_systolic_top.sv`):**
```systemverilog
import "DPI-C" function void MatrixMul(
    input  int A [N][N],
    input  int B [N][N],
    output int C [N][N],
    input  int mat_size
);
```

**C (`sample_DPI_test.c`):**
```c
#include "svdpi.h"

DPI_DLLESPEC void MatrixMul(
    const int *A,
    const int *B,
    int *C,
    int mat_size
) {
    for (int r = 0; r < mat_size; r++) {
        for (int col = 0; col < mat_size; col++) {
            int sum = 0;
            for (int k = 0; k < mat_size; k++) {
                sum += A[r * mat_size + k] * B[k * mat_size + col];
            }
            C[r * mat_size + col] = sum;
        }
    }
}
```

---

## 🚀 How to Build & Run (QuestaSim)

Run the following commands in the **QuestaSim Transcript** from the project directory (`A:/quest_work/Systolic_Array`):

```tcl
# 1. Close any active simulation
quit -sim

# 2. Compile all SystemVerilog files and the C golden model together
vlog -sv controller_fsm.sv pe.sv skew_buffer.sv systolic_array.sv systolic_top.sv tb_systolic_top.sv sample_DPI_test.c

# 3. Launch simulation
vsim -gui -voptargs="+acc" work.tb_systolic_top

# 4. Run all tests
run -all
```

### Troubleshooting `vsim-3770` (DPI Function Not Found)
- Ensure all DPI-C functions in C are declared with **`DPI_DLLESPEC`** on Windows and are **not** marked `static`.
- Compile the `.c` file directly with **`vlog`** alongside the `.sv` files rather than through the GUI Project pane.
- If QuestaSim loads a stale optimized snapshot (`vsim-8009`), unload the simulation (`quit -sim`), recompile both `.sv` and `.c` files, or run `vsim` with `-novopt`.
- If `vdel -lib work -all` fails with `Error 31` (file lock), close QuestaSim completely, delete the `work` folder in File Explorer, reopen QuestaSim, and recreate `vlib work`.

---

## ✅ Expected Output

When all tests pass, the Transcript prints the formatted input matrices (`A`, `B`), actual DUT output (`act_c`), expected C golden output (`exp_c`), and final summary:

```text
-------------------------------------------------
TEST: Test 1: Identity Matrix (Matrix Size = 4x4)
...
[PASS] Test 1: Identity Matrix | All 4x4 outputs matched Golden Model!
-------------------------------------------------
...
=================================================
ALL 4x4 SYSTOLIC ARRAY TESTS PASSED! (0 errors)
=================================================
```

---

## 🔮 Future Enhancements

- **Scalability Regression:** Change `localparam int N = 8;` in `tb_systolic_top.sv` and re-run to verify `8 × 8` operation.
- **SystemVerilog Assertions (SVA):** Verify `c_row_out` stability during `valid_out && !out_ready`, single-cycle `done` pulse behavior, and clean reset recovery.
- **Functional Coverage:** Add `covergroup` metrics for `INT8` corner values (`-128`, `0`, `+127`), drain backpressure stalls, and back-to-back transactions.
- **External Test Vectors:** Use C file I/O (`fopen`/`fscanf`) to load quantized `INT8` matrices generated from Python/NumPy.
- **UVM Testbench:** Migrate the stimulus, driver, monitor, and DPI-C scoreboard into a full UVM verification environment.
