// Need to check
// DPI-C compiling
// use transcript for compiling and running instead of GUI Pane
/*
- quit -sim. if any simulation run before or else ignore
- vlog -sv controller_fsm.sv pe.sv skew_buffer.sv systolic_array.sv
systolic_top.sv tb_systolic_top.sv sample_DPI_test.c
- vsim -gui -voptargs="+acc" work.tb_systolic_top
- run -all
*/
#include "svdpi.h"

#ifdef __cplusplus
extern "C" {
#endif

// Golden reference matrix multiplication: C = A * B (row-major N x N)
DPI_DLLESPEC void MatrixMul(const int *A, const int *B, int *C, int N) {
  for (int i = 0; i < N; i++) {
    for (int j = 0; j < N; j++) {
      int sum = 0;
      for (int k = 0; k < N; k++) {
        sum += A[i * N + k] * B[k * N + j];
      }
      C[i * N + j] = sum;
    }
  }
}

#ifdef __cplusplus
}
#endif