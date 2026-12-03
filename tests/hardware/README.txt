Native kernel acceptance test

make native-hello
CUDA_VISIBLE_DEVICES=<GPU-UUID> make test-native-hello \
  PCI_BDF=0000:1a:00.0 EXPECT_PCI_DRIVER=nvidia EVIDENCE_LABEL=original-580

The standalone Rust host uses the installed CUDA Driver API to load an sm_70
native cubin. It allocates256 bytes, poisons them, launches64 threads, waits,
copies the output back and verifies every word against two distinct inputs.
It then frees the memory, unloads the module and destroys the context. It uses
neither the CUDA runtime nor PTX JIT. Compilation needs nvcc supporting sm_70.

The runner records PCI binding before/after, kernel, exact libcuda and workload
hashes, per-run results and strace logs under reports/native-hello-<label>.
It refuses a mismatched expected PCI driver. It does not change driver bindings.
CUDA_VISIBLE_DEVICES is recorded; use the actual target UUID to limit runtime
visibility. Device discovery may still inspect other boards.

An original-driver pass establishes the acceptance workload and baseline only.
The Rust replacement must independently pass the same workload with its own
actual target binding, device interfaces, initialization and submission path.
Remaining original-bound devices or a successful baseline are not replacement
execution evidence. A failed or incomplete run never counts as a pass.

tools/native_hello_ioctl_trace.js optionally instruments this exact spawned
host through REA Frida. It records NVIDIA ioctl headers and up to4096 bytes of
RM allocation/control payload before/after calls, without changing arguments.
These are real user/kernel interface observations, not a trace of kernel MMIO
or proof that each observed command is necessary. Preserve capture truncation,
read errors, cleanup state and original-driver status when interpreting them.

Quadro P2000 Mobile CUDA clock and control tests

CUDA_HOME=/usr/local/cuda
cc -std=c11 -Wall -Wextra -Werror -I"$CUDA_HOME/include" \
  tests/hardware/gp107_cuda_clock.c -lcuda -o /tmp/gp107-clock

With NVIDIA's driver bound, capture the CUDA workload and its replies for the
selected PCI address. Set PCI_BDF to the target's full address from lspci.
The capture requires permission to run bpftrace.

python3 tests/hardware/gp107_cuda_controls.py capture --comm gp107-clock \
  --log nvidia-clock.log nvidia-controls.json -- /tmp/gp107-clock "$PCI_BDF"

Repeat with the Rust driver bound, using its CUDA device-node launcher if
needed, and save the files as rust-clock.log and rust-controls.json.

python3 tests/hardware/gp107_cuda_controls.py compare nvidia-controls.json rust-controls.json
python3 tests/hardware/gp107_cuda_controls.py compare-clocks nvidia-clock.log rust-clock.log

The workload verifies a device-to-host result and measures five active SM
clock intervals. The trace compares the request and reply for CUDA boost,
debugger mask and compute preemption. It measures ioctl compatibility.
Hardware exception delivery and interruption of a running kernel need separate tests.
