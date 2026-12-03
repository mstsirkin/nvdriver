#include <cuda.h>
#include <inttypes.h>
#include <stdint.h>
#include <stdio.h>

#define CHECK(operation) do { \
    CUresult status = (operation); \
    if (status != CUDA_SUCCESS) { \
        const char *name = NULL; \
        cuGetErrorName(status, &name); \
        fprintf(stderr, "%s failed with %s (%d)\n", #operation, \
                name ? name : "unknown status", status); \
        return 1; \
    } \
} while (0)

/* GP107 SM cycle counts against the GPU-wide nanosecond timer.
 * The independent iteration limit bounds the kernel if the timer stalls. */
static const char program[] =
    ".version 6.0\n"
    ".target sm_61\n"
    ".address_size 64\n"
    ".visible .entry measure_clock(.param .u64 destination) {\n"
    "  .reg .u64 addr, time_start, cycles_start, elapsed, cycles, answer;\n"
    "  .reg .u32 remaining;\n"
    "  .reg .pred done;\n"
    "  ld.param.u64 addr, [destination];\n"
    "  mov.u32 remaining, 1048576;\n"
    "  mov.u64 time_start, %globaltimer;\n"
    "  mov.u64 cycles_start, %clock64;\n"
    "sample:\n"
    "  mov.u64 elapsed, %globaltimer;\n"
    "  sub.u64 elapsed, elapsed, time_start;\n"
    "  setp.ge.u64 done, elapsed, 4000000;\n"
    "  @done bra finish;\n"
    "  sub.u32 remaining, remaining, 1;\n"
    "  setp.eq.u32 done, remaining, 0;\n"
    "  @!done bra sample;\n"
    "finish:\n"
    "  mov.u64 cycles, %clock64;\n"
    "  sub.u64 cycles, cycles, cycles_start;\n"
    "  mov.u64 answer, 42;\n"
    "  st.global.u64 [addr], cycles;\n"
    "  st.global.u64 [addr+8], elapsed;\n"
    "  st.global.u64 [addr+16], answer;\n"
    "  ret;\n"
    "}\n";

int main(int argc, char **argv)
{
    CUdevice device;
    CUcontext context;
    CUmodule module;
    CUfunction function;
    CUdeviceptr destination;
    int major, minor;
    char address[32];
    char device_path[80];
    unsigned int pci_device;
    FILE *device_id;
    uint64_t sample[3];

    if (argc != 2) {
        fprintf(stderr, "Usage: %s PCI_BUS_ID\n", argv[0]);
        return 1;
    }
    CHECK(cuInit(0));
    CHECK(cuDeviceGetByPCIBusId(&device, argv[1]));
    CHECK(cuDeviceGetPCIBusId(address, sizeof(address), device));
    snprintf(device_path, sizeof(device_path), "/sys/bus/pci/devices/%s/device", address);
    device_id = fopen(device_path, "r");
    if (!device_id) {
        perror(device_path);
        return 1;
    }
    int fields = fscanf(device_id, "%x", &pci_device);
    fclose(device_id);
    if (fields != 1 || pci_device != 0x1cba) {
        fprintf(stderr, "Expected a Quadro P2000 Mobile at %s\n", address);
        return 1;
    }
    CHECK(cuDeviceGetAttribute(&major, CU_DEVICE_ATTRIBUTE_COMPUTE_CAPABILITY_MAJOR, device));
    CHECK(cuDeviceGetAttribute(&minor, CU_DEVICE_ATTRIBUTE_COMPUTE_CAPABILITY_MINOR, device));
    if (major != 6 || minor != 1) {
        fprintf(stderr, "Expected an sm_61 GPU at %s, found sm_%d%d\n", address, major, minor);
        return 1;
    }
    printf("CUDA device at %s\n", address);
    CHECK(cuDevicePrimaryCtxRetain(&context, device));
    CHECK(cuCtxSetCurrent(context));
    CHECK(cuModuleLoadData(&module, program));
    CHECK(cuModuleGetFunction(&function, module, "measure_clock"));
    CHECK(cuMemAlloc(&destination, sizeof(sample)));
    void *args[] = { &destination };

    for (unsigned int index = 0; index < 5; index++) {
        CHECK(cuMemsetD8(destination, 0, sizeof(sample)));
        CHECK(cuLaunchKernel(function, 1, 1, 1, 1, 1, 1, 0, NULL, args, NULL));
        CHECK(cuCtxSynchronize());
        CHECK(cuMemcpyDtoH(sample, destination, sizeof(sample)));
        if (!sample[0] || sample[1] < UINT64_C(4000000) || sample[2] != 42) {
            fprintf(stderr, "Invalid GPU clock sample %" PRIu64 " cycles in %" PRIu64
                    " ns with result %" PRIu64 "\n", sample[0], sample[1], sample[2]);
            return 1;
        }
        printf("GPU clock sample %u cycles=%" PRIu64 " ns=%" PRIu64 " MHz=%.3f\n",
               index + 1, sample[0], sample[1], (double)sample[0] * 1000 / (double)sample[1]);
    }

    CHECK(cuMemFree(destination));
    CHECK(cuModuleUnload(module));
    CHECK(cuCtxSetCurrent(NULL));
    CHECK(cuDevicePrimaryCtxRelease(device));
    puts("GPU returned 42 (expected 42)");
    return 0;
}
