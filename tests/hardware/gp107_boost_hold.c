// SPDX-License-Identifier: GPL-2.0
/* Exercise the GP107 stock CUDA boost ABI while keeping one RM client open.
 * The caller can sample readback in response to the flushed phase markers.
 */
#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>

#define ESC(nr, size) _IOC(_IOC_READ | _IOC_WRITE, 'F', (nr), (size))
#define BOOST_CONTROL UINT32_C(0x2080200a)
#define CUDA_ACQUIRE UINT32_C(0x12)
#define CUDA_CLEAR UINT32_C(0x10)
#define DEVICE_HANDLE UINT32_C(0x5c000001)
#define SUBDEVICE_HANDLE UINT32_C(0x5c000002)

struct rm_alloc {
    uint32_t client, parent, object, klass;
    uint64_t params, rights;
    uint32_t size, flags, status, padding;
};
struct rm_control {
    uint32_t client, object, method, flags;
    uint64_t params;
    uint32_t size, status;
};
struct device_params {
    uint32_t device, share, target_client, target_device, flags, padding;
    uint64_t va_size, va_start, va_limit;
    uint32_t va_mode, padding2;
};
struct boost_params {
    uint32_t flags, duration;
};

_Static_assert(sizeof(struct rm_alloc) == 48, "NVOS64 ABI");
_Static_assert(sizeof(struct rm_control) == 32, "NVOS54 ABI");
_Static_assert(sizeof(struct device_params) == 56, "NV0080 allocation ABI");

static bool alloc(int fd, uint32_t client, uint32_t parent, uint32_t *handle,
                  uint32_t klass, void *params, uint32_t size)
{
    struct rm_alloc request = {
        .client = client, .parent = parent, .object = *handle, .klass = klass,
        .params = (uintptr_t)params, .size = size,
    };
    int result = ioctl(fd, ESC(0x2b, sizeof(request)), &request);
    if (result || request.status || request.object == 0) {
        fprintf(stderr, "allocate class %#" PRIx32 " result %d status %#" PRIx32 "\n",
                klass, result, request.status);
        return false;
    }
    *handle = request.object;
    return true;
}

static bool boost(int fd, uint32_t client, uint32_t subdevice, uint32_t flags, uint32_t duration)
{
    struct boost_params params = { .flags = flags, .duration = duration };
    struct rm_control request = {
        .client = client, .object = subdevice, .method = BOOST_CONTROL,
        .params = (uintptr_t)&params, .size = sizeof(params),
    };
    int result = ioctl(fd, ESC(0x2a, sizeof(request)), &request);
    printf("boost flags=%#" PRIx32 " result=%d status=%#" PRIx32 "\n",
           flags, result, request.status);
    return !result && !request.status && params.flags == flags && params.duration == duration;
}

static bool observe(const char *phase)
{
    struct timespec left = { .tv_sec = 2 };
    puts(phase);
    fflush(stdout);
    while (nanosleep(&left, &left)) {
        if (errno != EINTR)
            return false;
    }
    return true;
}

int main(void)
{
    struct device_params device = { .va_mode = 2 };
    uint32_t client = 0, gpu = DEVICE_HANDLE, subdevice = SUBDEVICE_HANDLE, index = 0;
    int fd = open("/dev/nvidiactl", O_RDWR | O_CLOEXEC);
    if (fd < 0) {
        perror("open /dev/nvidiactl");
        return 1;
    }
    int gpu_fd = open("/dev/nvidia0", O_RDWR | O_CLOEXEC);
    if (gpu_fd < 0 || ioctl(gpu_fd, ESC(0xc9, sizeof(fd)), &fd)) {
        perror("register /dev/nvidia0");
        if (gpu_fd >= 0)
            close(gpu_fd);
        close(fd);
        return 1;
    }
    bool initialized = alloc(fd, 0, 0, &client, 0, NULL, 0);
    device.share = client;
    initialized = initialized &&
                       alloc(fd, client, client, &gpu, 0x80, &device, sizeof(device)) &&
                       alloc(fd, client, gpu, &subdevice, 0x2080, &index, sizeof(index));
    if (!initialized || !observe("before")) {
        close(gpu_fd);
        close(fd);
        return 1;
    }
    bool acquired = boost(fd, client, subdevice, CUDA_ACQUIRE, UINT32_MAX);
    bool held = acquired && observe("held");
    bool cleared = boost(fd, client, subdevice, CUDA_CLEAR, 0);
    bool restored = cleared && observe("after");
    close(gpu_fd);
    close(fd);
    if (!held || !restored)
        return 1;
    puts("GP107 boost lifecycle passed");
    return 0;
}
