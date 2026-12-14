#define _POSIX_C_SOURCE 200809L

#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>

enum {
    CAMERA_INIT = 1,
    CAMERA_GET_INFO = 2,
    CAMERA_GET_YUV_FRAME = 4,
    FRAME_CAPACITY = 1024 * 1024,
    MAX_ATTEMPTS = 100000,
};

struct camera_info {
    uint16_t width;
    uint16_t height;
    uint8_t format;
    uint8_t connected;
};

struct sample {
    uint64_t latency_ns;
    int returned;
    int error;
};

_Static_assert(sizeof(struct camera_info) == 6, "Unexpected Starry camera ABI");

static volatile sig_atomic_t stop_requested;

static void report_diag(int fd, const char *stage)
{
    struct camera_diag {
        uint64_t frames_ok, sum_uvc_us, sum_jpu_us, sum_copy_us;
        uint32_t last_uvc_us, last_jpu_us, last_copy_us;
        uint32_t invalid_frames, uvc_recoveries, jpu_resets;
        uint16_t last_wait_uframes, ctrl_flags;
        uint32_t cur_exposure_100us;
    } diag = {0};
    _Static_assert(sizeof(diag) == 64, "Unexpected camera diagnostic ABI");
    if (ioctl(fd, 7, &diag) < 0) {
        fprintf(stderr, "%s: camera diag unavailable: %s\n", stage, strerror(errno));
        return;
    }
    fprintf(stderr, "%s: frames_ok=%" PRIu64 " invalid=%" PRIu32
            " uvc_recoveries=%" PRIu32 " jpu_resets=%" PRIu32 "\n",
            stage, diag.frames_ok, diag.invalid_frames, diag.uvc_recoveries, diag.jpu_resets);
}

static void request_stop(int signal_number)
{
    (void)signal_number;
    stop_requested = 1;
}

static int parse_count(const char *argument, unsigned long *count)
{
    char *end;
    errno = 0;
    *count = strtoul(argument, &end, 10);
    return errno == 0 && end != argument && *end == '\0' && *count <= MAX_ATTEMPTS;
}

static uint64_t monotonic_ns(void)
{
    struct timespec now;
    if (clock_gettime(CLOCK_MONOTONIC, &now) != 0) {
        perror("clock_gettime");
        exit(1);
    }
    return (uint64_t)now.tv_sec * UINT64_C(1000000000) + (uint64_t)now.tv_nsec;
}

int main(int argc, char **argv)
{
    unsigned long frames = 1024;
    unsigned long warmup = 256;
    if (argc > 4 || (argc > 1 && !parse_count(argv[1], &frames))
        || (argc > 2 && !parse_count(argv[2], &warmup)) || frames == 0) {
        fprintf(stderr, "Usage: %s [attempts=1024] [warmup=256] [camera=/dev/cvi-usb-camera0]\n",
                argv[0]);
        return 2;
    }
    const char *camera = argc > 3 ? argv[3] : "/dev/cvi-usb-camera0";
    const struct sigaction stop = {.sa_handler = request_stop};
    if (sigaction(SIGTERM, &stop, NULL) != 0) {
        perror("sigaction");
        return 1;
    }
    int fd = open(camera, O_RDWR);
    if (fd < 0) {
        perror(camera);
        return 1;
    }
    struct camera_info info = {0};
    if (ioctl(fd, CAMERA_INIT, 0UL) < 0 || ioctl(fd, CAMERA_GET_INFO, &info) < 0) {
        perror("Camera initialization");
        close(fd);
        return 1;
    }
    const size_t expected = (size_t)info.width * info.height * 2;
    if (!info.connected || expected == 0 || expected > FRAME_CAPACITY) {
        fprintf(stderr, "Invalid camera info: %ux%u, format=%u, connected=%u\n",
                (unsigned)info.width, (unsigned)info.height,
                (unsigned)info.format, (unsigned)info.connected);
        close(fd);
        return 1;
    }
    fprintf(stderr, "camera=%s size=%ux%u expected_i422=%zu warmup=%lu attempts=%lu\n",
            camera, (unsigned)info.width, (unsigned)info.height, expected, warmup, frames);

    // The legacy ioctl takes a pointer without a length. The output DMA pool in
    // the race kernel is 1 MiB, so reserve the full pool size even if I422 is smaller.
    unsigned char *frame = malloc(FRAME_CAPACITY);
    struct sample *samples = calloc(frames, sizeof(*samples));
    if (!frame || !samples) {
        perror("Frame benchmark allocation");
        free(samples);
        free(frame);
        close(fd);
        return 1;
    }
    // Touch each page before measuring so the first copy need not fault it in.
    volatile unsigned char *pages = frame;
    for (size_t index = 0; index < FRAME_CAPACITY; index += 4096) {
        pages[index] = 0;
    }

    unsigned long warmup_errors = 0;
    unsigned long warmed_up = 0;
    unsigned long successful = 0;
    unsigned long sampled = 0;
    const int diagnostics = getenv("CVI_CAMERA_DIAG") != NULL;
    if (diagnostics) report_diag(fd, "before");
    for (unsigned long attempt = 0; attempt < warmup + frames && !stop_requested; ++attempt) {
        uint64_t start = monotonic_ns();
        int returned = ioctl(fd, CAMERA_GET_YUV_FRAME, frame);
        int error = returned < 0 ? errno : 0;
        uint64_t elapsed = monotonic_ns() - start;
        if (returned > 0 && (size_t)returned < expected) {
            error = EMSGSIZE;
        }
        if (attempt < warmup) {
            warmup_errors += error != 0;
            ++warmed_up;
        } else {
            samples[sampled++] = (struct sample){elapsed, returned, error};
            successful += error == 0;
        }
    }

    // Export after sampling, without disk or console writes on the timed path.
    if (diagnostics) report_diag(fd, "after");
    puts("attempt,latency_ns,returned,errno");
    for (unsigned long index = 0; index < sampled; ++index) {
        const struct sample *sample = &samples[index];
        printf("%lu,%" PRIu64 ",%d,%d\n", index + 1, sample->latency_ns,
               sample->returned, sample->error);
    }
    fprintf(stderr, "success=%lu/%lu warmup_errors=%lu/%lu\n",
            successful, sampled, warmup_errors, warmed_up);
    int output_error = fflush(stdout);
    free(samples);
    free(frame);
    close(fd);
    if (stop_requested && output_error == 0) {
        return 3;
    }
    return successful == 0 || output_error != 0 ? 1 : 0;
}
