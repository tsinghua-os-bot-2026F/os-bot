// Runs only in the QEMU scratch image. No devices or physical actuator calls.
#define _POSIX_C_SOURCE 200809L
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

static volatile sig_atomic_t stopping;
static void stop(int sig) { stopping = sig; }

static int save(const char *path, const char *payload) {
    if (!path) return 1;
    FILE *out = fopen(path, "w");
    if (!out) return 1;
    return fputs(payload, out) < 0 || fclose(out);
}

int main(int argc, char **argv) {
    if (argc < 3) return 2;
    if (!strcmp(argv[1], "hunt")) {
        struct sigaction sa = {.sa_handler = stop};
        sigemptyset(&sa.sa_mask);
        if (sigaction(SIGTERM, &sa, NULL)) return 3;
        const char *trace = getenv("AKARS_TRACE");
        if (!trace) {
            // Automatic card: exercise the unmodified boot hook and service.
            if (argc != 9 || strcmp(argv[2], "/root/active.cvimodel") ||
                strcmp(argv[3], "--config") || strcmp(argv[4], "/root/akars.toml") ||
                strcmp(argv[5], "--motor") || strcmp(argv[6], "/dev/ttyS1") ||
                strcmp(argv[7], "--arm") || strcmp(argv[8], "/dev/ttyS2") ||
                getenv("AKARS_NO_BUCKET")) return 6;
            trace = "/tmp/auto-hunt.trace";
        }
        if (save(trace, "ready\n")) return 4;
        while (!stopping) sleep(1);
        return save(trace, "stopped\n");
    }
    if (!strcmp(argv[1], "selfcheck")) {
        if (strcmp(argv[2], "/root/yolov8n_tennis_v4.cvimodel") ||
            (argc != 5 && argc != 7) || strcmp(argv[3], "--frames") ||
            strcmp(argv[4], argc == 5 ? "60" : "200")) return 5;
        if (argc == 7) {
            if (strcmp(argv[5], "--soak-secs")) return 6;
            printf("fixture_seconds=%s\n", argv[6]);
        }
        puts("[config] loaded /root/akars.toml\n"
             "[selfcheck] [OK] camera /dev/cvi-usb-camera0: 640x360 format=0 connected=true\n"
             "[selfcheck] camera latency: attempts=60 failed=0 first_us=60200 max_us=60400 over_250ms=0 ge_1s=0 early_p95_us=60300 late_p95_us=60400\n"
             "[selfcheck] camera kernel diag: uvc_avg=60ms invalid=0 recov=0 jpu_reset=0 flags=0x0\n"
             "[selfcheck] [OK] TPU (60 runs): synthetic\n"
             "[selfcheck] [OK] motor /dev/ttyS1 CMD_INIT acknowledged\n"
             "[selfcheck] [OK] arm /dev/ttyS2 PRAD servo2 pulse=1500\n"
             "[selfcheck] RESULT: ALL CORE CHECKS PASSED");
        return 0;
    }
    if (!strcmp(argv[1], "capture") && argc == 8 && !strcmp(argv[3], "--bucket") &&
        !strcmp(argv[4], "--burst") && !strcmp(argv[5], "3")) {
        char name[256];
        for (int i = 0; i < 3; ++i) {
            snprintf(name, sizeof(name), "%.*s_%04d.jpg", (int)strlen(argv[2]) - 4, argv[2], i);
            if (save(name, "fixture-image\n")) return 7;
        }
        puts("[capture] burst complete: saved 3/3 frame(s)");
        return 0;
    }
    if (!strcmp(argv[1], "detect") && argc == 6 && !strcmp(argv[4], "--out")) {
        puts("[detect] synthetic");
        return save(argv[5], "fixture-annotated\n");
    }
    return 9;
}
