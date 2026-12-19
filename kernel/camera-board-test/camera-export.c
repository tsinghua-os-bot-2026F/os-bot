#define _GNU_SOURCE

#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/klog.h>
#include <sys/mount.h>
#include <sys/reboot.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

enum { READ_ALL = 3, SIZE_BUFFER = 10, MAX_LOG = 1024 * 1024 };

static int snapshot(void)
{
    int capacity = klogctl(SIZE_BUFFER, NULL, 0);
    if (capacity <= 0 || capacity > MAX_LOG) {
        fprintf(stderr, "Invalid kernel log capacity: %d\n", capacity);
        return 1;
    }
    char *log = malloc(capacity);
    if (!log) {
        perror("malloc kernel log");
        return 1;
    }
    int length = klogctl(READ_ALL, log, capacity);
    if (length < 0) {
        perror("read kernel log");
        free(log);
        return 1;
    }
    // Remove the console's ANSI color sequences from the Windows text file.
    for (int index = 0; index < length; ++index) {
        if (log[index] == '\033' && index + 1 < length && log[index + 1] == '[') {
            ++index;
            while (index + 1 < length && log[index] != 'm') {
                ++index;
            }
        } else {
            putchar((unsigned char)log[index]);
        }
    }
    free(log);
    return length == 0 || fflush(stdout) != 0 || ferror(stdout);
}

static int put_file(const char *source, const char *destination, int require_data)
{
    FILE *in = fopen(source, "rb");
    if (!in) {
        perror(source);
        return 1;
    }
    int fd = open(destination, O_WRONLY | O_CREAT | O_EXCL, 0644);
    if (fd < 0) {
        perror(destination);
        fclose(in);
        return 1;
    }
    char buffer[8192];
    int status = 0;
    int empty = 1;
    size_t count;
    while ((count = fread(buffer, 1, sizeof(buffer), in)) > 0) {
        empty = 0;
        size_t offset = 0;
        while (offset < count) {
            ssize_t written = write(fd, buffer + offset, count - offset);
            if (written < 0 && errno == EINTR) {
                continue;
            }
            if (written <= 0) {
                perror(destination);
                status = 1;
                break;
            }
            offset += (size_t)written;
        }
        if (status != 0) {
            break;
        }
    }
    if (require_data && empty) {
        fprintf(stderr, "No data in %s\n", source);
        status = 1;
    }
    if (ferror(in)) {
        perror(source);
        status = 1;
    }
    if (fsync(fd) != 0) {
        perror(destination);
        status = 1;
    }
    if (close(fd) != 0) {
        perror(destination);
        status = 1;
    }
    fclose(in);
    return status;
}

static int run_bench(int limit, char **command)
{
    struct timespec now;
    if (clock_gettime(CLOCK_MONOTONIC, &now) != 0) {
        perror("benchmark clock");
        return 1;
    }
    const time_t deadline = now.tv_sec + limit + 1;
    pid_t child = fork();
    if (child < 0) {
        perror("fork benchmark");
        return 1;
    }
    if (child == 0) {
        execv(command[0], command);
        perror(command[0]);
        _exit(127);
    }

    int timed_out = 0;
    int forced = 0;
    for (;;) {
        int status;
        pid_t waited = waitpid(child, &status, WNOHANG);
        if (waited == child) {
            if (timed_out) {
                return 124;
            }
            return WIFEXITED(status) ? WEXITSTATUS(status) : 128 + WTERMSIG(status);
        }
        if (waited < 0 && errno != EINTR) {
            perror("wait for benchmark");
            return 1;
        }
        if (clock_gettime(CLOCK_MONOTONIC, &now) != 0) {
            perror("benchmark clock");
            kill(child, SIGKILL);
            return 1;
        }
        if (!timed_out && now.tv_sec >= deadline) {
            fprintf(stderr, "Capture deadline reached; stopping benchmark.\n");
            kill(child, SIGTERM);
            timed_out = 1;
        }
        if (!forced && now.tv_sec >= deadline + 10) {
            kill(child, SIGKILL);
            forced = 1;
        }
        if (now.tv_sec >= deadline + 12) {
            return 124;
        }
        nanosleep(&(struct timespec){.tv_nsec = 250 * 1000 * 1000}, NULL);
    }
}

int main(int argc, char **argv)
{
    if (argc == 2 && strcmp(argv[1], "snapshot") == 0) {
        return snapshot();
    }
    if (argc == 4 && (!strcmp(argv[1], "put") || !strcmp(argv[1], "put-nonempty"))) {
        return put_file(argv[2], argv[3], !strcmp(argv[1], "put-nonempty"));
    }
    if (argc >= 4 && strcmp(argv[1], "run") == 0) {
        char *end;
        long limit = strtol(argv[2], &end, 10);
        // A 600s camera soak is followed by TPU and UART checks.
        if (*end == '\0' && limit >= 1 && limit <= 900) {
            return run_bench((int)limit, &argv[3]);
        }
    }
    if (argc == 3 && strcmp(argv[1], "unmount") == 0) {
        sync();
        if (umount(argv[2]) == 0) {
            return 0;
        }
        perror(argv[2]);
        return 1;
    }
    if (argc == 2 && strcmp(argv[1], "poweroff") == 0) {
        sync();
        reboot(RB_POWER_OFF);
        perror("poweroff");
        return 1;
    }
    fprintf(stderr,
            "Usage: %s snapshot | put[-nonempty] SOURCE DEST | run SECONDS PROGRAM [ARGS] | unmount PATH | poweroff\n",
            argv[0]);
    return 2;
}
