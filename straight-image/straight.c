// Minimal AKA-00 straight-line chassis test.
//
// Boot flow: /usr/bin/starry-run-case-tests -> /etc/init.d/starry-pinmux
// (routes UART1 to /dev/ttyS1) -> /etc/init.d/starry-akars -> this program.
// Both wheels receive exactly the same PWM; there is no vision, arm, TPU or
// closed-loop correction. The car starts moving as soon as the service starts.
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <unistd.h>

#define MOTOR_DEV "/dev/ttyS1"
#define SPEED 30          // 1..100, same value for both wheels
#define SPEED_SCALE 65    // matches /root/akars.toml on this card
#define MIN_SPEED 20      // dead-zone mapping lower bound
#define PPR 4680          // encoder pulses per revolution, sent in CMD_CONFIG
#define PWM_FREQ 20000    // PWM frequency, sent in CMD_CONFIG
#define KEEPALIVE_MS 100  // resend the same target every 100 ms

static volatile sig_atomic_t stop_requested;

static void stop_handler(int sig) {
    (void)sig;
    stop_requested = 1;
}

static uint8_t checksum(uint8_t cmd, uint8_t len, const uint8_t *payload) {
    uint8_t sum = cmd ^ len;
    for (uint8_t i = 0; i < len; i++) {
        sum ^= payload[i];
    }
    return sum;
}

static int write_all(int fd, const uint8_t *data, size_t len) {
    while (len > 0) {
        ssize_t written = write(fd, data, len);
        if (written < 0) {
            if (errno == EINTR) {
                continue;
            }
            return -1;
        }
        data += written;
        len -= (size_t)written;
    }
    return 0;
}

static int send_frame(int fd, uint8_t cmd, const uint8_t *payload, uint8_t len) {
    uint8_t frame[5 + 255];
    frame[0] = 0xAA;
    frame[1] = 0x55;
    frame[2] = cmd;
    frame[3] = len;
    if (len > 0) {
        memcpy(frame + 4, payload, len);
    }
    frame[4 + len] = checksum(cmd, len, payload);
    return write_all(fd, frame, (size_t)len + 5);
}

static int send_paired_command(int fd, uint8_t cmd) {
    uint8_t packet[12];
    for (uint8_t id = 0; id < 2; id++) {
        uint8_t payload[1] = {id};
        uint8_t *frame = packet + id * 6;
        frame[0] = 0xAA;
        frame[1] = 0x55;
        frame[2] = cmd;
        frame[3] = 1;
        frame[4] = id;
        frame[5] = checksum(cmd, 1, payload);
    }
    return write_all(fd, packet, sizeof(packet));
}

static int wait_for_ack(int fd, int timeout_ms) {
    struct pollfd pfd = {.fd = fd, .events = POLLIN};
    int ready = poll(&pfd, 1, timeout_ms);
    if (ready <= 0) {
        return -1;
    }
    uint8_t reply[64];
    ssize_t count = read(fd, reply, sizeof(reply));
    if (count <= 0) {
        return -1;
    }
    for (ssize_t i = 0; i + 2 < count; i++) {
        if (reply[i] == 0xAA && reply[i + 1] == 0x55 && reply[i + 2] == 0x80) {
            return 0;
        }
    }
    return -1;
}

static int open_motor(void) {
    int fd = open(MOTOR_DEV, O_RDWR | O_NOCTTY | O_CLOEXEC);
    if (fd < 0) {
        perror("open " MOTOR_DEV);
        return -1;
    }
    struct termios tty;
    if (tcgetattr(fd, &tty) < 0) {
        perror("tcgetattr");
        close(fd);
        return -1;
    }
    cfsetispeed(&tty, B115200);
    cfsetospeed(&tty, B115200);
    tty.c_cflag &= ~(PARENB | PARODD | CSTOPB | CSIZE | CRTSCTS);
    tty.c_cflag |= CS8 | CLOCAL | CREAD;
    tty.c_iflag &= ~(IXON | IXOFF | IXANY | IGNBRK | BRKINT | PARMRK |
                     ISTRIP | INLCR | IGNCR | ICRNL);
    tty.c_oflag &= ~OPOST;
    tty.c_lflag = 0;
    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 0;
    if (tcsetattr(fd, TCSANOW, &tty) < 0) {
        perror("tcsetattr");
        close(fd);
        return -1;
    }
    // Older StarryOS images do not implement TCFLSH; it is only a clean start.
    tcflush(fd, TCIOFLUSH);
    return fd;
}

static int map_deadzone(int value, int min_speed) {
    if (value == 0) {
        return 0;
    }
    int sign = value > 0 ? 1 : -1;
    int magnitude = value < 0 ? -value : value;
    if (magnitude > 100) {
        magnitude = 100;
    }
    int mapped = min_speed + (magnitude - 1) * (100 - min_speed) / 99;
    if (mapped > 100) {
        mapped = 100;
    }
    return sign * mapped;
}

static int16_t to_pwm(int speed, int scale) {
    if (speed < -100) {
        speed = -100;
    }
    if (speed > 100) {
        speed = 100;
    }
    return (int16_t)(speed * scale / 100);
}

static int set_both_wheels(int fd, int16_t pwm) {
    uint8_t packet[16];
    for (uint8_t id = 0; id < 2; id++) {
        uint8_t payload[3] = {id, (uint8_t)(pwm >> 8), (uint8_t)pwm};
        uint8_t *frame = packet + id * 8;
        frame[0] = 0xAA;
        frame[1] = 0x55;
        frame[2] = 0x10;
        frame[3] = 3;
        frame[4] = payload[0];
        frame[5] = payload[1];
        frame[6] = payload[2];
        frame[7] = checksum(0x10, 3, payload);
    }
    return write_all(fd, packet, sizeof(packet));
}

int main(int argc, char **argv) {
    signal(SIGINT, stop_handler);
    signal(SIGTERM, stop_handler);

    int speed = SPEED;
    if (argc > 1) {
        int requested = atoi(argv[1]);
        if (requested > 0 && requested <= 100) {
            speed = requested;
        }
    }

    int fd = open_motor();
    if (fd < 0) {
        return 1;
    }
    usleep(100000);  // same UART settle time as akars
    tcflush(fd, TCIOFLUSH);

    int initialized = 0;
    for (int attempt = 0; attempt < 3; attempt++) {
        if (send_frame(fd, 0x01, NULL, 0) < 0) {
            perror("CMD_INIT");
            close(fd);
            return 1;
        }
        if (wait_for_ack(fd, 500) == 0) {
            initialized = 1;
            break;
        }
        usleep(100000);
    }
    if (!initialized) {
        fprintf(stderr, "[straight] CMD_INIT got no ACK; not driving\n");
        close(fd);
        return 2;
    }

    uint8_t config[4] = {(uint8_t)(PPR >> 8), (uint8_t)PPR,
                         (uint8_t)(PWM_FREQ >> 8), (uint8_t)PWM_FREQ};
    if (send_frame(fd, 0x02, config, sizeof(config)) < 0) {
        perror("CMD_CONFIG");
        close(fd);
        return 1;
    }
    wait_for_ack(fd, 500);

    int16_t pwm = to_pwm(map_deadzone(speed, MIN_SPEED), SPEED_SCALE);
    fprintf(stderr, "[straight] speed=%d scale=%d pwm_left=%d pwm_right=%d\n",
            speed, SPEED_SCALE, pwm, pwm);

    while (!stop_requested) {
        if (set_both_wheels(fd, pwm) < 0) {
            perror("CMD_SET_SPEED");
            break;
        }
        usleep(KEEPALIVE_MS * 1000);
        tcflush(fd, TCIFLUSH);  // discard ACKs; only TX matters here
    }

    send_paired_command(fd, 0x12);  // CMD_BRAKE, both wheels
    usleep(200000);
    send_frame(fd, 0xFF, NULL, 0);  // CMD_RESET
    close(fd);
    return 0;
}
