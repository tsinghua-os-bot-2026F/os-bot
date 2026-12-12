#include <errno.h>
#include <stdarg.h>
#include <stdint.h>

struct camera_info {
    uint16_t width;
    uint16_t height;
    uint8_t format;
    uint8_t connected;
};

int __wrap_ioctl(int fd, unsigned long request, ...)
{
    (void)fd;
    va_list args;
    va_start(args, request);
    if (request == 2) {
        struct camera_info *info = va_arg(args, struct camera_info *);
        *info = (struct camera_info){4, 4, 1, 1};
    }
    va_end(args);

    static unsigned attempt;
    if (request == 4) {
        switch (++attempt % 5) {
        case 1:
            return 32;
        case 2:
        case 3:
            errno = EIO;
            return -1;
        case 4:
            return 8;
        }
    }
    return 0;
}
