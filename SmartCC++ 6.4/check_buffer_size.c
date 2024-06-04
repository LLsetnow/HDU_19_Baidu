#include <stdio.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>

int main() {
    int fd = open("/dev/ttyUSB0", O_RDWR);
    if (fd == -1) {
        perror("open");
        return 1;
    }

    int input_queue_size;
    if (ioctl(fd, TIOCINQ, &input_queue_size) == -1) {
        perror("ioctl TIOCINQ");
        return 1;
    }

    int output_queue_size;
    if (ioctl(fd, TIOCOUTQ, &output_queue_size) == -1) {
        perror("ioctl TIOCOUTQ");
        return 1;
    }

    printf("Input queue size: %d\n", input_queue_size);
    printf("Output queue size: %d\n", output_queue_size);

    close(fd);
    return 0;
}
