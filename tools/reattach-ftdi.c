#include <fcntl.h>
#include <linux/usbdevice_fs.h>
#include <stdio.h>
#include <sys/ioctl.h>
#include <unistd.h>
int main(int argc, char **argv) {
    if (argc != 2) return 2;
    int fd = open(argv[1], O_RDWR);
    if (fd < 0) { perror("open USB bridge"); return 1; }
    struct usbdevfs_ioctl req = {.ifno=0, .ioctl_code=USBDEVFS_CONNECT};
    int rc = ioctl(fd, USBDEVFS_IOCTL, &req);
    if (rc < 0) perror("reattach interface 0");
    close(fd);
    return rc < 0;
}
