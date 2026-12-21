#!/usr/bin/env python3
"""Keep the RPLidar motor off whenever nothing is using the lidar.

DTR on stops the motor, but the USB adapter drops DTR as soon as the port is
closed. So this holds the port open. It never reads from it, so the lidar driver
can open the same port, spin the motor up and work as normal.
"""
import fcntl, glob, os, struct, termios, time, tty

PORT = "/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0"


def in_use(dev):
    for link in glob.glob("/proc/[0-9]*/fd/*"):
        if link.split("/")[2] == str(os.getpid()):
            continue
        try:
            if os.readlink(link) == dev:
                return True
        except OSError:
            pass
    return False


def park(fd):
    os.write(fd, b"\xa5\x25")  # stop scanning
    fcntl.ioctl(fd, termios.TIOCMBIS, struct.pack("I", termios.TIOCM_DTR))


def hold():
    dev = os.path.realpath(PORT)
    while in_use(dev):  # opening the port stops the motor, so never do it mid-drive
        time.sleep(1)
    fd = os.open(dev, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        tty.setraw(fd)
        attr = termios.tcgetattr(fd)
        attr[4] = attr[5] = termios.B115200
        termios.tcsetattr(fd, termios.TCSANOW, attr)
        while True:
            # Checked repeatedly, in case a driver crashed with the motor on
            if not in_use(dev):
                park(fd)
            time.sleep(3)
    finally:
        os.close(fd)


while True:
    try:
        hold()
    except OSError:  # unplugged
        time.sleep(3)
