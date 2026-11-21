#include "usb_gadget_tests.h"

/*----------------------------------------------------------------------*/

int usb_raw_open() {
	int fd = open("/dev/raw-gadget", O_RDWR);
	if (fd < 0) {
		perror("open()");
		exit(EXIT_FAILURE);
	}
	return fd;
}

void usb_raw_init(int fd, enum usb_device_speed speed,
			const char *driver, const char *device) {
	struct usb_raw_init arg;
	strcpy((char *)&arg.driver_name[0], driver);
	strcpy((char *)&arg.device_name[0], device);
	arg.speed = speed;
	int rv = ioctl(fd, USB_RAW_IOCTL_INIT, &arg);
	if (rv < 0) {
		perror("ioctl(USB_RAW_IOCTL_INIT)");
		exit(EXIT_FAILURE);
	}
}

void usb_raw_run(int fd) {
	int rv = ioctl(fd, USB_RAW_IOCTL_RUN, 0);
	if (rv < 0) {
		perror("ioctl(USB_RAW_IOCTL_RUN)");
		exit(EXIT_FAILURE);
	}
}

void usb_raw_event_fetch(int fd, struct usb_raw_event *event) {
	int rv = ioctl(fd, USB_RAW_IOCTL_EVENT_FETCH, event);
	if (rv < 0) {
		perror("ioctl(USB_RAW_IOCTL_EVENT_FETCH)");
		exit(EXIT_FAILURE);
	}
}

int usb_raw_ep0_read(int fd, struct usb_raw_ep_io *io) {
	int rv = ioctl(fd, USB_RAW_IOCTL_EP0_READ, io);
	if (rv < 0) {
		perror("ioctl(USB_RAW_IOCTL_EP0_READ)");
		exit(EXIT_FAILURE);
	}
	return rv;
}

int usb_raw_ep0_write(int fd, struct usb_raw_ep_io *io) {
	int rv = ioctl(fd, USB_RAW_IOCTL_EP0_WRITE, io);
	if (rv < 0) {
		perror("ioctl(USB_RAW_IOCTL_EP0_WRITE)");
		exit(EXIT_FAILURE);
	}
	return rv;
}

int usb_raw_ep_enable(int fd, struct usb_endpoint_descriptor *desc) {
	int rv = ioctl(fd, USB_RAW_IOCTL_EP_ENABLE, desc);
	if (rv < 0) {
		perror("ioctl(USB_RAW_IOCTL_EP_ENABLE)");
		exit(EXIT_FAILURE);
	}
	return rv;
}

int usb_raw_ep_disable(int fd, int ep) {
	int rv = ioctl(fd, USB_RAW_IOCTL_EP_DISABLE, ep);
	if (rv < 0) {
		perror("ioctl(USB_RAW_IOCTL_EP_DISABLE)");
		exit(EXIT_FAILURE);
	}
	return rv;
}

int usb_raw_ep_read(int fd, struct usb_raw_ep_io *io) {
	int rv = ioctl(fd, USB_RAW_IOCTL_EP_READ, io);
	if (rv < 0) {
		perror("ioctl(USB_RAW_IOCTL_EP_READ)");
		exit(EXIT_FAILURE);
	}
	return rv;
}

int usb_raw_ep_write(int fd, struct usb_raw_ep_io *io) {
	int rv = ioctl(fd, USB_RAW_IOCTL_EP_WRITE, io);
	if (rv < 0) {
		perror("ioctl(USB_RAW_IOCTL_EP_WRITE)");
		exit(EXIT_FAILURE);
	}
	return rv;
}

int usb_raw_ep_write_may_fail(int fd, struct usb_raw_ep_io *io) {
	return ioctl(fd, USB_RAW_IOCTL_EP_WRITE, io);
}

void usb_raw_configure(int fd) {
	int rv = ioctl(fd, USB_RAW_IOCTL_CONFIGURE, 0);
	if (rv < 0) {
		perror("ioctl(USB_RAW_IOCTL_CONFIGURED)");
		exit(EXIT_FAILURE);
	}
}

void usb_raw_vbus_draw(int fd, uint32_t power) {
	int rv = ioctl(fd, USB_RAW_IOCTL_VBUS_DRAW, power);
	if (rv < 0) {
		perror("ioctl(USB_RAW_IOCTL_VBUS_DRAW)");
		exit(EXIT_FAILURE);
	}
}

int usb_raw_eps_info(int fd, struct usb_raw_eps_info *info) {
	int rv = ioctl(fd, USB_RAW_IOCTL_EPS_INFO, info);
	if (rv < 0) {
		perror("ioctl(USB_RAW_IOCTL_EPS_INFO)");
		exit(EXIT_FAILURE);
	}
	return rv;
}

void usb_raw_ep0_stall(int fd) {
	int rv = ioctl(fd, USB_RAW_IOCTL_EP0_STALL, 0);
	if (rv < 0) {
		perror("ioctl(USB_RAW_IOCTL_EP0_STALL)");
		exit(EXIT_FAILURE);
	}
}

void usb_raw_ep_set_halt(int fd, int ep) {
	int rv = ioctl(fd, USB_RAW_IOCTL_EP_SET_HALT, ep);
	if (rv < 0) {
		perror("ioctl(USB_RAW_IOCTL_EP_SET_HALT)");
		exit(EXIT_FAILURE);
	}
}

/*----------------------------------------------------------------------*/

void log_event(struct usb_raw_event *event) {
	switch (event->type) {
	case USB_RAW_EVENT_CONNECT:
		printf("event: connect, length: %u\n", event->length);
		break;
	case USB_RAW_EVENT_CONTROL:
		printf("event: control, length: %u\n", event->length);
		log_control_request((struct usb_ctrlrequest *)&event->data[0]);
		break;
	case USB_RAW_EVENT_SUSPEND:
		printf("event: suspend\n");
		break;
	case USB_RAW_EVENT_RESUME:
		// printf("event: resume\n");
		break;
	case USB_RAW_EVENT_RESET:
		// printf("event: reset\n");
		break;
	case USB_RAW_EVENT_DISCONNECT:
		printf("event: disconnect\n");
		break;
	default:
		printf("event: %d (unknown), length: %u\n", event->type, event->length);
	}
}

/*----------------------------------------------------------------------*/

// Open the first available /dev/ttyUSB* device
// Returns file descriptor on success, -1 on failure
// Waits up to 3 seconds for a device to appear
int usb_tty_open(void) {
	int tty_fd = -1;
	glob_t glob_result;
	time_t start_time = time(NULL);
	const int timeout_sec = 3;

	while (tty_fd < 0 && difftime(time(NULL), start_time)
							< timeout_sec) {
		if (glob("/dev/ttyUSB*", 0, NULL, &glob_result) == 0) {
			for (size_t i = 0; i < glob_result.gl_pathc; i++) {
				tty_fd = open(glob_result.gl_pathv[i],
					O_RDWR | O_NOCTTY | O_NONBLOCK);
				if (tty_fd >= 0) {
					// printf("Successfully opened %s\n",
					//	glob_result.gl_pathv[i]);
					break;
				}
			}
			globfree(&glob_result);
		}

		if (tty_fd < 0)
			usleep(100000); // 100 ms
	}

	if (tty_fd < 0)
		perror("Failed to open any /dev/ttyUSB* device\n");

	return tty_fd;
}

// Close a ttyUSB file descriptor
void usb_tty_close(int tty_fd) {
	if (tty_fd >= 0) {
		close(tty_fd);
	}
}

static const struct {
	speed_t		speed;
	unsigned int	value;
} usb_tty_bauds[] = {
	{ B0, 0 },		{ B50, 50 },		{ B75, 75 },
	{ B110, 110 },		{ B134, 134 },		{ B150, 150 },
	{ B200, 200 },		{ B300, 300 },		{ B600, 600 },
	{ B1200, 1200 },	{ B1800, 1800 },	{ B2400, 2400 },
	{ B4800, 4800 },	{ B9600, 9600 },	{ B19200, 19200 },
	{ B38400, 38400 },	{ B57600, 57600 },	{ B115200, 115200 },
	{ B230400, 230400 },	{ B460800, 460800 },	{ B500000, 500000 },
	{ B576000, 576000 },	{ B921600, 921600 },	{ B1000000, 1000000 },
	{ B1152000, 1152000 },	{ B1500000, 1500000 },	{ B2000000, 2000000 },
	{ B2500000, 2500000 },	{ B3000000, 3000000 },	{ B3500000, 3500000 },
	{ B4000000, 4000000 },
};

static unsigned int usb_tty_baud_value(speed_t speed) {
	for (size_t i = 0; i < sizeof(usb_tty_bauds) /
					sizeof(usb_tty_bauds[0]); i++) {
		if (usb_tty_bauds[i].speed == speed)
			return usb_tty_bauds[i].value;
	}
	return (unsigned int)-1;
}

// Format line settings as "<baud> <bits><parity><stop>[ CRTSCTS]",
// e.g. "9600 8N1", "115200 7E2 CRTSCTS". Mark/space parity: M/S.
void usb_tty_format_line(struct termios *tio, char *str, size_t len) {
	char parity = 'N';
	int bits;

	switch (tio->c_cflag & CSIZE) {
	case CS5:
		bits = 5;
		break;
	case CS6:
		bits = 6;
		break;
	case CS7:
		bits = 7;
		break;
	default:
		bits = 8;
		break;
	}

	if (tio->c_cflag & PARENB) {
		if (tio->c_cflag & CMSPAR)
			parity = (tio->c_cflag & PARODD) ? 'M' : 'S';
		else
			parity = (tio->c_cflag & PARODD) ? 'O' : 'E';
	}

	snprintf(str, len, "%u %d%c%d%s",
		usb_tty_baud_value(cfgetospeed(tio)), bits, parity,
		(tio->c_cflag & CSTOPB) ? 2 : 1,
		(tio->c_cflag & CRTSCTS) ? " CRTSCTS" : "");
}

// Exercise Linux TCSETS directly and read back the negotiated settings.
// On Linux x86-64 the kernel termios fields are a prefix of glibc termios.
static int usb_tty_tcsets(int tty_fd, struct termios *tio) {
	return ioctl(tty_fd, TCSETS, tio);
}

// Print the current line settings and whether the tty is in raw mode
int usb_tty_print_line(int tty_fd) {
	struct termios tio;
	char line[64];

	if (tcgetattr(tty_fd, &tio) < 0) {
		printf("[TEST] ERR: tcgetattr: %s\n", strerror(errno));
		return -1;
	}

	usb_tty_format_line(&tio, line, sizeof(line));
	printf("[TEST] OK: line settings: %s%s\n", line,
		((tio.c_lflag & (ICANON | ECHO | ISIG)) ||
			(tio.c_oflag & OPOST)) ? "" : " raw");
	return 0;
}

// Switch the tty to raw mode with the given speed and CSIZE, PARENB,
// PARODD, CMSPAR, CSTOPB, CRTSCTS flags (CREAD and CLOCAL are always
// set). Prints the requested settings and what the driver left in
// termios after its set_termios() callback.
int usb_tty_set_line(int tty_fd, speed_t speed, tcflag_t cflag) {
	struct termios tio;
	char want[64], got[64];

	if (tcgetattr(tty_fd, &tio) < 0) {
		printf("[TEST] ERR: tcgetattr: %s\n", strerror(errno));
		return -1;
	}

	cfmakeraw(&tio);
	tio.c_cflag &= ~(CSIZE | PARENB | PARODD | CMSPAR | CSTOPB |
								CRTSCTS);
	tio.c_cflag |= cflag | CREAD | CLOCAL;
	cfsetospeed(&tio, speed);
	usb_tty_format_line(&tio, want, sizeof(want));

	if (usb_tty_tcsets(tty_fd, &tio) < 0) {
		printf("[TEST] ERR: TCSETS(%s): %s\n", want,
							strerror(errno));
		return -1;
	}

	if (tcgetattr(tty_fd, &tio) < 0) {
		printf("[TEST] ERR: tcgetattr: %s\n", strerror(errno));
		return -1;
	}
	usb_tty_format_line(&tio, got, sizeof(got));

	printf("[TEST] OK: TCSETS(%s) -> %s\n", want, got);
	return 0;
}

// Enable/disable PARMRK and INPCK, so n_tty marks chars flagged by the
// driver: TTY_BREAK -> 0xff 0x00 0x00, TTY_PARITY/TTY_FRAME ->
// 0xff 0x00 <char>, TTY_OVERRUN chars are dropped.
int usb_tty_set_parmrk(int tty_fd, bool on) {
	struct termios tio;

	if (tcgetattr(tty_fd, &tio) < 0) {
		printf("[TEST] ERR: tcgetattr: %s\n", strerror(errno));
		return -1;
	}

	if (on)
		tio.c_iflag |= PARMRK | INPCK;
	else
		tio.c_iflag &= ~(PARMRK | INPCK);

	if (usb_tty_tcsets(tty_fd, &tio) < 0) {
		printf("[TEST] ERR: TCSETS(PARMRK): %s\n",
							strerror(errno));
		return -1;
	}
	return 0;
}

static void usb_tty_format_mctrl(int bits, char *str, size_t len) {
	snprintf(str, len, "%s%s%s%s%s%s%s%s",
		(bits & TIOCM_DTR)  ? " DTR"  : "",
		(bits & TIOCM_RTS)  ? " RTS"  : "",
		(bits & TIOCM_OUT1) ? " OUT1" : "",
		(bits & TIOCM_OUT2) ? " OUT2" : "",
		(bits & TIOCM_CTS)  ? " CTS"  : "",
		(bits & TIOCM_DSR)  ? " DSR"  : "",
		(bits & TIOCM_CD)   ? " CD"   : "",
		(bits & TIOCM_RI)   ? " RI"   : "");
}

// TIOCMBIS/TIOCMBIC/TIOCMSET with the given modem control bits
int usb_tty_set_mctrl(int tty_fd, unsigned long req, int bits) {
	const char *name = (req == TIOCMBIS) ? "TIOCMBIS" :
			   (req == TIOCMBIC) ? "TIOCMBIC" : "TIOCMSET";
	char str[64];

	usb_tty_format_mctrl(bits, str, sizeof(str));

	if (ioctl(tty_fd, req, &bits) < 0) {
		printf("[TEST] ERR: %s%s: %s\n", name, str, strerror(errno));
		return -1;
	}

	printf("[TEST] OK: %s%s\n", name, str);
	return 0;
}

// TIOCMGET, prints the modem lines reported by the driver
int usb_tty_print_mctrl(int tty_fd) {
	char str[64];
	int bits;

	if (ioctl(tty_fd, TIOCMGET, &bits) < 0) {
		printf("[TEST] ERR: TIOCMGET: %s\n", strerror(errno));
		return -1;
	}

	usb_tty_format_mctrl(bits, str, sizeof(str));
	printf("[TEST] OK: TIOCMGET:%s\n", str);
	return 0;
}

// Poll TIOCMGET until (bits & mask) == expected (max 2 seconds)
int usb_tty_wait_mctrl(int tty_fd, int mask, int expected) {
	for (int i = 0; i < 200; i++) {
		int bits = 0;

		if (ioctl(tty_fd, TIOCMGET, &bits) == 0 &&
		    (bits & mask) == expected)
			return 0;
		usleep(10000);
	}
	return -1;
}

// TIOCSBRK (on) or TIOCCBRK (off)
int usb_tty_break(int tty_fd, bool on) {
	const char *name = on ? "TIOCSBRK" : "TIOCCBRK";

	if (ioctl(tty_fd, on ? TIOCSBRK : TIOCCBRK) < 0) {
		printf("[TEST] ERR: %s: %s\n", name, strerror(errno));
		return -1;
	}

	printf("[TEST] OK: %s\n", name);
	return 0;
}

int usb_tty_get_icount(int tty_fd, struct serial_icounter_struct *icount) {
	memset(icount, 0, sizeof(*icount));
	return ioctl(tty_fd, TIOCGICOUNT, icount);
}

// TIOCGICOUNT, prints the counters maintained by the driver
int usb_tty_print_icount(int tty_fd) {
	struct serial_icounter_struct icount;

	if (usb_tty_get_icount(tty_fd, &icount) < 0) {
		printf("[TEST] ERR: TIOCGICOUNT: %s\n", strerror(errno));
		return -1;
	}

	printf("[TEST] OK: TIOCGICOUNT: cts %d dsr %d rng %d dcd %d"
		" rx %d tx %d frame %d overrun %d parity %d brk %d\n",
		icount.cts, icount.dsr, icount.rng, icount.dcd,
		icount.rx, icount.tx, icount.frame, icount.overrun,
		icount.parity, icount.brk);
	return 0;
}

// Read up to len bytes, waiting at most timeout_ms for each chunk.
// Returns the number of bytes read.
int usb_tty_read(int tty_fd, char *buf, int len, int timeout_ms) {
	int total = 0;

	while (total < len) {
		struct pollfd pfd = { .fd = tty_fd, .events = POLLIN };

		int rv = poll(&pfd, 1, timeout_ms);
		if (rv < 0 && errno == EINTR)
			continue;
		if (rv <= 0)
			break;

		rv = read(tty_fd, buf + total, len - total);
		if (rv < 0 && (errno == EINTR || errno == EAGAIN))
			continue;
		if (rv <= 0)
			break;
		total += rv;
	}

	return total;
}

// Print len bytes from buf as hex
void usb_tty_print_hex(const char *prefix, const char *buf, int len) {
	printf("%s", prefix);
	for (int i = 0; i < len; i++)
		printf(" %02x", (unsigned char)buf[i]);
	printf("\n");
}

// Check that an ioctl is not implemented by the driver (ENOTTY)
int usb_tty_check_enotty(int tty_fd, unsigned long req, const char *name) {
	int arg[64] = { 0 };
	int ret = ioctl(tty_fd, req, arg);

	if (ret < 0 && errno == ENOTTY) {
		printf("[TEST] OK: %s not supported (ENOTTY)\n", name);
		return 0;
	}

	if (ret < 0)
		printf("[TEST] ERR: %s: expected ENOTTY, got %s\n", name,
				errno == EINVAL ? "EINVAL" : strerror(errno));
	else
		printf("[TEST] ERR: %s: expected ENOTTY, returned %d\n",
							name, ret);
	return -1;
}

// Fill buf with a printable test pattern, offset is the position of
// buf[0] in the whole data stream
void usb_tty_pattern(char *buf, int len, int offset) {
	static const char chars[] =
		"0123456789abcdefghijklmnopqrstuvwxyz";

	for (int i = 0; i < len; i++)
		buf[i] = chars[(offset + i) % (sizeof(chars) - 1)];
}

// Write all len bytes (the tty is opened with O_NONBLOCK)
static int usb_tty_write_all(int tty_fd, const char *buf, int len) {
	int total = 0;

	while (total < len) {
		struct pollfd pfd = { .fd = tty_fd, .events = POLLOUT };

		int rv = write(tty_fd, buf + total, len - total);
		if (rv < 0 && errno == EINTR)
			continue;
		if (rv < 0 && errno != EAGAIN)
			return -1;
		if (rv > 0) {
			total += rv;
			continue;
		}
		rv = poll(&pfd, 1, 2000);
		if (rv <= 0 || (pfd.revents & (POLLERR | POLLHUP | POLLNVAL))) {
			if (rv >= 0)
				errno = rv ? EIO : ETIMEDOUT;
			return -1;
		}
	}

	return total;
}

static int usb_tty_loopback_buf(int tty_fd, const char *data, int len) {
	char *buf = malloc(len + 1);
	int rv;

	assert(buf);
	tcflush(tty_fd, TCIOFLUSH);

	rv = usb_tty_write_all(tty_fd, data, len);
	if (rv < 0) {
		printf("[TEST] ERR: write failed: %s\n", strerror(errno));
		goto err;
	}
	printf("[TEST] OK: write %d bytes\n", rv);

	if (tcdrain(tty_fd) < 0) {
		printf("[TEST] ERR: tcdrain: %s\n", strerror(errno));
		goto err;
	}
	printf("[TEST] OK: tcdrain\n");

	rv = usb_tty_read(tty_fd, buf, len, 2000);
	if (rv != len || memcmp(buf, data, len) != 0) {
		printf("[TEST] ERR: loopback read %d of %d bytes\n", rv, len);
		goto err;
	}

	if (len <= 64)
		printf("[TEST] OK: read %d bytes: \"%.*s\"\n", rv, rv, buf);
	else
		printf("[TEST] OK: read %d bytes, data matches\n", rv);

	free(buf);
	return 0;
err:
	free(buf);
	return -1;
}

// Write the string, wait until it is sent (tcdrain) and read it back.
// The emulator is expected to loop the written data back.
int usb_tty_loopback(int tty_fd, const char *str) {
	return usb_tty_loopback_buf(tty_fd, str, strlen(str));
}

// Same as usb_tty_loopback() for len bytes of usb_tty_pattern()
int usb_tty_loopback_size(int tty_fd, int len) {
	char *data = malloc(len);
	int rv;

	assert(data);
	usb_tty_pattern(data, len, 0);
	rv = usb_tty_loopback_buf(tty_fd, data, len);
	free(data);

	return rv;
}

// Read len bytes of usb_tty_pattern() sent by the emulator
int usb_tty_read_pattern(int tty_fd, int len) {
	char *data = malloc(len);
	char *buf = malloc(len);
	int rv;

	assert(data && buf);
	usb_tty_pattern(data, len, 0);

	rv = usb_tty_read(tty_fd, buf, len, 2000);
	bool ok = (rv == len && memcmp(buf, data, len) == 0);
	if (!ok)
		printf("[TEST] ERR: read %d of %d bytes\n", rv, len);
	else if (len <= 64)
		printf("[TEST] OK: read %d bytes: \"%.*s\"\n", rv, rv, buf);
	else
		printf("[TEST] OK: read %d bytes, data matches\n", rv);

	free(data);
	free(buf);
	return ok ? 0 : -1;
}

/*----------------------------------------------------------------------*/

static void _sigusr1_handler(int sig) { (void)sig; }
static void _sigalrm_handler(int sig) { (void)sig; exit(0); }

void usb_setup_signals(pthread_t *ep0_tid) {
	struct sigaction sa;

	sa.sa_handler = _sigusr1_handler;
	sigemptyset(&sa.sa_mask);
	sa.sa_flags = 0;
	sigaction(SIGUSR1, &sa, NULL);

	sa.sa_handler = _sigalrm_handler;
	sigaction(SIGALRM, &sa, NULL);

	*ep0_tid = pthread_self();
}

/*----------------------------------------------------------------------*/
