// SPDX-License-Identifier: Apache-2.0
//
// Emulates a WB Electronics Infinity Unlimited smart card reader
// (VID: 0x104f, PID: 0x0004).
// This is a high-speed USB 2.0 test fixture for dummy_hcd.
// Descriptor strings, revision and packet sizes are synthetic.
// Two endpoints (bulk IN, bulk OUT) are configured.
// Handles standard USB control requests (e.g., GET_DESCRIPTOR,
// SET_CONFIGURATION) and the request the driver sends before any other
// command (bRequestType = 0x03, bRequest = 0x02, wValue = 0x02).
//
// Data format:
//   Every bulk OUT transfer is a command: 0x04 set LEDs, 0x49/0x4a
//   UART on/off, 0x4c I2C write (clock generator), 0x56 get the number
//   of received bytes, 0x03 get the card state, 0x52 0x06 <ms> 0x53
//   card reset, 0x59 set VCC, 0x5e 0x02 set baud rate and parity,
//   0x5e 0x04 <len> <data> transmit.
//   Commands 0x56 and 0x03 are answered on bulk IN with one byte, the
//   answer to 0x56 is followed by a transfer with the received bytes.
//
// Device model:
//   Transmitted data is looped back. While the port is open the driver
//   polls the device all the time (0x56 and LED commands) and gets the
//   card state every 100 polls, TIOCMGET reports an inserted card as CD
//   (default cdmode=1).
//
// With parity enabled the driver sets CS7 in termios. The test always
// requests two stop bits (the initial setting): iuu_set_termios() keeps
// CSTOPB of the old termios, while the device gets the requested number
// of stop bits. Mark/space parity and writes of 256 bytes are not
// tested: the driver sends IUU_PARITY_SPACE for mark parity
// (PARODD | CMSPAR) and IUU_PARITY_MARK for space parity, and
// iuu_uart_write() buffers up to 256 bytes while the length of the
// transmit command is one byte (256 bytes are sent with length 0).
//
// The emulator exercises the iuu_phoenix driver via /dev/ttyUSB*:
// open(), ioctl(TCSETS) (1200 - 230400 baud), ioctl(TIOCMGET/TIOCMBIS),
// ioctl(TIOCGICOUNT) -> ENOTTY, write(), read(), the vcc_mode sysfs
// attribute, close().
//
// Vasiliy Kovalev <kovalev@altlinux.org>

#include "../usb_gadget_tests.h"

/*----------------------------------------------------------------------*/

static atomic_bool keep_running = ATOMIC_VAR_INIT(true);

static pthread_t ep0_tid;

/*----------------------------------------------------------------------*/

#define IUU_REQ_UNLOCK_TYPE		0x03
#define IUU_REQ_UNLOCK			0x02

#define IUU_GET_STATE_REGISTER		0x03
#define IUU_SET_LED			0x04
#define IUU_UART_ENABLE			0x49
#define IUU_UART_DISABLE		0x4a
#define IUU_UART_WRITE_I2C		0x4c
#define IUU_RST_SET			0x52
#define IUU_RST_CLEAR			0x53
#define IUU_UART_RX			0x56
#define IUU_SET_VCC			0x59
#define IUU_UART_ESC			0x5e

#define IUU_UART_CHANGE			0x02
#define IUU_UART_TX			0x04
#define IUU_DELAY_MS			0x06

// Card state register: 0x00 - card inserted, 0x01 - no card
#define IUU_STATE_CARD_IN		0x00
#define IUU_STATE_CARD_OUT		0x01

#define IUU_CLK_I2C_ADDR		(0x69 << 1)
#define IUU_CLK_REG_DIV			0x0c

/*----------------------------------------------------------------------*/

void log_control_request(struct usb_ctrlrequest *ctrl) {
	printf("  bRequestType: 0x%x (%s), bRequest: 0x%x, wValue: 0x%x,"
		" wIndex: 0x%x, wLength: %d\n", ctrl->bRequestType,
		(ctrl->bRequestType & USB_DIR_IN) ? "IN" : "OUT",
		ctrl->bRequest, ctrl->wValue, ctrl->wIndex, ctrl->wLength);

	switch (ctrl->bRequestType & USB_TYPE_MASK) {
	case USB_TYPE_STANDARD:
		printf("  type = USB_TYPE_STANDARD\n");
		switch (ctrl->bRequest) {
		case USB_REQ_GET_DESCRIPTOR:
			printf("  req = USB_REQ_GET_DESCRIPTOR\n");
			switch (ctrl->wValue >> 8) {
			case USB_DT_DEVICE:
				printf("  desc = USB_DT_DEVICE\n");
				break;
			case USB_DT_CONFIG:
				printf("  desc = USB_DT_CONFIG\n");
				break;
			case USB_DT_STRING:
				printf("  desc = USB_DT_STRING\n");
				break;
			default:
				printf("  desc = unknown = 0x%x\n",
							ctrl->wValue >> 8);
				break;
			}
			break;
		case USB_REQ_SET_CONFIGURATION:
			printf("  req = USB_REQ_SET_CONFIGURATION\n");
			break;
		default:
			printf("  req = unknown = 0x%x\n", ctrl->bRequest);
			break;
		}
		break;
	default:
		printf("  type = unknown = %d\n", (int)ctrl->bRequestType);
		break;
	}
}

/*----------------------------------------------------------------------*/
/* Device state */
/*----------------------------------------------------------------------*/

static pthread_mutex_t dev_lock = PTHREAD_MUTEX_INITIALIZER;

static int dev_unlocked = 0;
static int dev_uart = 0;
static unsigned char dev_uart_cfg[3];
static int dev_t1_freq = -1;
static int dev_t1_reload = -1;
static int dev_parity = -1;
static int dev_line_changes = 0;
static unsigned char dev_clk_regs[0x48];
static int dev_vcc = 0;
static int dev_resets = 0;
static bool dev_card = true;
static int dev_tx_cmds = 0;
static int dev_tx_bytes = 0;
static int dev_tx_len_errors = 0;
static int dev_unknown_cmds = 0;

// Received (looped back) data waiting for the 0x56 command
#define RX_SIZE		4096

static char rx_buf[RX_SIZE];
static int rx_len = 0;

// Answers waiting to be sent on bulk IN, one transfer each
#define RESP_MAX	8
#define RESP_SIZE	256

static struct {
	int	len;
	char	data[RESP_SIZE];
} resp_queue[RESP_MAX];
static int resp_head = 0;
static int resp_count = 0;

static void print_dev_state(void) {
	pthread_mutex_lock(&dev_lock);
	printf("[TEST]     device: unlocked %d uart %d (cfg %02x %02x %02x),"
		" T1 %d reload %d parity 0x%02x, clock DIV %d, vcc %d,"
		" card resets %d\n", dev_unlocked, dev_uart,
		dev_uart_cfg[0], dev_uart_cfg[1], dev_uart_cfg[2],
		dev_t1_freq, dev_t1_reload, dev_parity,
		dev_clk_regs[IUU_CLK_REG_DIV], dev_vcc, dev_resets);
	printf("[TEST]     device: tx commands %d (%d bytes),"
		" length mismatches %d, unknown commands %d\n", dev_tx_cmds,
		dev_tx_bytes, dev_tx_len_errors, dev_unknown_cmds);
	pthread_mutex_unlock(&dev_lock);
}

// Wait until *counter (protected by dev_lock) reaches value
static bool wait_dev(int *counter, int value) {
	for (int i = 0; i < 200; i++) {
		pthread_mutex_lock(&dev_lock);
		bool done = (*counter == value);
		pthread_mutex_unlock(&dev_lock);
		if (done)
			return true;
		usleep(10000);
	}
	printf("[TEST] ERR: timeout waiting for the device\n");
	return false;
}

// Change the line settings and wait until the device gets them,
// applied is false when the driver is expected to send nothing
static void set_line(int ttyfd, speed_t speed, tcflag_t cflag,
							bool applied) {
	pthread_mutex_lock(&dev_lock);
	int changes = dev_line_changes;
	pthread_mutex_unlock(&dev_lock);

	usb_tty_set_line(ttyfd, speed, cflag);
	if (applied)
		wait_dev(&dev_line_changes, changes + 1);
}

static void set_card(bool inserted) {
	pthread_mutex_lock(&dev_lock);
	dev_card = inserted;
	pthread_mutex_unlock(&dev_lock);
}

/*----------------------------------------------------------------------*/
/* Device file test */
/*----------------------------------------------------------------------*/

// Find the vcc_mode attribute of the first ttyUSB port
static bool vcc_mode_path(char *path, size_t len) {
	glob_t g;
	bool found = false;

	if (glob("/sys/bus/usb-serial/devices/ttyUSB*/vcc_mode", 0, NULL,
								&g) == 0) {
		snprintf(path, len, "%s", g.gl_pathv[0]);
		found = true;
		globfree(&g);
	}
	return found;
}

static void vcc_mode_read(const char *path) {
	char buf[16] = "";
	FILE *f = fopen(path, "r");

	if (!f || !fgets(buf, sizeof(buf), f)) {
		printf("[TEST] ERR: read vcc_mode\n");
	} else {
		buf[strcspn(buf, "\n")] = '\0';
		printf("[TEST] OK: vcc_mode: %s\n", buf);
	}
	if (f)
		fclose(f);
}

static void vcc_mode_write(const char *path, const char *val) {
	FILE *f = fopen(path, "w");

	if (!f || fputs(val, f) < 0 || fclose(f) != 0) {
		printf("[TEST] ERR: write vcc_mode %s\n", val);
		return;
	}
	printf("[TEST] OK: write vcc_mode %s\n", val);
}

void *test_thread(void *arg) {
	char path[256];

	printf("[TEST] Waiting for device...\n");

	// serial_open -> iuu_open: unlock request, LEDs, UART on,
	// iuu_uart_flush, clock generator, baud rate, start of the polling
	int ttyfd = usb_tty_open();
	if (ttyfd < 0) {
		printf("[TEST] ERR: ttyUSB not found\n");
		goto done;
	}
	printf("[TEST] OK: open succeeded\n");
	print_dev_state();

	// iuu_init_termios: 9600 8E2, raw
	usb_tty_print_line(ttyfd);

	// iuu_set_termios -> iuu_uart_baud: 1200 - 230400 baud,
	// CS7 with parity
	set_line(ttyfd, B115200, CS8 | CSTOPB, true);
	print_dev_state();
	set_line(ttyfd, B9600, CS8 | PARENB | CSTOPB, true);
	print_dev_state();
	set_line(ttyfd, B1200, CS7 | PARENB | PARODD | CSTOPB, true);
	print_dev_state();
	set_line(ttyfd, B2400, CS7 | PARENB | CSTOPB, true);
	print_dev_state();
	set_line(ttyfd, B4800, CS8 | CSTOPB, true);
	print_dev_state();
	set_line(ttyfd, B230400, CS8 | CSTOPB, true);
	print_dev_state();

	// iuu_uart_baud: out of range, the settings are not changed
	set_line(ttyfd, B300, CS8 | CSTOPB, false);
	set_line(ttyfd, B460800, CS8 | CSTOPB, false);
	print_dev_state();

	set_line(ttyfd, B9600, CS8 | CSTOPB, true);
	print_dev_state();

	// iuu_status/iuu_update_status_callback: card detect via CD
	if (usb_tty_wait_mctrl(ttyfd, TIOCM_CD, TIOCM_CD) == 0)
		printf("[TEST] OK: card inserted\n");
	else
		printf("[TEST] ERR: card not detected\n");
	usb_tty_print_mctrl(ttyfd);

	set_card(false);
	if (usb_tty_wait_mctrl(ttyfd, TIOCM_CD, 0) == 0)
		printf("[TEST] OK: card removed\n");
	else
		printf("[TEST] ERR: card removal not detected\n");
	usb_tty_print_mctrl(ttyfd);

	set_card(true);
	if (usb_tty_wait_mctrl(ttyfd, TIOCM_CD, TIOCM_CD) == 0)
		printf("[TEST] OK: card inserted\n");
	else
		printf("[TEST] ERR: card not detected\n");

	// iuu_tiocmset: setting RTS requests a card reset (iuu_reset)
	usb_tty_set_mctrl(ttyfd, TIOCMBIS, TIOCM_RTS);
	wait_dev(&dev_resets, 1);
	print_dev_state();

	// serial_get_icount: no get_icount callback
	usb_tty_check_enotty(ttyfd, TIOCGICOUNT, "TIOCGICOUNT");

	// iuu_uart_write -> iuu_bulk_write, iuu_uart_read_callback ->
	// iuu_read_buf -> read_buf_callback
	usb_tty_loopback(ttyfd, "iuu_phoenix loopback");
	usb_tty_loopback_size(ttyfd, 255);
	print_dev_state();

	// vcc_mode sysfs attribute -> iuu_vcc_set
	if (vcc_mode_path(path, sizeof(path))) {
		vcc_mode_read(path);
		vcc_mode_write(path, "3");
		wait_dev(&dev_vcc, 3);
		vcc_mode_read(path);
		// not 3 or 5: ignored by the driver
		vcc_mode_write(path, "4");
		vcc_mode_read(path);
		vcc_mode_write(path, "5");
		wait_dev(&dev_vcc, 5);
		print_dev_state();
	} else {
		printf("[TEST] ERR: vcc_mode attribute not found\n");
	}

	// iuu_close: UART off, kill URBs
	usb_tty_close(ttyfd);
	printf("[TEST] OK: closed\n");
	wait_dev(&dev_uart, 0);
	print_dev_state();

	printf("[TEST] Done\n");

done:
	keep_running = false;
	alarm(5);
	pthread_kill(ep0_tid, SIGUSR1);
	return NULL;
}

/*----------------------------------------------------------------------*/
/* USB device descriptors */
/*----------------------------------------------------------------------*/

#define BCD_USB			0x0200

#define USB_VENDOR		0x104f	// WB Electronics
#define USB_PRODUCT		0x0004	// Infinity Unlimited

#define STRING_ID_MANUFACTURER	1
#define STRING_ID_PRODUCT	2
#define STRING_ID_SERIAL	3
#define STRING_ID_CONFIG	4
#define STRING_ID_INTERFACE	5

#define EP_MAX_PACKET_CONTROL	64
#define EP_MAX_PACKET_BULK	512

#define EP_NUM_BULK_IN		0x0
#define EP_NUM_BULK_OUT		0x0

struct usb_device_descriptor usb_device = {
	.bLength =		USB_DT_DEVICE_SIZE,
	.bDescriptorType =	USB_DT_DEVICE,
	.bcdUSB =		__constant_cpu_to_le16(BCD_USB),
	.bDeviceClass =		0,
	.bDeviceSubClass =	0,
	.bDeviceProtocol =	0,
	.bMaxPacketSize0 =	EP_MAX_PACKET_CONTROL,
	.idVendor =		__constant_cpu_to_le16(USB_VENDOR),
	.idProduct =		__constant_cpu_to_le16(USB_PRODUCT),
	.bcdDevice =		__constant_cpu_to_le16(0x0100),
	.iManufacturer =	STRING_ID_MANUFACTURER,
	.iProduct =		STRING_ID_PRODUCT,
	.iSerialNumber =	STRING_ID_SERIAL,
	.bNumConfigurations =	1,
};

struct usb_config_descriptor usb_config = {
	.bLength =		USB_DT_CONFIG_SIZE,
	.bDescriptorType =	USB_DT_CONFIG,
	.wTotalLength =		0,  // computed later
	.bNumInterfaces =	1,
	.bConfigurationValue =	1,
	.iConfiguration =	STRING_ID_CONFIG,
	.bmAttributes =		USB_CONFIG_ATT_ONE | USB_CONFIG_ATT_SELFPOWER,
	.bMaxPower =		0x32,
};

struct usb_interface_descriptor usb_interface = {
	.bLength =		USB_DT_INTERFACE_SIZE,
	.bDescriptorType =	USB_DT_INTERFACE,
	.bInterfaceNumber =	0,
	.bAlternateSetting =	0,
	.bNumEndpoints =	2,
	.bInterfaceClass =	USB_CLASS_VENDOR_SPEC,
	.bInterfaceSubClass =	0,
	.bInterfaceProtocol =	0,
	.iInterface =		STRING_ID_INTERFACE,
};

struct usb_endpoint_descriptor usb_endpoint_bulk_in = {
	.bLength =		USB_DT_ENDPOINT_SIZE,
	.bDescriptorType =	USB_DT_ENDPOINT,
	.bEndpointAddress =	USB_DIR_IN | EP_NUM_BULK_IN,
	.bmAttributes =		USB_ENDPOINT_XFER_BULK,
	.wMaxPacketSize =	EP_MAX_PACKET_BULK,
};

struct usb_endpoint_descriptor usb_endpoint_bulk_out = {
	.bLength =		USB_DT_ENDPOINT_SIZE,
	.bDescriptorType =	USB_DT_ENDPOINT,
	.bEndpointAddress =	USB_DIR_OUT | EP_NUM_BULK_OUT,
	.bmAttributes =		USB_ENDPOINT_XFER_BULK,
	.wMaxPacketSize =	EP_MAX_PACKET_BULK,
};

/*----------------------------------------------------------------------*/
/* Configuration builder */
/*----------------------------------------------------------------------*/

int build_config(char *data, int length) {
	struct usb_config_descriptor *config =
		(struct usb_config_descriptor *)data;
	int total_length = 0;

	assert(length >= sizeof(usb_config));
	memcpy(data, &usb_config, sizeof(usb_config));
	data += sizeof(usb_config);
	total_length += sizeof(usb_config);

	assert(length >= sizeof(usb_interface));
	memcpy(data, &usb_interface, sizeof(usb_interface));
	data += sizeof(usb_interface);
	total_length += sizeof(usb_interface);

	assert(length >= USB_DT_ENDPOINT_SIZE);
	memcpy(data, &usb_endpoint_bulk_in, USB_DT_ENDPOINT_SIZE);
	data += USB_DT_ENDPOINT_SIZE;
	total_length += USB_DT_ENDPOINT_SIZE;

	assert(length >= USB_DT_ENDPOINT_SIZE);
	memcpy(data, &usb_endpoint_bulk_out, USB_DT_ENDPOINT_SIZE);
	data += USB_DT_ENDPOINT_SIZE;
	total_length += USB_DT_ENDPOINT_SIZE;

	config->wTotalLength = __cpu_to_le16(total_length);
	printf("config->wTotalLength: %d\n", total_length);

	return total_length;
}

/*----------------------------------------------------------------------*/
/* Endpoint assignment */
/*----------------------------------------------------------------------*/

bool assign_ep_address(struct usb_raw_ep_info *info,
				struct usb_endpoint_descriptor *ep) {
	if (usb_endpoint_num(ep) != 0)
		return false;
	if (usb_endpoint_dir_in(ep) && !info->caps.dir_in)
		return false;
	if (usb_endpoint_dir_out(ep) && !info->caps.dir_out)
		return false;
	if (usb_endpoint_maxp(ep) > info->limits.maxpacket_limit)
		return false;
	switch (usb_endpoint_type(ep)) {
	case USB_ENDPOINT_XFER_BULK:
		if (!info->caps.type_bulk)
			return false;
		break;
	default:
		assert(false);
	}
	if (info->addr == USB_RAW_EP_ADDR_ANY) {
		static int addr = 1;
		ep->bEndpointAddress |= addr++;
	} else
		ep->bEndpointAddress |= info->addr;
	return true;
}

void process_eps_info(int fd) {
	struct usb_raw_eps_info info;
	memset(&info, 0, sizeof(info));

	int num = usb_raw_eps_info(fd, &info);

	for (int i = 0; i < num; i++) {
		if (assign_ep_address(&info.eps[i], &usb_endpoint_bulk_in))
			continue;
		if (assign_ep_address(&info.eps[i], &usb_endpoint_bulk_out))
			continue;
	}

	assert(usb_endpoint_num(&usb_endpoint_bulk_in)  != 0);
	assert(usb_endpoint_num(&usb_endpoint_bulk_out) != 0);
}

/*----------------------------------------------------------------------*/
/* Endpoint threads */
/*----------------------------------------------------------------------*/

#define EP0_MAX_DATA	256
#define BULK_BUF	1024

struct usb_raw_control_event {
	struct usb_raw_event		inner;
	struct usb_ctrlrequest		ctrl;
};

struct usb_raw_control_io {
	struct usb_raw_ep_io		inner;
	char				data[EP0_MAX_DATA];
};

struct usb_raw_bulk_io {
	struct usb_raw_ep_io		inner;
	char				data[BULK_BUF];
};

int ep_bulk_in  = -1;
int ep_bulk_out = -1;

pthread_t ep_bulk_in_thread;
pthread_t ep_bulk_out_thread;

atomic_bool ep_threads_en = ATOMIC_VAR_INIT(false);

// Queue an answer to be sent on bulk IN (dev_lock is held)
static void queue_resp(const char *data, int len) {
	if (resp_count == RESP_MAX)
		return;

	int idx = (resp_head + resp_count) % RESP_MAX;
	memcpy(resp_queue[idx].data, data, len);
	resp_queue[idx].len = len;
	resp_count++;
}

// Execute one command received on bulk OUT (dev_lock is held)
static void iuu_command(const unsigned char *cmd, int len) {
	char resp[RESP_SIZE];

	switch (cmd[0]) {
	case IUU_SET_LED:
		break;
	case IUU_UART_ENABLE:
		if (len == 4) {
			dev_uart = 1;
			memcpy(dev_uart_cfg, &cmd[1], 3);
		}
		break;
	case IUU_UART_DISABLE:
		dev_uart = 0;
		break;
	case IUU_UART_WRITE_I2C:
		// iuu_clk: several 4-byte writes in one transfer
		for (int i = 0; i + 3 < len; i += 4) {
			if (cmd[i] != IUU_UART_WRITE_I2C ||
			    cmd[i + 1] != IUU_CLK_I2C_ADDR)
				break;
			if (cmd[i + 2] < sizeof(dev_clk_regs))
				dev_clk_regs[cmd[i + 2]] = cmd[i + 3];
		}
		break;
	case IUU_UART_RX: {
		int n = (rx_len > 255) ? 255 : rx_len;

		resp[0] = n;
		queue_resp(resp, 1);
		if (n > 0) {
			queue_resp(rx_buf, n);
			memmove(rx_buf, &rx_buf[n], rx_len - n);
			rx_len -= n;
		}
		break;
	}
	case IUU_GET_STATE_REGISTER:
		resp[0] = dev_card ? IUU_STATE_CARD_IN : IUU_STATE_CARD_OUT;
		queue_resp(resp, 1);
		break;
	case IUU_RST_SET:
		if (len == 4 && cmd[1] == IUU_DELAY_MS &&
		    cmd[3] == IUU_RST_CLEAR)
			dev_resets++;
		break;
	case IUU_SET_VCC:
		if (len == 5)
			dev_vcc = cmd[1] | (cmd[2] << 8) | (cmd[3] << 16) |
							(cmd[4] << 24);
		break;
	case IUU_UART_ESC:
		if (len == 5 && cmd[1] == IUU_UART_CHANGE) {
			dev_line_changes++;
			dev_t1_freq = cmd[2];
			dev_t1_reload = cmd[3];
			dev_parity = cmd[4];
		} else if (len >= 3 && cmd[1] == IUU_UART_TX) {
			dev_tx_cmds++;
			dev_tx_bytes += len - 3;
			// the transmit length is in cmd[2]
			if (cmd[2] != len - 3)
				dev_tx_len_errors++;
			else if (rx_len + cmd[2] <= RX_SIZE) {
				memcpy(&rx_buf[rx_len], &cmd[3], cmd[2]);
				rx_len += cmd[2];
			}
		} else {
			dev_unknown_cmds++;
		}
		break;
	default:
		dev_unknown_cmds++;
		break;
	}
}

// ep_bulk_out_loop: executes the commands
void *ep_bulk_out_loop(void *arg) {
	int fd = (int)(long)arg;

	struct usb_raw_bulk_io io;
	io.inner.ep    = ep_bulk_out;
	io.inner.flags = 0;

	while (!atomic_load(&ep_threads_en))
		usleep(1000);

	while (keep_running) {
		io.inner.length = BULK_BUF;

		int rv = ioctl(fd, USB_RAW_IOCTL_EP_READ, &io);
		if (rv < 0) {
			if (errno == ESHUTDOWN)
				break;
			perror("ioctl(USB_RAW_IOCTL_EP_READ)");
			exit(EXIT_FAILURE);
		}
		if (rv == 0)
			continue;

		pthread_mutex_lock(&dev_lock);
		iuu_command(io.inner.data, rv);
		pthread_mutex_unlock(&dev_lock);
	}

	return NULL;
}

// ep_bulk_in_loop: sends the queued answers, one transfer each
void *ep_bulk_in_loop(void *arg) {
	int fd = (int)(long)arg;

	struct usb_raw_bulk_io io;
	io.inner.ep    = ep_bulk_in;
	io.inner.flags = 0;

	while (!atomic_load(&ep_threads_en))
		usleep(1000);

	while (keep_running) {
		io.inner.length = 0;

		pthread_mutex_lock(&dev_lock);
		if (resp_count > 0) {
			io.inner.length = resp_queue[resp_head].len;
			memcpy(io.inner.data, resp_queue[resp_head].data,
							io.inner.length);
			resp_head = (resp_head + 1) % RESP_MAX;
			resp_count--;
		}
		pthread_mutex_unlock(&dev_lock);

		if (io.inner.length == 0) {
			usleep(100);
			continue;
		}

		int rv = usb_raw_ep_write_may_fail(fd,
					(struct usb_raw_ep_io *)&io);
		if (rv < 0 && errno == ESHUTDOWN)
			break;
		if (rv < 0) {
			perror("usb_raw_ep_write_may_fail()");
			exit(EXIT_FAILURE);
		}
	}

	return NULL;
}

/*----------------------------------------------------------------------*/
/* EP0 */
/*----------------------------------------------------------------------*/

pthread_t test_tid;
static bool test_started = false;

bool ep0_request(int fd, struct usb_raw_control_event *event,
				struct usb_raw_control_io *io) {
	switch (event->ctrl.bRequestType & USB_TYPE_MASK) {
	case USB_TYPE_STANDARD:
		// iuu_open: sent before any other command
		if (event->ctrl.bRequestType == IUU_REQ_UNLOCK_TYPE &&
		    event->ctrl.bRequest == IUU_REQ_UNLOCK) {
			pthread_mutex_lock(&dev_lock);
			dev_unlocked++;
			pthread_mutex_unlock(&dev_lock);
			io->inner.length = 0;
			return true;
		}
		switch (event->ctrl.bRequest) {
		case USB_REQ_GET_DESCRIPTOR:
			switch (event->ctrl.wValue >> 8) {
			case USB_DT_DEVICE:
				memcpy(&io->data[0], &usb_device,
							sizeof(usb_device));
				io->inner.length = sizeof(usb_device);
				return true;
			case USB_DT_CONFIG:
				io->inner.length =
					build_config(&io->data[0],
						sizeof(io->data));
				return true;
			case USB_DT_STRING:
				io->data[0] = 4;
				io->data[1] = USB_DT_STRING;
				if ((event->ctrl.wValue & 0xff) == 0) {
					io->data[2] = 0x09;
					io->data[3] = 0x04;
				} else {
					io->data[2] = 'A';
					io->data[3] = 0x00;
				}
				io->inner.length = 4;
				return true;
			default:
				printf("ep0: unknown descriptor\n");
				return false;
			}
			break;
		case USB_REQ_SET_CONFIGURATION:
			ep_bulk_in = usb_raw_ep_enable(fd,
						&usb_endpoint_bulk_in);
			printf("ep0: bulk_in = ep#%d\n", ep_bulk_in);
			ep_bulk_out = usb_raw_ep_enable(fd,
						&usb_endpoint_bulk_out);
			printf("ep0: bulk_out = ep#%d\n", ep_bulk_out);

			int rv = pthread_create(&ep_bulk_in_thread, 0,
					ep_bulk_in_loop, (void *)(long)fd);
			if (rv != 0) {
				fprintf(stderr, "pthread_create(ep_bulk_in): %s\n", strerror(rv));
				exit(EXIT_FAILURE);
			}
			rv = pthread_create(&ep_bulk_out_thread, 0,
					ep_bulk_out_loop, (void *)(long)fd);
			if (rv != 0) {
				fprintf(stderr, "pthread_create(ep_bulk_out): %s\n", strerror(rv));
				exit(EXIT_FAILURE);
			}

			usb_raw_vbus_draw(fd, usb_config.bMaxPower);
			usb_raw_configure(fd);
			io->inner.length = 0;

			atomic_store(&ep_threads_en, true);

			if (!test_started) {
				test_started = true;
				rv = pthread_create(&test_tid, NULL,
							test_thread, NULL);
				if (rv != 0) {
					fprintf(stderr, "pthread_create(test): %s\n", strerror(rv));
					exit(EXIT_FAILURE);
				}
			}
			return true;
		default:
			printf("ep0: unknown standard request\n");
			return false;
		}
		break;
	default:
		printf("ep0: unknown request type\n");
		return false;
	}
}

void ep0_loop(int fd) {
	while (keep_running) {
		struct usb_raw_control_event event;
		event.inner.type   = 0;
		event.inner.length = sizeof(event.ctrl);

		int rv = ioctl(fd, USB_RAW_IOCTL_EVENT_FETCH, &event);
		if (rv < 0) {
			if (errno == EINTR && !keep_running)
				break;
			if (errno == EINTR)
				continue;
			perror("ioctl(USB_RAW_IOCTL_EVENT_FETCH)");
			exit(EXIT_FAILURE);
		}

		if (!test_started)
			log_event((struct usb_raw_event *)&event);

		if (event.inner.type == USB_RAW_EVENT_CONNECT) {
			process_eps_info(fd);
			continue;
		}

		if (event.inner.type == USB_RAW_EVENT_SUSPEND ||
		    event.inner.type == USB_RAW_EVENT_RESUME  ||
		    event.inner.type == USB_RAW_EVENT_RESET)
			continue;

		if (event.inner.type == USB_RAW_EVENT_DISCONNECT)
			break;

		if (event.inner.type != USB_RAW_EVENT_CONTROL)
			continue;

		struct usb_raw_control_io io;
		io.inner.ep     = 0;
		io.inner.flags  = 0;
		io.inner.length = 0;

		bool reply = ep0_request(fd, &event, &io);
		if (!reply) {
			if (!test_started)
				printf("ep0: stalling\n");
			usb_raw_ep0_stall(fd);
			continue;
		}

		if (event.ctrl.wLength < io.inner.length)
			io.inner.length = event.ctrl.wLength;

		if (event.ctrl.bRequestType & USB_DIR_IN) {
			int r = usb_raw_ep0_write(fd,
					(struct usb_raw_ep_io *)&io);
			if (!test_started)
				printf("ep0: transferred %d bytes (in)\n", r);
		} else {
			int r = usb_raw_ep0_read(fd,
					(struct usb_raw_ep_io *)&io);
			if (!test_started)
				printf("ep0: transferred %d bytes (out)\n", r);
		}
	}

	if (test_started)
		pthread_join(test_tid, NULL);
}

/*----------------------------------------------------------------------*/
/* Main */
/*----------------------------------------------------------------------*/

int main(int argc, char **argv) {
	const char *device = "dummy_udc.0";
	const char *driver = "dummy_udc";

	usb_setup_signals(&ep0_tid);
	// A stuck shutdown must fail even after the last log line.
	signal(SIGALRM, SIG_DFL);

	int fd = usb_raw_open();
	usb_raw_init(fd, USB_SPEED_HIGH, driver, device);
	usb_raw_run(fd);

	ep0_loop(fd);

	close(fd);

	return 0;
}
