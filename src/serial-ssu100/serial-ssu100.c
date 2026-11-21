// SPDX-License-Identifier: Apache-2.0
//
// Emulates a Quatech SSU-100 USB-to-Serial adapter (VID: 0x061d,
// PID: 0xc020).
// This is a high-speed USB 2.0 test fixture for dummy_hcd.
// Descriptor strings, revision and packet sizes are synthetic.
// One interface with bulk IN and bulk OUT endpoints is configured.
// Handles standard USB control requests (e.g., GET_DESCRIPTOR,
// SET_CONFIGURATION) and Quatech vendor requests (bRequestType = 0x40
// for writes, 0xc0 for reads, the values are passed in wValue/wIndex):
//   0xc2 - QT_SET_GET_DEVICE, device configuration (3 bytes on read)
//   0xcc - QT_GET_SET_PREBUF_TRIG_LVL
//   0xcd - QT_SET_ATF
//   0xca - QT_OPEN_CLOSE_CHANNEL (read: LSR, MSR)
//   0xc1 - QT_GET_SET_UART, wValue = divisor, wIndex = LCR << 8
//   0xc5 - QT_HW_FLOW_CONTROL_MASK
//   0xc6 - QT_SW_FLOW_CONTROL_MASK, wValue = START << 8 | STOP
//   0xc0 - QT_SET_GET_REGISTER (write: wValue = value << 8 | register)
//
// Data format:
//   Bulk IN packets may start with a status escape: 0x1b 0x1b 0x00 LSR
//   or 0x1b 0x1b 0x01 MSR, followed by the data.
//
// Device model:
//   Data sent to bulk OUT is looped back to bulk IN. On request from
//   the test thread the emulator sends an MSR status packet and an LSR
//   status with line errors followed by two chars.
//
// The test uses only the line settings the driver handles and rates
// below 65536: older kernels (6.12.56, for example) keep the rate in a
// u16 variable in ssu100_set_termios() (115200 gives divisor 9 instead
// of 4), CSTOPB and CMSPAR are not handled. update_mctrl() writes only
// the bits being set, so DTR and RTS are always cleared together.
//
// The emulator exercises the ssu100 driver via /dev/ttyUSB*:
// open(), ioctl(TCSETS) (divisor, LCR, hardware/software flow control),
// ioctl(TIOCMBIS/TIOCMBIC/TIOCMGET), ioctl(TIOCSBRK) -> ENOTTY,
// ioctl(TIOCGICOUNT), write(), tcdrain(), read(), close().
//
// Vasiliy Kovalev <kovalev@altlinux.org>

#include "../usb_gadget_tests.h"

/*----------------------------------------------------------------------*/

static atomic_bool keep_running = ATOMIC_VAR_INIT(true);

static pthread_t ep0_tid;

/*----------------------------------------------------------------------*/

#define QT_REQ_WRITE			0x40
#define QT_REQ_READ			0xc0

#define QT_OPEN_CLOSE_CHANNEL		0xca
#define QT_SET_GET_DEVICE		0xc2
#define QT_SET_GET_REGISTER		0xc0
#define QT_GET_SET_PREBUF_TRIG_LVL	0xcc
#define QT_SET_ATF			0xcd
#define QT_GET_SET_UART			0xc1
#define QT_HW_FLOW_CONTROL_MASK		0xc5
#define QT_SW_FLOW_CONTROL_MASK		0xc6

#define UART_MCR			4
#define UART_MSR			6

#define UART_MCR_DTR			0x01
#define UART_MCR_RTS			0x02

#define UART_LSR_TEMT			0x40
#define UART_LSR_THRE			0x20
#define UART_LSR_BI			0x10
#define UART_LSR_FE			0x08
#define UART_LSR_PE			0x04
#define UART_LSR_OE			0x02

#define UART_MSR_DCD			0x80
#define UART_MSR_RI			0x40
#define UART_MSR_DSR			0x20
#define UART_MSR_CTS			0x10
#define UART_MSR_DDCD			0x08
#define UART_MSR_TERI			0x04
#define UART_MSR_DDSR			0x02
#define UART_MSR_DCTS			0x01

#define QT_ESCAPE			0x1b
#define QT_STATUS_LSR			0x00
#define QT_STATUS_MSR			0x01

#define LSR_IDLE			(UART_LSR_TEMT | UART_LSR_THRE)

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
	case USB_TYPE_VENDOR:
		printf("  type = USB_TYPE_VENDOR\n");
		switch (ctrl->bRequest) {
		case QT_OPEN_CLOSE_CHANNEL:
			printf("  req = QT_OPEN_CLOSE_CHANNEL\n");
			break;
		case QT_SET_GET_DEVICE:
			printf("  req = QT_SET_GET_DEVICE\n");
			break;
		case QT_SET_GET_REGISTER:
			printf("  req = QT_SET_GET_REGISTER\n");
			break;
		case QT_GET_SET_PREBUF_TRIG_LVL:
			printf("  req = QT_GET_SET_PREBUF_TRIG_LVL\n");
			break;
		case QT_SET_ATF:
			printf("  req = QT_SET_ATF\n");
			break;
		case QT_GET_SET_UART:
			printf("  req = QT_GET_SET_UART\n");
			break;
		case QT_HW_FLOW_CONTROL_MASK:
			printf("  req = QT_HW_FLOW_CONTROL_MASK\n");
			break;
		case QT_SW_FLOW_CONTROL_MASK:
			printf("  req = QT_SW_FLOW_CONTROL_MASK\n");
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

// Device configuration (QT_SET_GET_DEVICE), FULLPWRBIT set at power-up
static unsigned char dev_config[3] = { 0x81, 0x80, 0x00 };
static int dev_prebuf = -1;
static int dev_atf = -1;
static int dev_divisor = -1;
static int dev_lcr = -1;
static int dev_hw_flow = -1;
static int dev_sw_flow = -1;
static int dev_open_chan = 0;
static unsigned char dev_mcr = 0;
static int dev_mcr_writes = 0;
static unsigned char dev_msr = UART_MSR_CTS | UART_MSR_DSR;

// Loopback buffer: bulk OUT data waiting to be sent back via bulk IN
#define LOOPBACK_SIZE	4096

static char loopback_buf[LOOPBACK_SIZE];
static int loopback_len = 0;

// Requests from test_thread to ep_bulk_in_loop
static atomic_bool req_msr_change = ATOMIC_VAR_INIT(false);
static atomic_bool req_line_error = ATOMIC_VAR_INIT(false);

static void print_dev_state(void) {
	pthread_mutex_lock(&dev_lock);
	printf("[TEST]     device: config %02x %02x, open channel %d,"
		" prebuf %d, ATF %d\n", dev_config[0], dev_config[1],
		dev_open_chan, dev_prebuf, dev_atf);
	pthread_mutex_unlock(&dev_lock);
}

static void print_dev_uart(void) {
	pthread_mutex_lock(&dev_lock);
	printf("[TEST]     device: divisor %d LCR 0x%02x HW flow 0x%04x"
		" SW flow 0x%04x MCR 0x%02x (writes %d)\n", dev_divisor,
		dev_lcr, dev_hw_flow, dev_sw_flow, dev_mcr, dev_mcr_writes);
	pthread_mutex_unlock(&dev_lock);
}

/*----------------------------------------------------------------------*/
/* Device file test */
/*----------------------------------------------------------------------*/

void *test_thread(void *arg) {
	struct serial_icounter_struct icount;
	char buf[64];
	int rv;

	printf("[TEST] Waiting for device...\n");

	// ssu100_attach -> ssu100_initdevice: device configuration,
	// serial_open -> ssu100_open: QT_OPEN_CLOSE_CHANNEL, 9600,
	// ssu100_set_termios, generic open; ssu100_dtr_rts(1)
	int ttyfd = usb_tty_open();
	if (ttyfd < 0) {
		printf("[TEST] ERR: ttyUSB not found\n");
		goto done;
	}
	printf("[TEST] OK: open succeeded\n");
	print_dev_state();
	print_dev_uart();

	// ssu100_set_termios: SW flow control is off in raw mode
	usb_tty_set_line(ttyfd, B9600, CS8);
	print_dev_uart();

	// ssu100_set_termios: divisor = 460800 / baud, LCR, CRTSCTS
	usb_tty_set_line(ttyfd, B57600, CS7 | PARENB);
	print_dev_uart();
	usb_tty_set_line(ttyfd, B38400, CS8 | PARENB | PARODD | CRTSCTS);
	print_dev_uart();
	usb_tty_set_line(ttyfd, B110, CS5 | PARENB | PARODD);
	print_dev_uart();

	// ssu100_set_termios: B0 -> 9600
	usb_tty_set_line(ttyfd, B0, CS8);
	print_dev_uart();
	usb_tty_set_line(ttyfd, B9600, CS8);

	// ssu100_tiocmget: MCR and MSR registers
	usb_tty_print_mctrl(ttyfd);

	// ssu100_tiocmset -> update_mctrl: only the bits being set are
	// written to MCR, OUT1 alone does not change MCR
	usb_tty_set_mctrl(ttyfd, TIOCMBIC, TIOCM_DTR | TIOCM_RTS);
	usb_tty_print_mctrl(ttyfd);
	usb_tty_set_mctrl(ttyfd, TIOCMBIS, TIOCM_DTR | TIOCM_RTS);
	usb_tty_set_mctrl(ttyfd, TIOCMBIS, TIOCM_OUT1);
	usb_tty_print_mctrl(ttyfd);
	print_dev_uart();

	// serial_break: no break_ctl callback
	usb_tty_check_enotty(ttyfd, TIOCSBRK, "TIOCSBRK");

	// ssu100_process_read_urb -> ssu100_update_msr: status-only
	// packet with MSR deltas
	atomic_store(&req_msr_change, true);
	for (int i = 0; ; i++) {
		if (usb_tty_get_icount(ttyfd, &icount) == 0 && icount.dcd) {
			printf("[TEST] OK: MSR status sent\n");
			break;
		}
		if (i == 200) {
			printf("[TEST] ERR: timeout waiting for dcd counter\n");
			break;
		}
		usleep(10000);
	}
	usb_tty_print_mctrl(ttyfd);
	usb_tty_print_icount(ttyfd);

	// ssu100_process_read_urb -> ssu100_update_lsr: LSR status with
	// all error bits and two chars: TTY_BREAK for both, OE adds
	// a TTY_OVERRUN char which n_tty drops
	usb_tty_set_parmrk(ttyfd, true);
	atomic_store(&req_line_error, true);
	rv = usb_tty_read(ttyfd, buf, 6, 2000);
	if (rv == 6)
		usb_tty_print_hex("[TEST] OK: read after line errors:", buf, rv);
	else
		usb_tty_print_hex("[TEST] ERR: short read:", buf, rv);
	usb_tty_set_parmrk(ttyfd, false);
	usb_tty_print_icount(ttyfd);

	// usb_serial_generic_write/ssu100_process_read_urb: loopback
	usb_tty_loopback(ttyfd, "ssu100 loopback");
	usb_tty_loopback_size(ttyfd, 2048);

	// ssu100_dtr_rts(0): MCR = 0, generic close
	usb_tty_close(ttyfd);
	printf("[TEST] OK: closed\n");
	print_dev_uart();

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

#define USB_VENDOR		0x061d	// Quatech, Inc.
#define USB_PRODUCT		0xc020	// SSU-100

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
#define BULK_BUF	512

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

atomic_bool ep_bulk_threads_en = ATOMIC_VAR_INIT(false);

static bool ep_write(int fd, struct usb_raw_bulk_io *io) {
	int rv = usb_raw_ep_write_may_fail(fd, (struct usb_raw_ep_io *)io);
	if (rv < 0 && errno == ESHUTDOWN)
		return false;
	if (rv < 0) {
		perror("usb_raw_ep_write_may_fail()");
		exit(EXIT_FAILURE);
	}
	return true;
}

// ep_bulk_out_loop: receives data written to the tty and queues it
// for the loopback.
void *ep_bulk_out_loop(void *arg) {
	int fd = (int)(long)arg;

	struct usb_raw_bulk_io io;
	io.inner.ep    = ep_bulk_out;
	io.inner.flags = 0;

	while (!atomic_load(&ep_bulk_threads_en))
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

		pthread_mutex_lock(&dev_lock);
		if (loopback_len + rv <= LOOPBACK_SIZE) {
			memcpy(&loopback_buf[loopback_len], io.inner.data, rv);
			loopback_len += rv;
		}
		pthread_mutex_unlock(&dev_lock);
	}

	return NULL;
}

// ep_bulk_in_loop: sends status packets requested by test_thread and
// the looped back data.
void *ep_bulk_in_loop(void *arg) {
	int fd = (int)(long)arg;

	struct usb_raw_bulk_io io;
	io.inner.ep    = ep_bulk_in;
	io.inner.flags = 0;

	while (!atomic_load(&ep_bulk_threads_en))
		usleep(1000);

	while (keep_running) {
		io.inner.length = 0;

		if (atomic_exchange(&req_msr_change, false)) {
			// CTS dropped, DCD raised, RI pulse ended
			pthread_mutex_lock(&dev_lock);
			dev_msr = UART_MSR_DSR | UART_MSR_DCD;
			pthread_mutex_unlock(&dev_lock);

			io.inner.data[0] = QT_ESCAPE;
			io.inner.data[1] = QT_ESCAPE;
			io.inner.data[2] = QT_STATUS_MSR;
			io.inner.data[3] = UART_MSR_DSR | UART_MSR_DCD |
					UART_MSR_DCTS | UART_MSR_DDCD |
					UART_MSR_TERI;
			io.inner.length = 4;
		} else if (atomic_exchange(&req_line_error, false)) {
			io.inner.data[0] = QT_ESCAPE;
			io.inner.data[1] = QT_ESCAPE;
			io.inner.data[2] = QT_STATUS_LSR;
			io.inner.data[3] = LSR_IDLE | UART_LSR_BI |
					UART_LSR_PE | UART_LSR_FE |
					UART_LSR_OE;
			io.inner.data[4] = 'x';
			io.inner.data[5] = 'y';
			io.inner.length = 6;
		} else {
			pthread_mutex_lock(&dev_lock);
			if (loopback_len > 0) {
				int len = loopback_len;

				if (len > BULK_BUF)
					len = BULK_BUF;
				memcpy(io.inner.data, loopback_buf, len);
				memmove(loopback_buf, &loopback_buf[len],
							loopback_len - len);
				loopback_len -= len;
				io.inner.length = len;
			}
			pthread_mutex_unlock(&dev_lock);
		}

		if (io.inner.length == 0) {
			usleep(1000);
			continue;
		}

		if (!ep_write(fd, &io))
			break;
	}

	return NULL;
}

/*----------------------------------------------------------------------*/
/* EP0 */
/*----------------------------------------------------------------------*/

pthread_t test_tid;
static bool test_started = false;

// Vendor OUT requests: the values are in wValue/wIndex
static bool qt_write(struct usb_ctrlrequest *ctrl) {
	bool ok = true;

	pthread_mutex_lock(&dev_lock);
	switch (ctrl->bRequest) {
	case QT_SET_GET_DEVICE:
		dev_config[0] = ctrl->wValue & 0xff;
		dev_config[1] = ctrl->wValue >> 8;
		break;
	case QT_GET_SET_PREBUF_TRIG_LVL:
		dev_prebuf = ctrl->wValue;
		break;
	case QT_SET_ATF:
		dev_atf = ctrl->wValue;
		break;
	case QT_GET_SET_UART:
		dev_divisor = ctrl->wValue;
		dev_lcr = ctrl->wIndex >> 8;
		break;
	case QT_HW_FLOW_CONTROL_MASK:
		dev_hw_flow = ctrl->wValue;
		break;
	case QT_SW_FLOW_CONTROL_MASK:
		dev_sw_flow = ctrl->wValue;
		break;
	case QT_SET_GET_REGISTER:
		// ssu100_setregister: wValue = value << 8 | register
		if ((ctrl->wValue & 0xff) == UART_MCR) {
			dev_mcr = ctrl->wValue >> 8;
			dev_mcr_writes++;
		}
		break;
	default:
		ok = false;
		break;
	}
	pthread_mutex_unlock(&dev_lock);

	return ok;
}

// Vendor IN requests
static int qt_read(struct usb_ctrlrequest *ctrl, char *data) {
	int len = -1;

	pthread_mutex_lock(&dev_lock);
	switch (ctrl->bRequest) {
	case QT_SET_GET_DEVICE:
		memcpy(data, dev_config, 3);
		len = 3;
		break;
	case QT_OPEN_CLOSE_CHANNEL:
		// ssu100_open: wValue = 1, current LSR and MSR
		dev_open_chan = ctrl->wValue;
		data[0] = LSR_IDLE;
		data[1] = dev_msr;
		len = 2;
		break;
	case QT_SET_GET_REGISTER:
		// ssu100_getregister: wValue = register
		if (ctrl->wValue == UART_MCR)
			data[0] = dev_mcr;
		else if (ctrl->wValue == UART_MSR)
			data[0] = dev_msr;
		else
			data[0] = 0;
		len = 1;
		break;
	}
	pthread_mutex_unlock(&dev_lock);

	return len;
}

bool ep0_request(int fd, struct usb_raw_control_event *event,
				struct usb_raw_control_io *io) {
	switch (event->ctrl.bRequestType & USB_TYPE_MASK) {
	case USB_TYPE_STANDARD:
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

			atomic_store(&ep_bulk_threads_en, true);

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
	case USB_TYPE_VENDOR:
		if (event->ctrl.bRequestType == QT_REQ_WRITE) {
			io->inner.length = 0;
			return qt_write(&event->ctrl);
		}
		if (event->ctrl.bRequestType == QT_REQ_READ) {
			int len = qt_read(&event->ctrl, &io->data[0]);

			if (len < 0)
				return false;
			io->inner.length = len;
			return true;
		}
		return false;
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
