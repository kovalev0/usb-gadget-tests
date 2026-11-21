// SPDX-License-Identifier: Apache-2.0
//
// Emulates a Belkin F5U103 USB Serial Adapter (VID: 0x050d,
// PID: 0x0103).
// This is a high-speed USB 2.0 test fixture for dummy_hcd.
// Descriptor strings, revision and packet sizes are synthetic.
// Three endpoints (bulk IN, bulk OUT, interrupt IN) are configured.
// Handles standard USB control requests (e.g., GET_DESCRIPTOR,
// SET_CONFIGURATION) and Belkin vendor requests (bRequestType = 0x40,
// bRequest = command, wValue = value, no data stage):
//   0 - baud rate divisor (230400 / baud), 1 - stop bits, 2 - data bits,
//   3 - parity, 10 - DTR, 11 - RTS, 12 - break, 16 - flow control.
//
// bcdDevice is 0x0206, so the driver applies the "bad flow control"
// quirk (no IRTS bit). The interrupt IN packets follow the 16550
// layout: byte 2 is LSR, byte 3 is MSR.
//
// Device model:
//   The emulator records the line settings sent by the driver. Data
//   sent to bulk OUT is looped back to bulk IN. On request from the
//   test thread it reports modem line changes and a line error (break,
//   overrun) in interrupt packets.
//
// Use TIOCMSET and two-line TIOCMBIS so the expected result also
// holds on kernels predating the single-line fix b6e0b3016187.
//
// The emulator exercises the belkin_sa driver via /dev/ttyUSB*:
// open(), ioctl(TCSETS) (baud rate, parity, data bits, stop bits, flow
// control, B0), ioctl(TIOCMSET/TIOCMBIS/TIOCMGET),
// ioctl(TIOCSBRK/TIOCCBRK), ioctl(TIOCGICOUNT) -> ENOTTY, write(),
// tcdrain(), read(), close().
//
// Vasiliy Kovalev <kovalev@altlinux.org>

#include "../usb_gadget_tests.h"

/*----------------------------------------------------------------------*/

static atomic_bool keep_running = ATOMIC_VAR_INIT(true);

static pthread_t ep0_tid;

/*----------------------------------------------------------------------*/

#define BELKIN_SA_SET_REQUEST_TYPE	0x40

#define BELKIN_SA_SET_BAUDRATE_REQUEST	0
#define BELKIN_SA_SET_STOP_BITS_REQUEST	1
#define BELKIN_SA_SET_DATA_BITS_REQUEST	2
#define BELKIN_SA_SET_PARITY_REQUEST	3
#define BELKIN_SA_SET_DTR_REQUEST	10
#define BELKIN_SA_SET_RTS_REQUEST	11
#define BELKIN_SA_SET_BREAK_REQUEST	12
#define BELKIN_SA_SET_FLOW_CTRL_REQUEST	16

#define BELKIN_SA_NUM_REQUESTS		17

#define BELKIN_SA_LSR_INDEX		2
#define BELKIN_SA_MSR_INDEX		3
#define BELKIN_SA_INT_SIZE		4

#define BELKIN_SA_LSR_OE		0x02
#define BELKIN_SA_LSR_BI		0x10
#define BELKIN_SA_LSR_THE		0x20
#define BELKIN_SA_LSR_TE		0x40
#define BELKIN_SA_LSR_ERR		0x80

#define BELKIN_SA_MSR_DCTS		0x01
#define BELKIN_SA_MSR_DCD		0x08
#define BELKIN_SA_MSR_CTS		0x10
#define BELKIN_SA_MSR_DSR		0x20
#define BELKIN_SA_MSR_RI		0x40
#define BELKIN_SA_MSR_CD		0x80

#define LSR_IDLE		(BELKIN_SA_LSR_THE | BELKIN_SA_LSR_TE)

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
		printf("  req = 0x%x\n", ctrl->bRequest);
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

// Last value of each vendor request (-1: never received)
static int dev_req[BELKIN_SA_NUM_REQUESTS];

// Loopback buffer: bulk OUT data waiting to be sent back via bulk IN
#define LOOPBACK_SIZE	4096

static char loopback_buf[LOOPBACK_SIZE];
static int loopback_len = 0;

// Requests from test_thread to the emulator threads
static atomic_bool req_msr_change = ATOMIC_VAR_INIT(false);
static atomic_bool req_line_error = ATOMIC_VAR_INIT(false);
static atomic_bool req_rx_data    = ATOMIC_VAR_INIT(false);

// Set by ep_int_in_loop when the line error packet has been sent
static atomic_bool line_error_sent = ATOMIC_VAR_INIT(false);

static void print_dev_state(void) {
	pthread_mutex_lock(&dev_lock);
	printf("[TEST]     device: baud div %d stop %d data %d parity %d"
		" flow %d DTR %d RTS %d break %d\n",
		dev_req[BELKIN_SA_SET_BAUDRATE_REQUEST],
		dev_req[BELKIN_SA_SET_STOP_BITS_REQUEST],
		dev_req[BELKIN_SA_SET_DATA_BITS_REQUEST],
		dev_req[BELKIN_SA_SET_PARITY_REQUEST],
		dev_req[BELKIN_SA_SET_FLOW_CTRL_REQUEST],
		dev_req[BELKIN_SA_SET_DTR_REQUEST],
		dev_req[BELKIN_SA_SET_RTS_REQUEST],
		dev_req[BELKIN_SA_SET_BREAK_REQUEST]);
	pthread_mutex_unlock(&dev_lock);
}

/*----------------------------------------------------------------------*/
/* Device file test */
/*----------------------------------------------------------------------*/

void *test_thread(void *arg) {
	char buf[64];
	int rv;

	printf("[TEST] Waiting for device...\n");

	// serial_open -> belkin_sa_open: submit interrupt URB, generic open
	// (no vendor requests, no dtr_rts callback)
	int ttyfd = usb_tty_open();
	if (ttyfd < 0) {
		printf("[TEST] ERR: ttyUSB not found\n");
		goto done;
	}
	printf("[TEST] OK: open succeeded\n");
	print_dev_state();

	// belkin_sa_set_termios: only the changed settings are sent,
	// IXON is cleared in raw mode -> flow control request
	usb_tty_set_line(ttyfd, B9600, CS8);
	print_dev_state();
	usb_tty_set_line(ttyfd, B115200, CS7 | PARENB | PARODD | CSTOPB |
								CRTSCTS);
	print_dev_state();

	// belkin_sa_set_termios: divisor clipped to 1, CMSPAR cleared
	usb_tty_set_line(ttyfd, B460800, CS8 | PARENB | CMSPAR);
	print_dev_state();
	usb_tty_set_line(ttyfd, B50, CS8);
	print_dev_state();

	// belkin_sa_set_termios: B0 drops DTR/RTS and disables flow
	// control, leaving B0 raises DTR/RTS
	usb_tty_set_line(ttyfd, B0, CS8);
	print_dev_state();
	usb_tty_set_line(ttyfd, B9600, CS8);
	print_dev_state();

	// belkin_sa_tiocmset: RTS and DTR requests (TIOCMSET sets DTR and
	// clears RTS), belkin_sa_tiocmget: cached control state
	usb_tty_set_mctrl(ttyfd, TIOCMSET, TIOCM_DTR);
	usb_tty_print_mctrl(ttyfd);
	print_dev_state();
	usb_tty_set_mctrl(ttyfd, TIOCMBIS, TIOCM_DTR | TIOCM_RTS);
	usb_tty_print_mctrl(ttyfd);
	print_dev_state();

	// belkin_sa_break_ctl
	usb_tty_break(ttyfd, true);
	print_dev_state();
	usb_tty_break(ttyfd, false);
	print_dev_state();

	// belkin_sa_read_int_callback: MSR -> control state
	atomic_store(&req_msr_change, true);
	if (usb_tty_wait_mctrl(ttyfd, TIOCM_CD, TIOCM_CD) == 0)
		printf("[TEST] OK: modem status interrupt sent\n");
	else
		printf("[TEST] ERR: timeout waiting for modem change\n");
	usb_tty_print_mctrl(ttyfd);

	// serial_get_icount: no get_icount callback
	usb_tty_check_enotty(ttyfd, TIOCGICOUNT, "TIOCGICOUNT");

	// belkin_sa_read_int_callback: LSR with break and overrun,
	// belkin_sa_process_read_urb: the next data block is flagged
	// TTY_BREAK, overrun adds a TTY_OVERRUN char (dropped by n_tty)
	atomic_store(&req_line_error, true);
	while (!atomic_load(&line_error_sent))
		usleep(1000);
	usleep(10000);
	usb_tty_set_parmrk(ttyfd, true);
	atomic_store(&req_rx_data, true);
	rv = usb_tty_read(ttyfd, buf, 6, 2000);
	if (rv == 6)
		usb_tty_print_hex("[TEST] OK: read after line error:", buf, rv);
	else
		usb_tty_print_hex("[TEST] ERR: short read:", buf, rv);
	usb_tty_set_parmrk(ttyfd, false);

	// usb_serial_generic_write, data is looped back via bulk IN
	usb_tty_loopback(ttyfd, "belkin_sa loopback");
	usb_tty_loopback_size(ttyfd, 2048);

	// belkin_sa_close: generic close, kill interrupt URB
	usb_tty_close(ttyfd);
	printf("[TEST] OK: closed\n");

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

#define USB_VENDOR		0x050d	// Belkin Components
#define USB_PRODUCT		0x0103	// F5U103 Serial Adapter

#define STRING_ID_MANUFACTURER	1
#define STRING_ID_PRODUCT	2
#define STRING_ID_SERIAL	3
#define STRING_ID_CONFIG	4
#define STRING_ID_INTERFACE	5

#define EP_MAX_PACKET_CONTROL	64
#define EP_MAX_PACKET_BULK	512
#define EP_MAX_PACKET_INT	16

#define EP_NUM_BULK_IN		0x0
#define EP_NUM_BULK_OUT		0x0
#define EP_NUM_INT_IN		0x0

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
	.bcdDevice =		__constant_cpu_to_le16(0x0206),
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
	.bNumEndpoints =	3,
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

struct usb_endpoint_descriptor usb_endpoint_int_in = {
	.bLength =		USB_DT_ENDPOINT_SIZE,
	.bDescriptorType =	USB_DT_ENDPOINT,
	.bEndpointAddress =	USB_DIR_IN | EP_NUM_INT_IN,
	.bmAttributes =		USB_ENDPOINT_XFER_INT,
	.wMaxPacketSize =	EP_MAX_PACKET_INT,
	.bInterval =		1,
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

	assert(length >= USB_DT_ENDPOINT_SIZE);
	memcpy(data, &usb_endpoint_int_in, USB_DT_ENDPOINT_SIZE);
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
	case USB_ENDPOINT_XFER_INT:
		if (!info->caps.type_int)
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
		if (assign_ep_address(&info.eps[i], &usb_endpoint_int_in))
			continue;
	}

	assert(usb_endpoint_num(&usb_endpoint_bulk_in)  != 0);
	assert(usb_endpoint_num(&usb_endpoint_bulk_out) != 0);
	assert(usb_endpoint_num(&usb_endpoint_int_in)   != 0);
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
int ep_int_in   = -1;

pthread_t ep_bulk_in_thread;
pthread_t ep_bulk_out_thread;
pthread_t ep_int_in_thread;

atomic_bool ep_threads_en = ATOMIC_VAR_INIT(false);

static bool ep_write(int fd, struct usb_raw_bulk_io *io, const char *name) {
	int rv = usb_raw_ep_write_may_fail(fd, (struct usb_raw_ep_io *)io);
	if (rv < 0 && errno == ESHUTDOWN)
		return false;
	if (rv < 0) {
		perror(name);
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

		pthread_mutex_lock(&dev_lock);
		if (loopback_len + rv <= LOOPBACK_SIZE) {
			memcpy(&loopback_buf[loopback_len], io.inner.data, rv);
			loopback_len += rv;
		}
		pthread_mutex_unlock(&dev_lock);
	}

	return NULL;
}

// ep_bulk_in_loop: sends looped back data, or a short data block
// when requested by test_thread (after a line error was reported).
void *ep_bulk_in_loop(void *arg) {
	int fd = (int)(long)arg;

	struct usb_raw_bulk_io io;
	io.inner.ep    = ep_bulk_in;
	io.inner.flags = 0;

	while (!atomic_load(&ep_threads_en))
		usleep(1000);

	while (keep_running) {
		io.inner.length = 0;

		if (atomic_exchange(&req_rx_data, false)) {
			io.inner.data[0] = 0x55;
			io.inner.data[1] = 0xaa;
			io.inner.length = 2;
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

		if (!ep_write(fd, &io, "ep_bulk_in"))
			break;
	}

	return NULL;
}

// ep_int_in_loop: sends LSR/MSR packets on request.
void *ep_int_in_loop(void *arg) {
	int fd = (int)(long)arg;

	struct usb_raw_bulk_io io;
	io.inner.ep    = ep_int_in;
	io.inner.flags = 0;

	while (!atomic_load(&ep_threads_en))
		usleep(1000);

	while (keep_running) {
		memset(io.inner.data, 0, BELKIN_SA_INT_SIZE);
		io.inner.length = 0;

		if (atomic_exchange(&req_msr_change, false)) {
			io.inner.data[BELKIN_SA_LSR_INDEX] = LSR_IDLE;
			io.inner.data[BELKIN_SA_MSR_INDEX] =
				BELKIN_SA_MSR_CTS | BELKIN_SA_MSR_DSR |
				BELKIN_SA_MSR_CD | BELKIN_SA_MSR_DCTS |
				BELKIN_SA_MSR_DCD;
			io.inner.length = BELKIN_SA_INT_SIZE;
		} else if (atomic_exchange(&req_line_error, false)) {
			io.inner.data[BELKIN_SA_LSR_INDEX] = LSR_IDLE |
				BELKIN_SA_LSR_ERR | BELKIN_SA_LSR_BI |
				BELKIN_SA_LSR_OE;
			io.inner.data[BELKIN_SA_MSR_INDEX] =
				BELKIN_SA_MSR_CTS | BELKIN_SA_MSR_DSR |
				BELKIN_SA_MSR_CD;
			io.inner.length = BELKIN_SA_INT_SIZE;
		}

		if (io.inner.length == 0) {
			usleep(1000);
			continue;
		}

		if (!ep_write(fd, &io, "ep_int_in"))
			break;

		if (io.inner.data[BELKIN_SA_LSR_INDEX] & BELKIN_SA_LSR_ERR)
			atomic_store(&line_error_sent, true);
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
			ep_int_in = usb_raw_ep_enable(fd,
						&usb_endpoint_int_in);
			printf("ep0: int_in = ep#%d\n", ep_int_in);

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
			rv = pthread_create(&ep_int_in_thread, 0,
					ep_int_in_loop, (void *)(long)fd);
			if (rv != 0) {
				fprintf(stderr, "pthread_create(ep_int_in): %s\n", strerror(rv));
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
	case USB_TYPE_VENDOR:
		// BSA_USB_CMD: command in bRequest, value in wValue
		if (event->ctrl.bRequestType != BELKIN_SA_SET_REQUEST_TYPE ||
		    event->ctrl.bRequest >= BELKIN_SA_NUM_REQUESTS)
			return false;
		pthread_mutex_lock(&dev_lock);
		dev_req[event->ctrl.bRequest] = event->ctrl.wValue;
		pthread_mutex_unlock(&dev_lock);
		io->inner.length = 0;
		return true;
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

	for (int i = 0; i < BELKIN_SA_NUM_REQUESTS; i++)
		dev_req[i] = -1;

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
