// SPDX-License-Identifier: Apache-2.0
//
// Emulates a Magic Control Technology U232 USB-to-Serial adapter
// (VID: 0x0711, PID: 0x0210).
// This is a high-speed USB 2.0 test fixture for dummy_hcd.
// Descriptor strings, revision and packet sizes are synthetic.
// Three endpoints are configured: interrupt IN for the status (2 byte
// packets: MSR, LSR), a second interrupt IN for the received data
// (the device has no bulk IN endpoint) and bulk OUT.
// Handles standard USB control requests (e.g., GET_DESCRIPTOR,
// SET_CONFIGURATION) and MCT U232 vendor requests (bRequestType = 0x40
// with data stage for writes, 0xc0 for reads):
//   5 - SET_BAUD_RATE (4 bytes LE: 115200 / baud)
//   7 - SET_LINE_CTRL (1 byte LCR)
//   10 - SET_MODEM_CTRL (1 byte MCR: 0x08 | DTR 0x01 | RTS 0x02)
//   11 - unknown, always 0 after a baud rate change
//   12 - SET_CTS (1 byte: hardware flow control)
//   2 - GET_MODEM_STAT (1 byte MSR)
//
// Device model:
//   The emulator records the line settings sent by the driver. Data
//   sent to bulk OUT is looped back on the data interrupt endpoint. The
//   data is only sent while RTS is set, so with CRTSCTS the device
//   stops when mct_u232_throttle() drops RTS and continues after
//   mct_u232_unthrottle(). On request from the test thread the modem
//   line changes are reported on the status interrupt endpoint.
//
// B0 is not tested: mct_u232_set_baud_rate() stores the 9600 fallback
// for unsupported rates in termios also for B0, so the next
// set_termios() does not see the transition from B0 and DTR/RTS are
// not raised again.
//
// The emulator exercises the mct_u232 driver via /dev/ttyUSB*:
// open(), ioctl(TCSETS) (baud rate, LCR, CRTSCTS),
// ioctl(TIOCMBIS/TIOCMBIC/TIOCMGET), ioctl(TIOCSBRK/TIOCCBRK),
// ioctl(TIOCGICOUNT), write(), tcdrain(), read(), close().
//
// Vasiliy Kovalev <kovalev@altlinux.org>

#include "../usb_gadget_tests.h"

/*----------------------------------------------------------------------*/

static atomic_bool keep_running = ATOMIC_VAR_INIT(true);

static pthread_t ep0_tid;

/*----------------------------------------------------------------------*/

#define MCT_U232_SET_REQUEST_TYPE	0x40
#define MCT_U232_GET_REQUEST_TYPE	0xc0

#define MCT_U232_GET_MODEM_STAT_REQUEST	2
#define MCT_U232_SET_BAUD_RATE_REQUEST	5
#define MCT_U232_SET_LINE_CTRL_REQUEST	7
#define MCT_U232_SET_MODEM_CTRL_REQUEST	10
#define MCT_U232_SET_UNKNOWN1_REQUEST	11
#define MCT_U232_SET_CTS_REQUEST	12

#define MCT_U232_MCR_RTS		0x02

#define MCT_U232_MSR_CD			0x80
#define MCT_U232_MSR_DSR		0x20
#define MCT_U232_MSR_CTS		0x10
#define MCT_U232_MSR_DCD		0x08
#define MCT_U232_MSR_DCTS		0x01

#define MCT_U232_LSR_TEMT		0x40
#define MCT_U232_LSR_THRE		0x20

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
		printf("  req = %d\n", ctrl->bRequest);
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

static int dev_divisor = -1;
static int dev_lcr = -1;
static int dev_mcr = 0;
static int dev_unknown1 = -1;
static int dev_cts = -1;
static int dev_msr_reads = 0;
static int dev_rts_drops = 0;
static unsigned char dev_msr = MCT_U232_MSR_CTS | MCT_U232_MSR_DSR;

// Loopback buffer: bulk OUT data waiting to be sent back
#define LOOPBACK_SIZE	4096

static char loopback_buf[LOOPBACK_SIZE];
static int loopback_len = 0;

// Requests from test_thread to the emulator threads
static atomic_bool req_msr_change = ATOMIC_VAR_INIT(false);
static atomic_int  req_rx_size    = ATOMIC_VAR_INIT(0);

// Control requests fetched and completely handled by ep0_loop.
// The host may see a control OUT transfer completed before ep0_loop
// has handled the data stage, so the test waits until both are equal.
static atomic_int ep0_fetched = ATOMIC_VAR_INIT(0);
static atomic_int ep0_handled = ATOMIC_VAR_INIT(0);

static void wait_ep0_idle(void) {
	while (atomic_load(&ep0_fetched) != atomic_load(&ep0_handled))
		usleep(1000);
}

static void print_dev_state(void) {
	wait_ep0_idle();

	pthread_mutex_lock(&dev_lock);
	printf("[TEST]     device: divisor %d LCR 0x%02x MCR 0x%02x"
		" unknown1 %d CTS flow %d, MSR reads %d\n", dev_divisor,
		dev_lcr, dev_mcr, dev_unknown1, dev_cts, dev_msr_reads);
	pthread_mutex_unlock(&dev_lock);
}

/*----------------------------------------------------------------------*/
/* Device file test */
/*----------------------------------------------------------------------*/

void *test_thread(void *arg) {
	struct serial_icounter_struct icount;

	printf("[TEST] Waiting for device...\n");

	// serial_open -> mct_u232_open: SET_MODEM_CTRL (DTR, RTS),
	// SET_LINE_CTRL (8N1), GET_MODEM_STAT, submit both interrupt URBs;
	// mct_u232_dtr_rts(1)
	int ttyfd = usb_tty_open();
	if (ttyfd < 0) {
		printf("[TEST] ERR: ttyUSB not found\n");
		goto done;
	}
	printf("[TEST] OK: open succeeded\n");
	print_dev_state();
	usb_tty_print_mctrl(ttyfd);

	// mct_u232_set_termios -> mct_u232_set_baud_rate: divisor,
	// two extra requests, then LCR
	usb_tty_set_line(ttyfd, B9600, CS8);
	print_dev_state();
	usb_tty_set_line(ttyfd, B57600, CS7 | PARENB | CSTOPB | CRTSCTS);
	print_dev_state();

	// mct_u232_calculate_baud_rate: unsupported rate -> 9600,
	// CMSPAR is cleared
	usb_tty_set_line(ttyfd, B230400, CS8);
	print_dev_state();
	usb_tty_set_line(ttyfd, B300, CS5 | PARENB | PARODD | CMSPAR);
	print_dev_state();

	usb_tty_set_line(ttyfd, B9600, CS8);
	print_dev_state();

	// mct_u232_tiocmset/mct_u232_tiocmget
	usb_tty_set_mctrl(ttyfd, TIOCMBIC, TIOCM_RTS);
	usb_tty_print_mctrl(ttyfd);
	print_dev_state();
	usb_tty_set_mctrl(ttyfd, TIOCMBIS, TIOCM_RTS);
	usb_tty_print_mctrl(ttyfd);

	// mct_u232_break_ctl: LCR break bit
	usb_tty_break(ttyfd, true);
	print_dev_state();
	usb_tty_break(ttyfd, false);
	print_dev_state();

	// mct_u232_read_int_callback: status packet (MSR, LSR) updates
	// the modem lines and the counters
	atomic_store(&req_msr_change, true);
	for (int i = 0; ; i++) {
		if (usb_tty_get_icount(ttyfd, &icount) == 0 && icount.dcd) {
			printf("[TEST] OK: modem status interrupt sent\n");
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

	// usb_serial_generic_write, data comes back on the second
	// interrupt IN endpoint (handled in mct_u232_read_int_callback)
	usb_tty_loopback(ttyfd, "mct_u232 loopback");
	usb_tty_loopback_size(ttyfd, 2048);

	// mct_u232_throttle/mct_u232_unthrottle: with CRTSCTS RTS is
	// dropped while the n_tty buffer is full, the device pauses
	usb_tty_set_line(ttyfd, B57600, CS8 | CRTSCTS);
	tcflush(ttyfd, TCIOFLUSH);
	atomic_store(&req_rx_size, 8192);
	usleep(500000);
	usb_tty_read_pattern(ttyfd, 8192);
	wait_ep0_idle();
	pthread_mutex_lock(&dev_lock);
	printf("[TEST]     device: RTS dropped by throttle: %s, MCR 0x%02x\n",
		dev_rts_drops ? "yes" : "no", dev_mcr);
	pthread_mutex_unlock(&dev_lock);

	// mct_u232_dtr_rts(0), mct_u232_close: kill URBs, generic close
	usb_tty_close(ttyfd);
	printf("[TEST] OK: closed\n");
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

#define USB_VENDOR		0x0711	// Magic Control Technology Corp.
#define USB_PRODUCT		0x0210	// MCT-232 Serial Port

#define STRING_ID_MANUFACTURER	1
#define STRING_ID_PRODUCT	2
#define STRING_ID_SERIAL	3
#define STRING_ID_CONFIG	4
#define STRING_ID_INTERFACE	5

#define EP_MAX_PACKET_CONTROL	64
#define EP_MAX_PACKET_BULK	512
#define EP_MAX_PACKET_STATUS	2	// MSR, LSR
#define EP_MAX_PACKET_DATA	64

#define EP_NUM_INT_STATUS	0x0
#define EP_NUM_INT_DATA		0x0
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
	.bcdDevice =		__constant_cpu_to_le16(0x0102),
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

// First interrupt IN: status, port[0]->interrupt_in_urb
struct usb_endpoint_descriptor usb_endpoint_int_status = {
	.bLength =		USB_DT_ENDPOINT_SIZE,
	.bDescriptorType =	USB_DT_ENDPOINT,
	.bEndpointAddress =	USB_DIR_IN | EP_NUM_INT_STATUS,
	.bmAttributes =		USB_ENDPOINT_XFER_INT,
	.wMaxPacketSize =	EP_MAX_PACKET_STATUS,
	.bInterval =		1,
};

// Second interrupt IN: data, port[1]->interrupt_in_urb
struct usb_endpoint_descriptor usb_endpoint_int_data = {
	.bLength =		USB_DT_ENDPOINT_SIZE,
	.bDescriptorType =	USB_DT_ENDPOINT,
	.bEndpointAddress =	USB_DIR_IN | EP_NUM_INT_DATA,
	.bmAttributes =		USB_ENDPOINT_XFER_INT,
	.wMaxPacketSize =	EP_MAX_PACKET_DATA,
	.bInterval =		1,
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
	memcpy(data, &usb_endpoint_int_status, USB_DT_ENDPOINT_SIZE);
	data += USB_DT_ENDPOINT_SIZE;
	total_length += USB_DT_ENDPOINT_SIZE;

	assert(length >= USB_DT_ENDPOINT_SIZE);
	memcpy(data, &usb_endpoint_int_data, USB_DT_ENDPOINT_SIZE);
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
		if (assign_ep_address(&info.eps[i], &usb_endpoint_int_status))
			continue;
		if (assign_ep_address(&info.eps[i], &usb_endpoint_int_data))
			continue;
		if (assign_ep_address(&info.eps[i], &usb_endpoint_bulk_out))
			continue;
	}

	assert(usb_endpoint_num(&usb_endpoint_int_status) != 0);
	assert(usb_endpoint_num(&usb_endpoint_int_data)   != 0);
	assert(usb_endpoint_num(&usb_endpoint_bulk_out)   != 0);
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

int ep_int_status = -1;
int ep_int_data   = -1;
int ep_bulk_out   = -1;

pthread_t ep_int_status_thread;
pthread_t ep_int_data_thread;
pthread_t ep_bulk_out_thread;

atomic_bool ep_threads_en = ATOMIC_VAR_INIT(false);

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

// ep_int_data_loop: sends the received data (looped back data or
// usb_tty_pattern() requested by test_thread) while RTS is set.
void *ep_int_data_loop(void *arg) {
	int fd = (int)(long)arg;
	int rx_offset = 0;

	struct usb_raw_bulk_io io;
	io.inner.ep    = ep_int_data;
	io.inner.flags = 0;

	while (!atomic_load(&ep_threads_en))
		usleep(1000);

	while (keep_running) {
		io.inner.length = 0;

		pthread_mutex_lock(&dev_lock);
		bool rts = dev_mcr & MCT_U232_MCR_RTS;
		pthread_mutex_unlock(&dev_lock);

		int rx_size = atomic_load(&req_rx_size);
		if (rts && rx_size > 0) {
			int len = rx_size - rx_offset;

			if (len > EP_MAX_PACKET_DATA)
				len = EP_MAX_PACKET_DATA;
			usb_tty_pattern(io.data, len, rx_offset);
			io.inner.length = len;
			rx_offset += len;
			if (rx_offset >= rx_size) {
				atomic_store(&req_rx_size, 0);
				rx_offset = 0;
			}
		} else if (rts) {
			pthread_mutex_lock(&dev_lock);
			if (loopback_len > 0) {
				int len = loopback_len;

				if (len > EP_MAX_PACKET_DATA)
					len = EP_MAX_PACKET_DATA;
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

// ep_int_status_loop: sends a status packet on request.
void *ep_int_status_loop(void *arg) {
	int fd = (int)(long)arg;

	struct usb_raw_bulk_io io;
	io.inner.ep    = ep_int_status;
	io.inner.flags = 0;

	while (!atomic_load(&ep_threads_en))
		usleep(1000);

	while (keep_running) {
		if (!atomic_exchange(&req_msr_change, false)) {
			usleep(1000);
			continue;
		}

		// CTS dropped, CD raised
		pthread_mutex_lock(&dev_lock);
		dev_msr = MCT_U232_MSR_DSR | MCT_U232_MSR_CD;
		pthread_mutex_unlock(&dev_lock);

		io.inner.data[0] = MCT_U232_MSR_DSR | MCT_U232_MSR_CD |
				MCT_U232_MSR_DCTS | MCT_U232_MSR_DCD;
		io.inner.data[1] = MCT_U232_LSR_TEMT | MCT_U232_LSR_THRE;
		io.inner.length = EP_MAX_PACKET_STATUS;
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
			ep_int_status = usb_raw_ep_enable(fd,
						&usb_endpoint_int_status);
			printf("ep0: int_status = ep#%d\n", ep_int_status);
			ep_int_data = usb_raw_ep_enable(fd,
						&usb_endpoint_int_data);
			printf("ep0: int_data = ep#%d\n", ep_int_data);
			ep_bulk_out = usb_raw_ep_enable(fd,
						&usb_endpoint_bulk_out);
			printf("ep0: bulk_out = ep#%d\n", ep_bulk_out);

			int rv = pthread_create(&ep_int_status_thread, 0,
					ep_int_status_loop, (void *)(long)fd);
			if (rv != 0) {
				fprintf(stderr, "pthread_create(ep_int_status): %s\n", strerror(rv));
				exit(EXIT_FAILURE);
			}
			rv = pthread_create(&ep_int_data_thread, 0,
					ep_int_data_loop, (void *)(long)fd);
			if (rv != 0) {
				fprintf(stderr, "pthread_create(ep_int_data): %s\n", strerror(rv));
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
	case USB_TYPE_VENDOR:
		if (event->ctrl.bRequestType == MCT_U232_GET_REQUEST_TYPE &&
		    event->ctrl.bRequest == MCT_U232_GET_MODEM_STAT_REQUEST) {
			// mct_u232_get_modem_stat: one byte
			pthread_mutex_lock(&dev_lock);
			io->data[0] = dev_msr;
			dev_msr_reads++;
			pthread_mutex_unlock(&dev_lock);
			io->inner.length = 1;
			return true;
		}
		if (event->ctrl.bRequestType != MCT_U232_SET_REQUEST_TYPE)
			return false;
		switch (event->ctrl.bRequest) {
		case MCT_U232_SET_BAUD_RATE_REQUEST:
		case MCT_U232_SET_LINE_CTRL_REQUEST:
		case MCT_U232_SET_MODEM_CTRL_REQUEST:
		case MCT_U232_SET_UNKNOWN1_REQUEST:
		case MCT_U232_SET_CTS_REQUEST:
			// the value is in the data stage: ep0_data_out()
			io->inner.length = event->ctrl.wLength;
			return true;
		default:
			return false;
		}
	default:
		printf("ep0: unknown request type\n");
		return false;
	}
}

// Handles the data stage of the vendor OUT requests
void ep0_data_out(struct usb_raw_control_event *event,
				struct usb_raw_control_io *io, int len) {
	unsigned char *data = (unsigned char *)io->data;

	if (event->ctrl.bRequestType != MCT_U232_SET_REQUEST_TYPE || len < 1)
		return;

	pthread_mutex_lock(&dev_lock);
	switch (event->ctrl.bRequest) {
	case MCT_U232_SET_BAUD_RATE_REQUEST:
		if (len >= 4)
			dev_divisor = data[0] | (data[1] << 8) |
					(data[2] << 16) | (data[3] << 24);
		break;
	case MCT_U232_SET_LINE_CTRL_REQUEST:
		dev_lcr = data[0];
		break;
	case MCT_U232_SET_MODEM_CTRL_REQUEST:
		if ((dev_mcr & MCT_U232_MCR_RTS) &&
		    !(data[0] & MCT_U232_MCR_RTS) && dev_cts == 1)
			dev_rts_drops++;
		dev_mcr = data[0];
		break;
	case MCT_U232_SET_UNKNOWN1_REQUEST:
		dev_unknown1 = data[0];
		break;
	case MCT_U232_SET_CTS_REQUEST:
		dev_cts = data[0];
		break;
	}
	pthread_mutex_unlock(&dev_lock);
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

		atomic_fetch_add(&ep0_fetched, 1);

		struct usb_raw_control_io io;
		io.inner.ep     = 0;
		io.inner.flags  = 0;
		io.inner.length = 0;

		bool reply = ep0_request(fd, &event, &io);
		if (!reply) {
			if (!test_started)
				printf("ep0: stalling\n");
			usb_raw_ep0_stall(fd);
			atomic_fetch_add(&ep0_handled, 1);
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
			ep0_data_out(&event, &io, r);
		}

		atomic_fetch_add(&ep0_handled, 1);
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
