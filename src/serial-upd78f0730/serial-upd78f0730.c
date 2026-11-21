// SPDX-License-Identifier: Apache-2.0
//
// Emulates a Renesas V850ESJX3-STICK uPD78F0730 USB-to-Serial converter
// (VID: 0x0409, PID: 0x0063).
// This is a high-speed USB 2.0 test fixture for dummy_hcd.
// Descriptor strings, revision and packet sizes are synthetic.
// One interface with bulk IN and bulk OUT endpoints is configured.
// Handles standard USB control requests (e.g., GET_DESCRIPTOR,
// SET_CONFIGURATION) and the uPD78F0730 vendor request (bRequest = 0x00,
// bRequestType = 0x40). The command is in the data stage, the first
// byte is the opcode:
//   0x00 - LINE_CONTROL: baud rate (32 bit LE), parameters
//   0x01 - SET_DTR_RTS: RTS 0x01, DTR 0x02, BREAK 0x04
//   0x03 - OPEN_CLOSE: port state
//
// Device model:
//   The emulator records the commands sent by the driver. Data sent to
//   bulk OUT is looped back to bulk IN.
//
// The emulator exercises the upd78f0730 driver via /dev/ttyUSB*:
// open(), ioctl(TCSETS) (supported and unsupported settings are reported
// back in termios), ioctl(TIOCMBIS/TIOCMBIC/TIOCMGET),
// ioctl(TIOCSBRK/TIOCCBRK), ioctl(TIOCGICOUNT) -> ENOTTY, write(),
// tcdrain(), read(), close().
//
// Vasiliy Kovalev <kovalev@altlinux.org>

#include "../usb_gadget_tests.h"

/*----------------------------------------------------------------------*/

static atomic_bool keep_running = ATOMIC_VAR_INIT(true);

static pthread_t ep0_tid;

/*----------------------------------------------------------------------*/

#define UPD78F0730_REQ_TYPE		0x40
#define UPD78F0730_REQ			0x00

#define UPD78F0730_CMD_LINE_CONTROL	0x00
#define UPD78F0730_CMD_SET_DTR_RTS	0x01
#define UPD78F0730_CMD_OPEN_CLOSE	0x03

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

// Loopback buffer: bulk OUT data waiting to be sent back via bulk IN
#define LOOPBACK_SIZE	4096

static char loopback_buf[LOOPBACK_SIZE];
static int loopback_len = 0;

static int dev_open = -1;
static int dev_baud = -1;
static int dev_params = -1;
static int dev_signals = -1;
static int dev_line_reqs = 0;
static int dev_signal_reqs = 0;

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
	printf("[TEST]     device: open %d baud %d params 0x%02x"
		" (requests %d) signals 0x%02x (requests %d)\n", dev_open,
		dev_baud, dev_params, dev_line_reqs, dev_signals,
		dev_signal_reqs);
	pthread_mutex_unlock(&dev_lock);
}

/*----------------------------------------------------------------------*/
/* Device file test */
/*----------------------------------------------------------------------*/

void *test_thread(void *arg) {
	printf("[TEST] Waiting for device...\n");

	// serial_open -> upd78f0730_open: OPEN_CLOSE(open),
	// upd78f0730_set_termios(NULL) (XON/XOFF is not supported),
	// generic open; upd78f0730_dtr_rts(1)
	int ttyfd = usb_tty_open();
	if (ttyfd < 0) {
		printf("[TEST] ERR: ttyUSB not found\n");
		goto done;
	}
	printf("[TEST] OK: open succeeded\n");
	print_dev_state();

	// upd78f0730_set_termios: LINE_CONTROL
	usb_tty_set_line(ttyfd, B9600, CS8);
	print_dev_state();
	usb_tty_set_line(ttyfd, B115200, CS7 | PARENB | CSTOPB);
	print_dev_state();

	// upd78f0730_get_baud_rate: unsupported rate -> 9600
	usb_tty_set_line(ttyfd, B230400, CS8);
	print_dev_state();

	// upd78f0730_set_termios: 5 data bits, mark/space parity and
	// CRTSCTS are not supported, termios is corrected
	usb_tty_set_line(ttyfd, B57600, CS5 | PARENB | PARODD | CMSPAR |
								CRTSCTS);
	print_dev_state();

	// upd78f0730_set_termios: B0 drops DTR/RTS, leaving B0 raises them
	usb_tty_set_line(ttyfd, B0, CS8);
	print_dev_state();
	usb_tty_set_line(ttyfd, B9600, CS8);
	print_dev_state();

	// upd78f0730_tiocmset/upd78f0730_tiocmget: SET_DTR_RTS
	usb_tty_set_mctrl(ttyfd, TIOCMBIC, TIOCM_RTS);
	usb_tty_print_mctrl(ttyfd);
	print_dev_state();
	usb_tty_set_mctrl(ttyfd, TIOCMBIS, TIOCM_RTS);
	usb_tty_print_mctrl(ttyfd);

	// upd78f0730_break_ctl: BREAK bit in SET_DTR_RTS
	usb_tty_break(ttyfd, true);
	print_dev_state();
	usb_tty_break(ttyfd, false);
	print_dev_state();

	// serial_get_icount: no get_icount callback
	usb_tty_check_enotty(ttyfd, TIOCGICOUNT, "TIOCGICOUNT");

	// usb_serial_generic_write/read_bulk_callback: loopback
	usb_tty_loopback(ttyfd, "upd78f0730 loopback");
	usb_tty_loopback_size(ttyfd, 2048);

	// upd78f0730_dtr_rts(0), upd78f0730_close: generic close,
	// OPEN_CLOSE(close)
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

#define USB_VENDOR		0x0409	// NEC Corp.
#define USB_PRODUCT		0x0063	// V850ESJX3-STICK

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

// ep_bulk_in_loop: sends the looped back data in bulk IN packets.
void *ep_bulk_in_loop(void *arg) {
	int fd = (int)(long)arg;

	struct usb_raw_bulk_io io;
	io.inner.ep    = ep_bulk_in;
	io.inner.flags = 0;

	while (!atomic_load(&ep_bulk_threads_en))
		usleep(1000);

	while (keep_running) {
		io.inner.length = 0;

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

		if (io.inner.length == 0) {
			usleep(1000);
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
		// upd78f0730_send_ctl: the command is in the data stage
		if (event->ctrl.bRequestType != UPD78F0730_REQ_TYPE ||
		    event->ctrl.bRequest != UPD78F0730_REQ)
			return false;
		io->inner.length = event->ctrl.wLength;
		return true;
	default:
		printf("ep0: unknown request type\n");
		return false;
	}
}

// Handles the data stage of the vendor OUT requests
void ep0_data_out(struct usb_raw_control_event *event,
				struct usb_raw_control_io *io, int len) {
	unsigned char *data = (unsigned char *)io->data;

	if (event->ctrl.bRequestType != UPD78F0730_REQ_TYPE || len < 2)
		return;

	pthread_mutex_lock(&dev_lock);
	switch (data[0]) {
	case UPD78F0730_CMD_LINE_CONTROL:
		if (len >= 6) {
			dev_baud = data[1] | (data[2] << 8) |
					(data[3] << 16) | (data[4] << 24);
			dev_params = data[5];
			dev_line_reqs++;
		}
		break;
	case UPD78F0730_CMD_SET_DTR_RTS:
		dev_signals = data[1];
		dev_signal_reqs++;
		break;
	case UPD78F0730_CMD_OPEN_CLOSE:
		dev_open = data[1];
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
