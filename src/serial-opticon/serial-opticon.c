// SPDX-License-Identifier: Apache-2.0
//
// Emulates an Opticon 1D barcode reader (VID: 0x065a,
// PID: 0x0009).
// This is a high-speed USB 2.0 test fixture for dummy_hcd.
// Descriptor strings, revision and packet sizes are synthetic.
// One bulk IN endpoint is configured, the device has no bulk OUT:
// the driver sends tty data in vendor control requests.
// Handles standard USB control requests (e.g., GET_DESCRIPTOR,
// SET_CONFIGURATION) and opticon vendor requests (bRequestType = 0x41):
//   0x01 - data from the host (wLength bytes)
//   0x02 - CONTROL_RTS, 1 byte: RTS level
//   0x03 - RESEND_CTS_STATE, 1 byte: the device answers with a status
//          packet on bulk IN
//
// Data format:
//   Bulk IN packets start with a 2 byte header: <0x00><0x00> data,
//   <0x00><0x01> CTS level.
//
// Device model:
//   Data received in vendor requests is looped back to bulk IN. On
//   request from the test thread the CTS level is changed or a large
//   data block is sent to make the tty layer throttle the port.
//
// The emulator exercises the opticon driver via /dev/ttyUSB*:
// open(), ioctl(TIOCMBIS/TIOCMBIC/TIOCMGET), ioctl(TCSETS) (no set_termios),
// ioctl(TIOCSBRK/TIOCGICOUNT) -> ENOTTY, write(), tcdrain(), read(),
// close().
//
// Vasiliy Kovalev <kovalev@altlinux.org>

#include "../usb_gadget_tests.h"

/*----------------------------------------------------------------------*/

static atomic_bool keep_running = ATOMIC_VAR_INIT(true);

static pthread_t ep0_tid;

/*----------------------------------------------------------------------*/

#define OPTICON_REQ_TYPE	0x41	// USB_TYPE_VENDOR | USB_RECIP_INTERFACE
#define OPTICON_DATA		0x01
#define CONTROL_RTS		0x02
#define RESEND_CTS_STATE	0x03

#define OPTICON_HDR_SIZE	2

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
		case OPTICON_DATA:
			printf("  req = DATA\n");
			break;
		case CONTROL_RTS:
			printf("  req = CONTROL_RTS\n");
			break;
		case RESEND_CTS_STATE:
			printf("  req = RESEND_CTS_STATE\n");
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

// Loopback buffer: data received in vendor requests
#define LOOPBACK_SIZE	4096

static char loopback_buf[LOOPBACK_SIZE];
static int loopback_len = 0;

static int dev_rts = -1;
static int dev_cts = 1;
static int dev_rts_reqs = 0;
static int dev_cts_reqs = 0;
static int dev_data_reqs = 0;
static int dev_data_bytes = 0;

// Requests from test_thread / ep0 to the emulator threads
static atomic_bool req_status       = ATOMIC_VAR_INIT(false);
static atomic_int  req_rx_size      = ATOMIC_VAR_INIT(0);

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
	printf("[TEST]     device: RTS %d, CONTROL_RTS requests %d,"
		" RESEND_CTS_STATE requests %d, data requests %d"
		" (%d bytes)\n", dev_rts, dev_rts_reqs, dev_cts_reqs,
		dev_data_reqs, dev_data_bytes);
	pthread_mutex_unlock(&dev_lock);
}

/*----------------------------------------------------------------------*/
/* Device file test */
/*----------------------------------------------------------------------*/

static void wait_cts(int ttyfd, bool cts) {
	if (usb_tty_wait_mctrl(ttyfd, TIOCM_CTS, cts ? TIOCM_CTS : 0))
		printf("[TEST] ERR: timeout waiting for CTS\n");
}

void *test_thread(void *arg) {
	printf("[TEST] Waiting for device...\n");

	// serial_open -> opticon_open: CONTROL_RTS(0), clear halt,
	// usb_serial_generic_open, RESEND_CTS_STATE(1)
	int ttyfd = usb_tty_open();
	if (ttyfd < 0) {
		printf("[TEST] ERR: ttyUSB not found\n");
		goto done;
	}
	printf("[TEST] OK: open succeeded\n");

	// opticon_process_status_packet: CTS high (status sent after
	// RESEND_CTS_STATE)
	wait_cts(ttyfd, true);
	usb_tty_print_mctrl(ttyfd);
	print_dev_state();

	// opticon_tiocmset: only RTS is handled, CONTROL_RTS is sent only
	// when the level changes
	usb_tty_set_mctrl(ttyfd, TIOCMBIS, TIOCM_RTS | TIOCM_DTR);
	usb_tty_print_mctrl(ttyfd);
	usb_tty_set_mctrl(ttyfd, TIOCMBIS, TIOCM_RTS);
	print_dev_state();
	usb_tty_set_mctrl(ttyfd, TIOCMBIC, TIOCM_RTS);
	usb_tty_print_mctrl(ttyfd);
	print_dev_state();

	// opticon_process_status_packet: CTS low
	pthread_mutex_lock(&dev_lock);
	dev_cts = 0;
	pthread_mutex_unlock(&dev_lock);
	atomic_store(&req_status, true);
	wait_cts(ttyfd, false);
	usb_tty_print_mctrl(ttyfd);

	// serial_set_termios: no set_termios callback, tty_termios_copy_hw()
	// restores the previous hardware settings
	usb_tty_set_line(ttyfd, B115200, CS7 | PARENB | CSTOPB | CRTSCTS);

	// serial_break/serial_get_icount: no driver callbacks
	usb_tty_check_enotty(ttyfd, TIOCSBRK, "TIOCSBRK");
	usb_tty_check_enotty(ttyfd, TIOCGICOUNT, "TIOCGICOUNT");

	// opticon_write: data in a vendor control URB,
	// opticon_chars_in_buffer: outstanding bytes until completion,
	// opticon_process_read_urb: data packets
	usb_tty_loopback(ttyfd, "opticon loopback");
	usb_tty_loopback_size(ttyfd, 1000);
	print_dev_state();

	// usb_serial_generic_throttle/unthrottle: the device sends more
	// data than the n_tty buffer can hold while nobody reads
	atomic_store(&req_rx_size, 8192);
	usleep(500000);
	usb_tty_read_pattern(ttyfd, 8192);

	// opticon_close: kill anchored write URBs, generic close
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

#define USB_VENDOR		0x065a	// Optoelectronics Co., Ltd.
#define USB_PRODUCT		0x0009	// 1D barcode reader

#define STRING_ID_MANUFACTURER	1
#define STRING_ID_PRODUCT	2
#define STRING_ID_SERIAL	3
#define STRING_ID_CONFIG	4
#define STRING_ID_INTERFACE	5

#define EP_MAX_PACKET_CONTROL	64
#define EP_MAX_PACKET_BULK	512

#define EP_NUM_BULK_IN		0x0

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
	.bNumEndpoints =	1,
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
	}

	assert(usb_endpoint_num(&usb_endpoint_bulk_in) != 0);
}

/*----------------------------------------------------------------------*/
/* Endpoint threads */
/*----------------------------------------------------------------------*/

// opticon_write() sends up to 2048 bytes (n_tty chunk) per request
#define EP0_MAX_DATA	4096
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

int ep_bulk_in = -1;

pthread_t ep_bulk_in_thread;

atomic_bool ep_bulk_in_en = ATOMIC_VAR_INIT(false);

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

// ep_bulk_in_loop: sends status packets, looped back data and
// usb_tty_pattern() data requested by test_thread.
void *ep_bulk_in_loop(void *arg) {
	int fd = (int)(long)arg;
	int rx_offset = 0;

	struct usb_raw_bulk_io io;
	io.inner.ep    = ep_bulk_in;
	io.inner.flags = 0;

	while (!atomic_load(&ep_bulk_in_en))
		usleep(1000);

	while (keep_running) {
		io.inner.length = 0;

		if (atomic_exchange(&req_status, false)) {
			// <0x00><0x01><CTS level>
			io.inner.data[0] = 0x00;
			io.inner.data[1] = 0x01;
			pthread_mutex_lock(&dev_lock);
			io.inner.data[2] = dev_cts;
			pthread_mutex_unlock(&dev_lock);
			io.inner.length = 3;
			if (!ep_write(fd, &io))
				break;
			continue;
		}

		int rx_size = atomic_load(&req_rx_size);
		if (rx_size > 0) {
			int len = rx_size - rx_offset;

			if (len > BULK_BUF - OPTICON_HDR_SIZE)
				len = BULK_BUF - OPTICON_HDR_SIZE;
			io.inner.data[0] = 0x00;
			io.inner.data[1] = 0x00;
			usb_tty_pattern(&io.data[OPTICON_HDR_SIZE], len,
								rx_offset);
			io.inner.length = len + OPTICON_HDR_SIZE;
			rx_offset += len;
			if (rx_offset >= rx_size) {
				atomic_store(&req_rx_size, 0);
				rx_offset = 0;
			}
			if (!ep_write(fd, &io))
				break;
			continue;
		}

		pthread_mutex_lock(&dev_lock);
		if (loopback_len > 0) {
			int len = loopback_len;

			if (len > BULK_BUF - OPTICON_HDR_SIZE)
				len = BULK_BUF - OPTICON_HDR_SIZE;
			io.inner.data[0] = 0x00;
			io.inner.data[1] = 0x00;
			memcpy(&io.inner.data[OPTICON_HDR_SIZE],
						loopback_buf, len);
			memmove(loopback_buf, &loopback_buf[len],
						loopback_len - len);
			loopback_len -= len;
			io.inner.length = len + OPTICON_HDR_SIZE;
		}
		pthread_mutex_unlock(&dev_lock);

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

			int rv = pthread_create(&ep_bulk_in_thread, 0,
					ep_bulk_in_loop, (void *)(long)fd);
			if (rv != 0) {
				fprintf(stderr, "pthread_create(ep_bulk_in): %s\n", strerror(rv));
				exit(EXIT_FAILURE);
			}

			usb_raw_vbus_draw(fd, usb_config.bMaxPower);
			usb_raw_configure(fd);
			io->inner.length = 0;

			atomic_store(&ep_bulk_in_en, true);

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
		if (event->ctrl.bRequestType != OPTICON_REQ_TYPE)
			return false;
		switch (event->ctrl.bRequest) {
		case OPTICON_DATA:
		case RESEND_CTS_STATE:
			io->inner.length = event->ctrl.wLength;
			return true;
		case CONTROL_RTS:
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
	if ((event->ctrl.bRequestType & USB_TYPE_MASK) != USB_TYPE_VENDOR)
		return;

	pthread_mutex_lock(&dev_lock);
	switch (event->ctrl.bRequest) {
	case OPTICON_DATA:
		// opticon_write: tty data
		dev_data_reqs++;
		dev_data_bytes += len;
		if (loopback_len + len <= LOOPBACK_SIZE) {
			memcpy(&loopback_buf[loopback_len], io->data, len);
			loopback_len += len;
		}
		break;
	case CONTROL_RTS:
		dev_rts_reqs++;
		if (len > 0)
			dev_rts = io->data[0];
		break;
	case RESEND_CTS_STATE:
		// opticon_open: answer with a status packet
		dev_cts_reqs++;
		atomic_store(&req_status, true);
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
