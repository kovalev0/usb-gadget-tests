// SPDX-License-Identifier: Apache-2.0
//
// Emulates a Keyspan PDA USB-to-Serial adapter after the firmware
// download (VID: 0x06cd, PID: 0x0104).
// This is a high-speed USB 2.0 test fixture for dummy_hcd.
// Descriptor strings, revision and packet sizes are synthetic.
// Two endpoints (interrupt IN, bulk OUT) are configured.
// Handles standard USB control requests (e.g., GET_DESCRIPTOR,
// SET_CONFIGURATION) and Keyspan PDA vendor requests (bRequestType =
// 0x41 for writes, 0xc1 for reads, values in wValue):
//   0 - set baud rate index, 3 - get/set pins, 4 - set break,
//   6 - get the room in the transmit buffer (1 byte),
//   7 - request a "tx unthrottle" interrupt when there is room again.
//
// Data format:
//   Interrupt IN packets: 0x00 data... (received chars) or
//   0x01 <status>: 0x01 modem line change, 0x02 tx unthrottle.
//   Pins byte: DTR (bit 7), CD, RI, DSR, CTS, RTS (bit 2).
//
// Device model:
//   Report 64 bytes of room at open. When a window is exhausted,
//   report a full buffer until the requested unthrottle interrupt.
//   Data sent to bulk OUT is looped back on interrupt IN.
//
// Drain each 64-byte write before the next chunk. The size of an
// unthrottle window is set by the driver. RX throttling is not tested.
//
// The emulator exercises the keyspan_pda driver via /dev/ttyUSB*:
// open(), ioctl(TCSETS) (only the speed is supported),
// ioctl(TIOCMBIS/TIOCMBIC/TIOCMGET), ioctl(TIOCSBRK/TIOCCBRK),
// ioctl(TIOCGICOUNT) -> ENOTTY, write(), tcdrain(), read(), close().
//
// Vasiliy Kovalev <kovalev@altlinux.org>

#include "../usb_gadget_tests.h"

/*----------------------------------------------------------------------*/

static atomic_bool keep_running = ATOMIC_VAR_INIT(true);

static pthread_t ep0_tid;

/*----------------------------------------------------------------------*/

#define KEYSPAN_REQ_WRITE		0x41
#define KEYSPAN_REQ_READ		0xc1

#define KEYSPAN_SET_BAUD		0
#define KEYSPAN_PINS			3
#define KEYSPAN_SET_BREAK		4
#define KEYSPAN_WRITE_ROOM		6
#define KEYSPAN_REQUEST_UNTHROTTLE	7

#define KEYSPAN_PIN_DTR			0x80
#define KEYSPAN_PIN_CD			0x40
#define KEYSPAN_PIN_RI			0x20
#define KEYSPAN_PIN_DSR			0x10
#define KEYSPAN_PIN_CTS			0x08
#define KEYSPAN_PIN_RTS			0x04
#define KEYSPAN_PIN_OUTPUTS		(KEYSPAN_PIN_DTR | KEYSPAN_PIN_RTS)

#define KEYSPAN_MSG_DATA		0x00
#define KEYSPAN_MSG_STATUS		0x01
#define KEYSPAN_STATUS_TX_UNTHROTTLE	0x02

#define KEYSPAN_TX_ROOM			64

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

static unsigned char dev_pins = KEYSPAN_PIN_CD | KEYSPAN_PIN_DSR |
						KEYSPAN_PIN_CTS;
static int dev_baud_index = -1;
static int dev_break = -1;
static int dev_room_queries = 0;
static int dev_unthrottle_reqs = 0;
static int dev_out_bytes = 0;

// Loopback buffer: bulk OUT data waiting to be sent back
#define LOOPBACK_SIZE	4096

static char loopback_buf[LOOPBACK_SIZE];
static int loopback_len = 0;

// Requests to ep_int_in_loop
static atomic_int req_tx_unthrottle = ATOMIC_VAR_INIT(0);
static atomic_int tx_limit = ATOMIC_VAR_INIT(KEYSPAN_TX_ROOM);
// Only the EP0 thread accesses the pending notification.
static int pending_room;

static void print_dev_state(void) {
	pthread_mutex_lock(&dev_lock);
	printf("[TEST]     device: pins 0x%02x baud index %d break %d,"
		" room queries %d, unthrottle requests %d, received %d"
		" bytes\n", dev_pins, dev_baud_index, dev_break,
		dev_room_queries, dev_unthrottle_reqs, dev_out_bytes);
	pthread_mutex_unlock(&dev_lock);
}

// Write len bytes of the test pattern in chunks of chunk bytes, wait
// until each chunk is sent, then read the data looped back
static void loopback_chunks(int ttyfd, int len, int chunk) {
	char *data = malloc(len);
	int off;

	assert(data);
	usb_tty_pattern(data, len, 0);
	tcflush(ttyfd, TCIOFLUSH);

	for (off = 0; off < len; off += chunk) {
		int size = len - off < chunk ? len - off : chunk;
		int rv = write(ttyfd, data + off, size);
		if (rv != size) {
			printf("[TEST] ERR: write %d bytes at offset %d: %d\n",
							size, off, rv);
			break;
		}
		if (tcdrain(ttyfd) < 0) {
			printf("[TEST] ERR: tcdrain: %s\n", strerror(errno));
			break;
		}
		// tcdrain() waits for bulk OUT, not the driver's
		// asynchronous room query or our interrupt IN reply.
		int i;
		for (i = 0; i < 2000; i++) {
			if (off + size < atomic_load(&tx_limit))
				break;
			usleep(1000);
		}
		if (i == 2000) {
			printf("[TEST] ERR: TX room timeout after %d bytes\n",
							off + size);
			break;
		}
	}
	if (off >= len)
		printf("[TEST] OK: write %d bytes in chunks of %d bytes,"
			" tcdrain after each\n", len, chunk);
	free(data);

	usb_tty_read_pattern(ttyfd, len);
}

/*----------------------------------------------------------------------*/
/* Device file test */
/*----------------------------------------------------------------------*/

void *test_thread(void *arg) {
	printf("[TEST] Waiting for device...\n");

	// serial_open -> keyspan_pda_open: get the transmit room, submit
	// the interrupt URB; keyspan_pda_dtr_rts(1): set pins
	int ttyfd = usb_tty_open();
	if (ttyfd < 0) {
		printf("[TEST] ERR: ttyUSB not found\n");
		goto done;
	}
	printf("[TEST] OK: open succeeded\n");
	print_dev_state();

	// keyspan_pda_set_termios: only the speed can be changed
	usb_tty_set_line(ttyfd, B9600, CS7 | PARENB | CSTOPB);
	print_dev_state();
	usb_tty_set_line(ttyfd, B115200, CS8);
	print_dev_state();

	// keyspan_pda_setbaud: unsupported rate -> 9600
	usb_tty_set_line(ttyfd, B230400, CS8);
	print_dev_state();

	// keyspan_pda_tiocmget: get pins,
	// keyspan_pda_tiocmset: get pins + set pins
	usb_tty_print_mctrl(ttyfd);
	usb_tty_set_mctrl(ttyfd, TIOCMBIC, TIOCM_RTS);
	usb_tty_print_mctrl(ttyfd);
	usb_tty_set_mctrl(ttyfd, TIOCMBIS, TIOCM_RTS);
	print_dev_state();

	// keyspan_pda_break_ctl
	usb_tty_break(ttyfd, true);
	print_dev_state();
	usb_tty_break(ttyfd, false);
	print_dev_state();

	// serial_get_icount: no get_icount callback
	usb_tty_check_enotty(ttyfd, TIOCGICOUNT, "TIOCGICOUNT");

	// keyspan_pda_write_start: the room is used up, unthrottle_work
	// requests the "tx unthrottle" interrupt, keyspan_pda_rx_interrupt
	// continues the transfer. The device must receive every byte once.
	loopback_chunks(ttyfd, 2048, KEYSPAN_TX_ROOM);
	print_dev_state();

	// On a 16-byte window the last write spans two transfers.
	usb_tty_loopback(ttyfd, "keyspan_pda loopback");
	print_dev_state();

	// keyspan_pda_dtr_rts(0), keyspan_pda_close: kill URBs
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

#define USB_VENDOR		0x06cd	// Keyspan
#define USB_PRODUCT		0x0104	// PDA Serial Adapter

#define STRING_ID_MANUFACTURER	1
#define STRING_ID_PRODUCT	2
#define STRING_ID_SERIAL	3
#define STRING_ID_CONFIG	4
#define STRING_ID_INTERFACE	5

#define EP_MAX_PACKET_CONTROL	64
#define EP_MAX_PACKET_BULK	512
#define EP_MAX_PACKET_INT	64

#define EP_NUM_INT_IN		0x0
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

struct usb_endpoint_descriptor usb_endpoint_int_in = {
	.bLength =		USB_DT_ENDPOINT_SIZE,
	.bDescriptorType =	USB_DT_ENDPOINT,
	.bEndpointAddress =	USB_DIR_IN | EP_NUM_INT_IN,
	.bmAttributes =		USB_ENDPOINT_XFER_INT,
	.wMaxPacketSize =	EP_MAX_PACKET_INT,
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
	memcpy(data, &usb_endpoint_int_in, USB_DT_ENDPOINT_SIZE);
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
		if (assign_ep_address(&info.eps[i], &usb_endpoint_int_in))
			continue;
		if (assign_ep_address(&info.eps[i], &usb_endpoint_bulk_out))
			continue;
	}

	assert(usb_endpoint_num(&usb_endpoint_int_in)   != 0);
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

int ep_int_in   = -1;
int ep_bulk_out = -1;

pthread_t ep_int_in_thread;
pthread_t ep_bulk_out_thread;

atomic_bool ep_threads_en = ATOMIC_VAR_INIT(false);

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
		dev_out_bytes += rv;
		if (loopback_len + rv <= LOOPBACK_SIZE) {
			memcpy(&loopback_buf[loopback_len], io.inner.data, rv);
			loopback_len += rv;
		}
		pthread_mutex_unlock(&dev_lock);
	}

	return NULL;
}

// ep_int_in_loop: sends "tx unthrottle" status messages and looped back
// data.
void *ep_int_in_loop(void *arg) {
	int fd = (int)(long)arg;

	struct usb_raw_bulk_io io;
	io.inner.ep    = ep_int_in;
	io.inner.flags = 0;

	while (!atomic_load(&ep_threads_en))
		usleep(1000);

	while (keep_running) {
		io.inner.length = 0;

		int room = atomic_exchange(&req_tx_unthrottle, 0);
		if (room) {
			io.inner.data[0] = KEYSPAN_MSG_STATUS;
			io.inner.data[1] = KEYSPAN_STATUS_TX_UNTHROTTLE;
			io.inner.length = 2;
		} else {
			pthread_mutex_lock(&dev_lock);
			if (loopback_len > 0) {
				int len = loopback_len;

				if (len > EP_MAX_PACKET_INT - 1)
					len = EP_MAX_PACKET_INT - 1;
				io.inner.data[0] = KEYSPAN_MSG_DATA;
				memcpy(&io.inner.data[1], loopback_buf, len);
				memmove(loopback_buf, &loopback_buf[len],
							loopback_len - len);
				loopback_len -= len;
				io.inner.length = len + 1;
			}
			pthread_mutex_unlock(&dev_lock);
		}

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
		if (room && rv == 2)
			atomic_fetch_add(&tx_limit, room);
	}

	return NULL;
}

/*----------------------------------------------------------------------*/
/* EP0 */
/*----------------------------------------------------------------------*/

pthread_t test_tid;
static bool test_started = false;

// Vendor requests: values in wValue, reads return one byte
static bool keyspan_request(struct usb_ctrlrequest *ctrl, char *data,
							int *len) {
	bool ok = true;

	*len = 0;

	pthread_mutex_lock(&dev_lock);
	if (ctrl->bRequestType == KEYSPAN_REQ_READ) {
		switch (ctrl->bRequest) {
		case KEYSPAN_WRITE_ROOM:
			// Recheck while the buffer is still full. Only the
			// interrupt frees space, regardless of the threshold.
			data[0] = pending_room ? 0 : KEYSPAN_TX_ROOM;
			*len = 1;
			dev_room_queries++;
			break;
		case KEYSPAN_PINS:
			// keyspan_pda_get_modem_info
			data[0] = dev_pins;
			*len = 1;
			break;
		default:
			ok = false;
			break;
		}
	} else {
		switch (ctrl->bRequest) {
		case KEYSPAN_SET_BAUD:
			dev_baud_index = ctrl->wValue;
			break;
		case KEYSPAN_PINS:
			// keyspan_pda_set_modem_info: only DTR/RTS are outputs
			dev_pins = (dev_pins & ~KEYSPAN_PIN_OUTPUTS) |
				(ctrl->wValue & KEYSPAN_PIN_OUTPUTS);
			break;
		case KEYSPAN_SET_BREAK:
			dev_break = ctrl->wValue;
			break;
		case KEYSPAN_REQUEST_UNTHROTTLE:
			// wValue is the number of bytes to free.
			dev_unthrottle_reqs++;
			pending_room = ctrl->wValue;
			break;
		default:
			ok = false;
			break;
		}
	}
	pthread_mutex_unlock(&dev_lock);

	return ok;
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
			ep_int_in = usb_raw_ep_enable(fd,
						&usb_endpoint_int_in);
			printf("ep0: int_in = ep#%d\n", ep_int_in);
			ep_bulk_out = usb_raw_ep_enable(fd,
						&usb_endpoint_bulk_out);
			printf("ep0: bulk_out = ep#%d\n", ep_bulk_out);

			int rv = pthread_create(&ep_int_in_thread, 0,
					ep_int_in_loop, (void *)(long)fd);
			if (rv != 0) {
				fprintf(stderr, "pthread_create(ep_int_in): %s\n", strerror(rv));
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
	case USB_TYPE_VENDOR: {
		int len;

		if (!keyspan_request(&event->ctrl, &io->data[0], &len))
			return false;
		io->inner.length = len;
		return true;
	}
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
			// Notify the host after it rechecks the full buffer.
			if (event.ctrl.bRequestType == KEYSPAN_REQ_READ &&
			    event.ctrl.bRequest == KEYSPAN_WRITE_ROOM &&
			    pending_room && r == 1) {
				atomic_store(&req_tx_unthrottle, pending_room);
				pending_room = 0;
			}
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
