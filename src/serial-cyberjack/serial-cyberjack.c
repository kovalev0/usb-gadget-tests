// SPDX-License-Identifier: Apache-2.0
//
// Emulates a REINER SCT cyberJack pinpad/e-com chipcard reader
// (VID: 0x0c4b, PID: 0x0100).
// This USB 2.0 test fixture uses full speed and 64-byte bulk packets.
// The descriptors are synthetic, not a capture of a hardware device.
// Three endpoints (interrupt IN, bulk IN, bulk OUT) are configured.
// Handles standard USB control requests (e.g., GET_DESCRIPTOR,
// SET_CONFIGURATION), the driver does not use any vendor requests.
//
// Data format:
//   Frames in both directions have a 3 byte header, bytes 1-2 contain
//   the payload length (LE): total = len + 3. cyberjack_write() collects
//   the frame (max 320 bytes) and sends it in bulk_out_size chunks.
//   The device announces IN data with a 4 byte interrupt packet
//   <0x01> <x> <len lo> <len hi>, then cyberjack_read_int_callback()
//   submits the bulk IN URB until len + 3 bytes are received.
//
// Device model:
//   Each complete frame received on bulk OUT is sent back: first an
//   interrupt packet that is not an announcement (ignored), then the
//   announcement and the frame on bulk IN.
//
// The emulator exercises the cyberjack driver via /dev/ttyUSB*:
// open(), ioctl(TCSETS) (no set_termios, the hardware settings are kept),
// ioctl(TIOCMGET/TIOCMBIS/TIOCSBRK/TIOCGICOUNT) -> ENOTTY, write()
// (frame in one bulk packet, frame in two bulk packets, frame too large
// for the driver buffer), read(), close().
//
// Use one write per frame, as required by the test on Linux 6.12.56.
//
// Vasiliy Kovalev <kovalev@altlinux.org>

#include "../usb_gadget_tests.h"

/*----------------------------------------------------------------------*/

static atomic_bool keep_running = ATOMIC_VAR_INIT(true);

static pthread_t ep0_tid;

/*----------------------------------------------------------------------*/

#define CYBERJACK_HDR_SIZE	3
#define CYBERJACK_WRBUF_SIZE	(5 * 64)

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

// Frame being received on bulk OUT
static char dev_frame[CYBERJACK_WRBUF_SIZE];
static int dev_frame_len = 0;

// Complete frame waiting to be sent back
static char dev_reply[CYBERJACK_WRBUF_SIZE];
static int dev_reply_len = 0;

static int dev_frames = 0;
static int dev_packets = 0;

static void print_dev_state(void) {
	pthread_mutex_lock(&dev_lock);
	printf("[TEST]     device: frames %d, bulk OUT packets %d\n",
						dev_frames, dev_packets);
	pthread_mutex_unlock(&dev_lock);
}

/*----------------------------------------------------------------------*/
/* Device file test */
/*----------------------------------------------------------------------*/

// Builds a frame: header (3 bytes) + len bytes of payload
static int make_frame(char *buf, int len) {
	buf[0] = 0x6b;
	buf[1] = len & 0xff;
	buf[2] = (len >> 8) & 0xff;
	usb_tty_pattern(&buf[CYBERJACK_HDR_SIZE], len, 0);
	return len + CYBERJACK_HDR_SIZE;
}

// Writes the frame and reads the reply
static void frame_exchange(int ttyfd, int len) {
	char frame[CYBERJACK_WRBUF_SIZE];
	char reply[CYBERJACK_WRBUF_SIZE];
	int total = make_frame(frame, len);

	int rv = write(ttyfd, frame, total);
	if (rv != total) {
		printf("[TEST] ERR: write frame: %d of %d bytes\n", rv, total);
		return;
	}
	printf("[TEST] OK: write frame %d bytes\n", total);

	rv = usb_tty_read(ttyfd, reply, total, 2000);
	if (rv == total && memcmp(reply, frame, total) == 0)
		printf("[TEST] OK: read reply frame %d bytes\n", rv);
	else
		printf("[TEST] ERR: read reply frame: %d of %d bytes\n",
								rv, total);
}

void *test_thread(void *arg) {
	char frame[400];

	printf("[TEST] Waiting for device...\n");

	// serial_open -> cyberjack_open: clear halt, reset buffers
	// (the interrupt URB is submitted in cyberjack_port_probe)
	int ttyfd = usb_tty_open();
	if (ttyfd < 0) {
		printf("[TEST] ERR: ttyUSB not found\n");
		goto done;
	}
	printf("[TEST] OK: open succeeded\n");

	// serial_set_termios: no set_termios callback, tty_termios_copy_hw()
	// restores the previous hardware settings
	usb_tty_set_line(ttyfd, B9600, CS8);
	usb_tty_set_line(ttyfd, B115200, CS7 | PARENB | CSTOPB | CRTSCTS);

	// serial_tiocmget/serial_tiocmset/serial_break/serial_get_icount:
	// no driver callbacks
	usb_tty_check_enotty(ttyfd, TIOCMGET, "TIOCMGET");
	usb_tty_check_enotty(ttyfd, TIOCMBIS, "TIOCMBIS");
	usb_tty_check_enotty(ttyfd, TIOCSBRK, "TIOCSBRK");
	usb_tty_check_enotty(ttyfd, TIOCGICOUNT, "TIOCGICOUNT");

	// cyberjack_write: whole frame in one bulk packet,
	// cyberjack_read_int_callback/cyberjack_read_bulk_callback: reply
	frame_exchange(ttyfd, 13);
	print_dev_state();

	// cyberjack_write: first 64 bytes of the frame,
	// cyberjack_write_bulk_callback: the rest of the frame,
	// cyberjack_read_bulk_callback: resubmit until all data is read
	frame_exchange(ttyfd, 100);
	print_dev_state();

	// cyberjack_write: more data than the driver buffer holds
	make_frame(frame, sizeof(frame) - CYBERJACK_HDR_SIZE);
	int rv = write(ttyfd, frame, sizeof(frame));
	if (rv < 0 && errno == EAGAIN)
		printf("[TEST] OK: write %zu bytes rejected (EAGAIN)\n",
							sizeof(frame));
	else
		printf("[TEST] ERR: unexpected write result: %d\n", rv);
	print_dev_state();

	// cyberjack_close: kill bulk URBs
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

#define BCD_USB			0x0110

#define USB_VENDOR		0x0c4b	// Reiner SCT Kartensysteme GmbH
#define USB_PRODUCT		0x0100	// cyberJack e-com/pinpad

#define STRING_ID_MANUFACTURER	1
#define STRING_ID_PRODUCT	2
#define STRING_ID_SERIAL	3
#define STRING_ID_CONFIG	4
#define STRING_ID_INTERFACE	5

#define EP_MAX_PACKET_CONTROL	64
#define EP_MAX_PACKET_BULK	64
#define EP_MAX_PACKET_INT	8

#define EP_NUM_INT_IN		0x0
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
	.bNumEndpoints =	3,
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
	memcpy(data, &usb_endpoint_int_in, USB_DT_ENDPOINT_SIZE);
	data += USB_DT_ENDPOINT_SIZE;
	total_length += USB_DT_ENDPOINT_SIZE;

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
		if (assign_ep_address(&info.eps[i], &usb_endpoint_bulk_in))
			continue;
		if (assign_ep_address(&info.eps[i], &usb_endpoint_bulk_out))
			continue;
	}

	assert(usb_endpoint_num(&usb_endpoint_int_in)   != 0);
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

int ep_int_in   = -1;
int ep_bulk_in  = -1;
int ep_bulk_out = -1;

pthread_t ep_bulk_out_thread;
pthread_t ep_reply_thread;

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

// ep_bulk_out_loop: collects the frame, a complete frame is queued
// for ep_reply_loop.
void *ep_bulk_out_loop(void *arg) {
	int fd = (int)(long)arg;

	struct usb_raw_bulk_io io;
	io.inner.ep    = ep_bulk_out;
	io.inner.flags = 0;

	while (!atomic_load(&ep_threads_en))
		usleep(1000);

	while (keep_running) {
		io.inner.length = EP_MAX_PACKET_BULK;

		int rv = ioctl(fd, USB_RAW_IOCTL_EP_READ, &io);
		if (rv < 0) {
			if (errno == ESHUTDOWN)
				break;
			perror("ioctl(USB_RAW_IOCTL_EP_READ)");
			exit(EXIT_FAILURE);
		}

		pthread_mutex_lock(&dev_lock);
		dev_packets++;
		if (dev_frame_len + rv <= CYBERJACK_WRBUF_SIZE) {
			memcpy(&dev_frame[dev_frame_len], io.inner.data, rv);
			dev_frame_len += rv;
		}
		if (dev_frame_len >= CYBERJACK_HDR_SIZE) {
			int total = ((unsigned char)dev_frame[2] << 8) +
				(unsigned char)dev_frame[1] +
				CYBERJACK_HDR_SIZE;

			if (dev_frame_len >= total) {
				memcpy(dev_reply, dev_frame, total);
				dev_reply_len = total;
				dev_frame_len = 0;
				dev_frames++;
			}
		}
		pthread_mutex_unlock(&dev_lock);
	}

	return NULL;
}

// ep_reply_loop: sends the received frame back: interrupt packets
// first, then the frame in bulk IN packets.
void *ep_reply_loop(void *arg) {
	int fd = (int)(long)arg;

	struct usb_raw_bulk_io io;
	io.inner.flags = 0;

	while (!atomic_load(&ep_threads_en))
		usleep(1000);

	while (keep_running) {
		char reply[CYBERJACK_WRBUF_SIZE];
		int len;

		pthread_mutex_lock(&dev_lock);
		len = dev_reply_len;
		memcpy(reply, dev_reply, len);
		dev_reply_len = 0;
		pthread_mutex_unlock(&dev_lock);

		if (len == 0) {
			usleep(1000);
			continue;
		}

		// not an announcement: ignored by the driver
		io.inner.ep = ep_int_in;
		io.inner.data[0] = 0x02;
		io.inner.data[1] = 0x00;
		io.inner.data[2] = 0x00;
		io.inner.data[3] = 0x00;
		io.inner.length = 4;
		if (!ep_write(fd, &io))
			break;

		// announcement: len - 3 bytes of payload follow
		io.inner.data[0] = 0x01;
		io.inner.data[1] = 0x00;
		io.inner.data[2] = (len - CYBERJACK_HDR_SIZE) & 0xff;
		io.inner.data[3] = ((len - CYBERJACK_HDR_SIZE) >> 8) & 0xff;
		io.inner.length = 4;
		if (!ep_write(fd, &io))
			break;

		io.inner.ep = ep_bulk_in;
		for (int off = 0; off < len; off += EP_MAX_PACKET_BULK) {
			int chunk = len - off;

			if (chunk > EP_MAX_PACKET_BULK)
				chunk = EP_MAX_PACKET_BULK;
			memcpy(io.inner.data, &reply[off], chunk);
			io.inner.length = chunk;
			if (!ep_write(fd, &io))
				return NULL;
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
			ep_int_in = usb_raw_ep_enable(fd,
						&usb_endpoint_int_in);
			printf("ep0: int_in = ep#%d\n", ep_int_in);
			ep_bulk_in = usb_raw_ep_enable(fd,
						&usb_endpoint_bulk_in);
			printf("ep0: bulk_in = ep#%d\n", ep_bulk_in);
			ep_bulk_out = usb_raw_ep_enable(fd,
						&usb_endpoint_bulk_out);
			printf("ep0: bulk_out = ep#%d\n", ep_bulk_out);

			int rv = pthread_create(&ep_bulk_out_thread, 0,
					ep_bulk_out_loop, (void *)(long)fd);
			if (rv != 0) {
				fprintf(stderr, "pthread_create(ep_bulk_out): %s\n", strerror(rv));
				exit(EXIT_FAILURE);
			}
			rv = pthread_create(&ep_reply_thread, 0,
					ep_reply_loop, (void *)(long)fd);
			if (rv != 0) {
				fprintf(stderr, "pthread_create(ep_reply): %s\n", strerror(rv));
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
	usb_raw_init(fd, USB_SPEED_FULL, driver, device);
	usb_raw_run(fd);

	ep0_loop(fd);

	close(fd);

	return 0;
}
