// SPDX-License-Identifier: Apache-2.0
//
// Emulates a KOBIL B1 Professional / KAAN Professional smart card
// terminal, "Adapter B" (VID: 0x0d46, PID: 0x2011).
// This is a high-speed USB 2.0 test fixture for dummy_hcd.
// Descriptor strings, revision and packet sizes are synthetic.
// Two endpoints (interrupt IN, interrupt OUT, 8 bytes each) are
// configured.
// Handles standard USB control requests (e.g., GET_DESCRIPTOR,
// SET_CONFIGURATION) and KOBIL vendor requests (bRequestType = 0x42
// for writes, 0xc2 for reads, values in wValue):
//   1 - set baud rate, parity and stop bits, 2 - set DTR/RTS,
//   4 - get the status line state (DSR, 1 byte), 8 - reset all queues,
//   0x10 - get the firmware (1) or hardware (2) version (3 bytes).
//
// Data format:
//   The driver collects written data until a complete T=1 block
//   (NAD PCB LEN INF EDC, LEN + 4 bytes) is buffered and sends it in
//   8-byte interrupt OUT transfers. While sending, the interrupt IN URB
//   is killed and submitted again after the block.
//   The emulator answers every block with a response block in 8-byte
//   interrupt IN transfers: NAD 0x21, PCB 0, INF of the request
//   followed by the status word 0x90 0x00, LRC (XOR of all previous
//   bytes) as EDC.
//
// Keep the DTR requests compatible with the behaviour before and
// after the single-line fix d432df758f92. The response PCB is fixed
// at zero, as is the PCB in every request in this test.
//
// The emulator exercises the kobil_sct driver via /dev/ttyUSB*:
// open(), T=1 exchange with CR before changing termios,
// ioctl(TCSETS) (1200 and 9600 only), ioctl(TIOCMGET/TIOCMBIS/
// TIOCMBIC/TIOCMSET), tcflush() (TCFLSH resets the device queues),
// ioctl(TIOCGICOUNT) -> ENOTTY, write(), read(), close().
//
// Vasiliy Kovalev <kovalev@altlinux.org>

#include "../usb_gadget_tests.h"

/*----------------------------------------------------------------------*/

static atomic_bool keep_running = ATOMIC_VAR_INIT(true);

static pthread_t ep0_tid;

/*----------------------------------------------------------------------*/

#define KOBIL_REQ_WRITE			0x42
#define KOBIL_REQ_READ			0xc2

#define KOBIL_SET_LINE			1
#define KOBIL_SET_STATUS_LINES		2
#define KOBIL_GET_STATUS_LINE_STATE	4
#define KOBIL_MISC			8
#define KOBIL_GET_MISC			0x10

#define KOBIL_SSL_SETRTS		0x0001
#define KOBIL_SSL_CLRRTS		0x0002
#define KOBIL_SSL_SETDTR		0x0004
#define KOBIL_SSL_CLRDTR		0x0010

#define KOBIL_GSL_DSR			0x10

#define KOBIL_MSC_RESET_ALL_QUEUES	0x0002

#define KOBIL_MSC_GET_FW_VERSION	0x0001
#define KOBIL_MSC_GET_HW_VERSION	0x0002

// T=1 block: NAD PCB LEN INF[LEN] EDC
#define T1_HDR_SIZE			3
#define T1_MAX_INF			254
#define T1_MAX_BLOCK			(T1_HDR_SIZE + T1_MAX_INF + 1)

#define T1_NAD_HOST			0x12
#define T1_NAD_CARD			0x21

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

static int dev_line = 0;
static int dev_dtr = 0;
static int dev_rts = 0;
static unsigned char dev_status = KOBIL_GSL_DSR;
static int dev_queue_resets = 0;
static int dev_version_reqs = 0;
static int dev_blocks = 0;
static int dev_out_bytes = 0;

// Response blocks waiting to be sent on interrupt IN
static char resp_buf[2 * T1_MAX_BLOCK];
static int resp_len = 0;

static void print_dev_state(void) {
	pthread_mutex_lock(&dev_lock);
	printf("[TEST]     device: line 0x%04x dtr %d rts %d,"
		" queue resets %d, version requests %d, blocks %d"
		" (%d bytes)\n", dev_line, dev_dtr, dev_rts,
		dev_queue_resets, dev_version_reqs, dev_blocks,
		dev_out_bytes);
	pthread_mutex_unlock(&dev_lock);
}

static unsigned char t1_lrc(const char *buf, int len) {
	unsigned char lrc = 0;

	for (int i = 0; i < len; i++)
		lrc ^= (unsigned char)buf[i];
	return lrc;
}

// Build a T=1 block with the given NAD and INF, returns its size
static int t1_build(char *block, unsigned char nad, const char *inf,
							int inf_len) {
	block[0] = nad;
	block[1] = 0x00;	// PCB: I-block, N(S) = 0, no chaining
	block[2] = inf_len;
	memcpy(&block[T1_HDR_SIZE], inf, inf_len);
	block[T1_HDR_SIZE + inf_len] = t1_lrc(block, T1_HDR_SIZE + inf_len);
	return T1_HDR_SIZE + inf_len + 1;
}

/*----------------------------------------------------------------------*/
/* Device file test */
/*----------------------------------------------------------------------*/

// Write the block in parts (the driver sends it when it is complete)
// and read the response block
static void t1_exchange(int ttyfd, const char *inf, int parts) {
	char block[T1_MAX_BLOCK], resp[T1_MAX_BLOCK];
	int len = t1_build(block, T1_NAD_HOST, inf, strlen(inf));
	int expected = len + 2;	// + status word
	int off = 0;

	for (int i = 0; i < parts; i++) {
		int chunk = (i == parts - 1) ? len - off : 2;

		int rv = write(ttyfd, &block[off], chunk);
		if (rv != chunk) {
			printf("[TEST] ERR: write %d bytes: %d\n", chunk, rv);
			return;
		}
		printf("[TEST] OK: write %d bytes\n", rv);
		off += chunk;
		if (off < len)
			print_dev_state();
	}

	int rv = usb_tty_read(ttyfd, resp, expected, 2000);
	if (rv != expected) {
		printf("[TEST] ERR: response read %d of %d bytes\n", rv,
							expected);
		return;
	}
	if ((unsigned char)resp[0] != T1_NAD_CARD || resp[1] != 0 ||
	    (unsigned char)resp[2] != expected - T1_HDR_SIZE - 1 ||
	    (unsigned char)resp[rv - 3] != 0x90 || resp[rv - 2] != 0 ||
	    memcmp(&resp[T1_HDR_SIZE], inf, strlen(inf)) != 0 ||
	    t1_lrc(resp, rv - 1) != (unsigned char)resp[rv - 1])
		usb_tty_print_hex("[TEST] ERR: unexpected T=1 block:", resp, rv);
	else {
		usb_tty_print_hex("[TEST] OK: response:", resp, rv);
		printf("[TEST] OK: T=1 response: INF matches, SW 0x9000,"
			" LRC matches\n");
	}
}

void *test_thread(void *arg) {
	printf("[TEST] Waiting for device...\n");

	// serial_open -> kobil_open: get the hardware and firmware
	// versions, set 9600 8E1, reset the queues, submit the interrupt
	// IN URB
	int ttyfd = usb_tty_open();
	if (ttyfd < 0) {
		printf("[TEST] ERR: ttyUSB not found\n");
		goto done;
	}
	printf("[TEST] OK: open succeeded\n");
	print_dev_state();

	// kobil_init_termios: echo off, IGNBRK | IGNPAR | IXOFF, no ONLCR
	struct termios tio;
	if (tcgetattr(ttyfd, &tio) < 0) {
		printf("[TEST] ERR: tcgetattr: %s\n", strerror(errno));
	} else {
		bool ok = !tio.c_lflag && !(tio.c_oflag & ONLCR) &&
			tio.c_iflag == (IGNBRK | IGNPAR | IXOFF);
		printf("[TEST] %s: initial termios: lflag 0x%x iflag 0x%x"
			" ONLCR %s\n", ok ? "OK" : "ERR", tio.c_lflag,
			tio.c_iflag, (tio.c_oflag & ONLCR) ? "on" : "off");
	}

	// Catch ICRNL translating CR to LF before TCSETS selects raw mode.
	t1_exchange(ttyfd, "A\rB", 1);

	// kobil_set_termios: 1200 or 9600 (default), parity, stop bits;
	// CMSPAR is cleared
	usb_tty_set_line(ttyfd, B1200, CS8 | PARENB | PARODD | CSTOPB);
	print_dev_state();
	usb_tty_set_line(ttyfd, B115200, CS8);
	print_dev_state();
	usb_tty_set_line(ttyfd, B9600, CS7 | PARENB | CMSPAR);
	print_dev_state();
	usb_tty_set_line(ttyfd, B9600, CS8);
	print_dev_state();

	// kobil_tiocmget: only DSR is reported
	usb_tty_print_mctrl(ttyfd);
	pthread_mutex_lock(&dev_lock);
	dev_status = 0;
	pthread_mutex_unlock(&dev_lock);
	usb_tty_print_mctrl(ttyfd);

	// kobil_tiocmset: Adapter B controls DTR only, SETDTR/CLRDTR
	// (TIOCMSET always has DTR in the set or in the clear mask)
	usb_tty_set_mctrl(ttyfd, TIOCMBIS, TIOCM_DTR);
	print_dev_state();
	usb_tty_set_mctrl(ttyfd, TIOCMBIC, TIOCM_DTR);
	print_dev_state();
	usb_tty_set_mctrl(ttyfd, TIOCMSET, TIOCM_DTR | TIOCM_RTS);
	print_dev_state();
	usb_tty_set_mctrl(ttyfd, TIOCMSET, TIOCM_RTS);
	print_dev_state();
	usb_tty_set_mctrl(ttyfd, TIOCMSET, TIOCM_DTR);
	print_dev_state();

	// kobil_ioctl(TCFLSH): reset all queues
	if (tcflush(ttyfd, TCIOFLUSH) < 0)
		printf("[TEST] ERR: tcflush: %s\n", strerror(errno));
	else
		printf("[TEST] OK: tcflush\n");
	print_dev_state();

	// serial_get_icount: no get_icount callback
	usb_tty_check_enotty(ttyfd, TIOCGICOUNT, "TIOCGICOUNT");

	// kobil_write: the complete block is sent at once, the interrupt
	// IN URB is killed and submitted again; kobil_read_int_callback
	t1_exchange(ttyfd, "hello", 1);
	print_dev_state();

	// kobil_write: the block is buffered until it is complete
	t1_exchange(ttyfd, "kobil smart card terminal", 2);
	print_dev_state();

	// kobil_write: the driver buffer is 300 bytes
	char big[301];
	memset(big, 0, sizeof(big));
	int rv = write(ttyfd, big, sizeof(big));
	if (rv < 0 && errno == ENOMEM)
		printf("[TEST] OK: write %d bytes: ENOMEM\n", (int)sizeof(big));
	else
		printf("[TEST] ERR: write %d bytes: %d\n", (int)sizeof(big),
									rv);
	print_dev_state();

	// kobil_close: kill URBs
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

#define USB_VENDOR		0x0d46	// KOBIL Systems
#define USB_PRODUCT		0x2011	// Adapter B

#define STRING_ID_MANUFACTURER	1
#define STRING_ID_PRODUCT	2
#define STRING_ID_SERIAL	3
#define STRING_ID_CONFIG	4
#define STRING_ID_INTERFACE	5

#define EP_MAX_PACKET_CONTROL	64
#define EP_MAX_PACKET_INT	8

#define EP_NUM_INT_IN		0x0
#define EP_NUM_INT_OUT		0x0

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

struct usb_endpoint_descriptor usb_endpoint_int_out = {
	.bLength =		USB_DT_ENDPOINT_SIZE,
	.bDescriptorType =	USB_DT_ENDPOINT,
	.bEndpointAddress =	USB_DIR_OUT | EP_NUM_INT_OUT,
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
	memcpy(data, &usb_endpoint_int_in, USB_DT_ENDPOINT_SIZE);
	data += USB_DT_ENDPOINT_SIZE;
	total_length += USB_DT_ENDPOINT_SIZE;

	assert(length >= USB_DT_ENDPOINT_SIZE);
	memcpy(data, &usb_endpoint_int_out, USB_DT_ENDPOINT_SIZE);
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
		if (assign_ep_address(&info.eps[i], &usb_endpoint_int_out))
			continue;
	}

	assert(usb_endpoint_num(&usb_endpoint_int_in)  != 0);
	assert(usb_endpoint_num(&usb_endpoint_int_out) != 0);
}

/*----------------------------------------------------------------------*/
/* Endpoint threads */
/*----------------------------------------------------------------------*/

#define EP0_MAX_DATA	256
#define INT_BUF		64

struct usb_raw_control_event {
	struct usb_raw_event		inner;
	struct usb_ctrlrequest		ctrl;
};

struct usb_raw_control_io {
	struct usb_raw_ep_io		inner;
	char				data[EP0_MAX_DATA];
};

struct usb_raw_int_io {
	struct usb_raw_ep_io		inner;
	char				data[INT_BUF];
};

int ep_int_in  = -1;
int ep_int_out = -1;

pthread_t ep_int_in_thread;
pthread_t ep_int_out_thread;

atomic_bool ep_threads_en = ATOMIC_VAR_INIT(false);

// Queue the response to a complete T=1 block
static void t1_respond(const char *block, int len) {
	char inf[T1_MAX_INF];
	int inf_len = (unsigned char)block[2];

	if (inf_len > T1_MAX_INF - 2)
		inf_len = T1_MAX_INF - 2;
	memcpy(inf, &block[T1_HDR_SIZE], inf_len);
	inf[inf_len++] = 0x90;
	inf[inf_len++] = 0x00;

	pthread_mutex_lock(&dev_lock);
	dev_blocks++;
	dev_out_bytes += len;
	if (resp_len + T1_MAX_BLOCK <= (int)sizeof(resp_buf))
		resp_len += t1_build(&resp_buf[resp_len], T1_NAD_CARD, inf,
								inf_len);
	pthread_mutex_unlock(&dev_lock);
}

// ep_int_out_loop: collects the 8-byte transfers into T=1 blocks
void *ep_int_out_loop(void *arg) {
	int fd = (int)(long)arg;
	char block[T1_MAX_BLOCK];
	int block_len = 0;

	struct usb_raw_int_io io;
	io.inner.ep    = ep_int_out;
	io.inner.flags = 0;

	while (!atomic_load(&ep_threads_en))
		usleep(1000);

	while (keep_running) {
		// one packet per transfer, a full packet does not end
		// a longer request
		io.inner.length = EP_MAX_PACKET_INT;

		int rv = ioctl(fd, USB_RAW_IOCTL_EP_READ, &io);
		if (rv < 0) {
			if (errno == ESHUTDOWN)
				break;
			perror("ioctl(USB_RAW_IOCTL_EP_READ)");
			exit(EXIT_FAILURE);
		}

		for (int i = 0; i < rv && block_len < T1_MAX_BLOCK; i++)
			block[block_len++] = io.inner.data[i];

		if (block_len > T1_HDR_SIZE &&
		    block_len >= (unsigned char)block[2] + T1_HDR_SIZE + 1) {
			t1_respond(block, block_len);
			block_len = 0;
		}
	}

	return NULL;
}

// ep_int_in_loop: sends the response blocks in 8-byte transfers
void *ep_int_in_loop(void *arg) {
	int fd = (int)(long)arg;

	struct usb_raw_int_io io;
	io.inner.ep    = ep_int_in;
	io.inner.flags = 0;

	while (!atomic_load(&ep_threads_en))
		usleep(1000);

	while (keep_running) {
		io.inner.length = 0;

		pthread_mutex_lock(&dev_lock);
		if (resp_len > 0) {
			int len = resp_len;

			if (len > EP_MAX_PACKET_INT)
				len = EP_MAX_PACKET_INT;
			memcpy(io.inner.data, resp_buf, len);
			memmove(resp_buf, &resp_buf[len], resp_len - len);
			resp_len -= len;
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

// Vendor requests: values in wValue
static bool kobil_request(struct usb_ctrlrequest *ctrl, char *data,
							int *len) {
	bool ok = true;

	*len = 0;

	pthread_mutex_lock(&dev_lock);
	if (ctrl->bRequestType == KOBIL_REQ_READ) {
		switch (ctrl->bRequest) {
		case KOBIL_GET_MISC:
			// Synthetic x.y.z versions for kobil_open().
			data[0] = 1;
			data[1] = (ctrl->wValue == KOBIL_MSC_GET_HW_VERSION) ?
									2 : 3;
			data[2] = 0;
			*len = 3;
			dev_version_reqs++;
			break;
		case KOBIL_GET_STATUS_LINE_STATE:
			// kobil_tiocmget
			data[0] = dev_status;
			*len = 1;
			break;
		default:
			ok = false;
			break;
		}
	} else {
		switch (ctrl->bRequest) {
		case KOBIL_SET_LINE:
			dev_line = ctrl->wValue;
			break;
		case KOBIL_SET_STATUS_LINES:
			if (ctrl->wValue & KOBIL_SSL_SETDTR)
				dev_dtr = 1;
			if (ctrl->wValue & KOBIL_SSL_CLRDTR)
				dev_dtr = 0;
			if (ctrl->wValue & KOBIL_SSL_SETRTS)
				dev_rts = 1;
			if (ctrl->wValue & KOBIL_SSL_CLRRTS)
				dev_rts = 0;
			break;
		case KOBIL_MISC:
			if (ctrl->wValue == KOBIL_MSC_RESET_ALL_QUEUES)
				dev_queue_resets++;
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
			ep_int_out = usb_raw_ep_enable(fd,
						&usb_endpoint_int_out);
			printf("ep0: int_out = ep#%d\n", ep_int_out);

			int rv = pthread_create(&ep_int_in_thread, 0,
					ep_int_in_loop, (void *)(long)fd);
			if (rv != 0) {
				fprintf(stderr, "pthread_create(ep_int_in): %s\n", strerror(rv));
				exit(EXIT_FAILURE);
			}
			rv = pthread_create(&ep_int_out_thread, 0,
					ep_int_out_loop, (void *)(long)fd);
			if (rv != 0) {
				fprintf(stderr, "pthread_create(ep_int_out): %s\n", strerror(rv));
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

		if (!kobil_request(&event->ctrl, &io->data[0], &len))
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
