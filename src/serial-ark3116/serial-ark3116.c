// SPDX-License-Identifier: Apache-2.0
//
// Emulates an ARK3116 USB-to-Serial adapter (VID: 0x6547, PID: 0x0232).
// This is a high-speed USB 2.0 test fixture for dummy_hcd.
// Descriptor strings, revision and packet sizes are synthetic.
// Three endpoints (bulk IN, bulk OUT, interrupt IN) are configured.
// Handles standard USB control requests (e.g., GET_DESCRIPTOR,
// SET_CONFIGURATION) and ARK3116 vendor requests used to access the
// 16450-like UART registers (bRequest = 0xfe, bRequestType = 0x40 for
// writes, 0xc0 for reads, wIndex = register, wValue = value).
//
// Device model:
//   The emulator keeps a copy of the UART registers (including the
//   divisor latch) so the test can check what the driver programmed.
//   Data sent to bulk OUT is looped back to bulk IN.
//   Interrupt IN packets (0xe8 IIR LSR MSR) are sent on request from
//   the test thread to report modem status changes and line errors.
//
// The emulator exercises the ark3116 driver via /dev/ttyUSB*:
// open(), ioctl(TCSETS) (data bits, parity, stop bits, CRTSCTS, special
// baud rates), ioctl(TIOCMBIS/TIOCMBIC/TIOCMGET), ioctl(TIOCSBRK/TIOCCBRK),
// ioctl(TIOCGICOUNT), write(), tcdrain(), read(), close().
//
// Vasiliy Kovalev <kovalev@altlinux.org>

#include "../usb_gadget_tests.h"

/*----------------------------------------------------------------------*/

static atomic_bool keep_running = ATOMIC_VAR_INIT(true);

static pthread_t ep0_tid;

/*----------------------------------------------------------------------*/

#define ARK3116_REQ		0xfe
#define ARK3116_REQ_WRITE	0x40
#define ARK3116_REQ_READ	0xc0

#define ARK3116_NUM_REGS	16

// 16450 registers and bits used by the driver
#define UART_RX			0	// DLAB = 0
#define UART_DLL		0	// DLAB = 1
#define UART_IER		1	// DLAB = 0
#define UART_DLM		1	// DLAB = 1
#define UART_FCR		2
#define UART_LCR		3
#define UART_MCR		4
#define UART_LSR		5
#define UART_MSR		6
#define ARK3116_HCR		8	// handshake control
#define ARK3116_EVAL		0xe	// baud rate "override"

#define UART_LCR_DLAB		0x80
#define UART_LCR_SBC		0x40

#define UART_LSR_TEMT		0x40
#define UART_LSR_THRE		0x20
#define UART_LSR_BI		0x10
#define UART_LSR_FE		0x08
#define UART_LSR_PE		0x04
#define UART_LSR_OE		0x02

#define UART_MSR_DCD		0x80
#define UART_MSR_RI		0x40
#define UART_MSR_DSR		0x20
#define UART_MSR_CTS		0x10
#define UART_MSR_DDCD		0x08
#define UART_MSR_TERI		0x04
#define UART_MSR_DDSR		0x02
#define UART_MSR_DCTS		0x01

#define UART_IIR_MSI		0x00
#define UART_IIR_RLSI		0x06

#define ARK3116_INT_MAGIC	0xe8
#define ARK3116_INT_SIZE	4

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
		if (ctrl->bRequest == ARK3116_REQ)
			printf("  req = %s register 0x%x\n",
				(ctrl->bRequestType & USB_DIR_IN) ?
					"read" : "write", ctrl->wIndex);
		else
			printf("  req = unknown = 0x%x\n", ctrl->bRequest);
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

// UART registers as written by the driver (index = wIndex)
static unsigned char dev_regs[ARK3116_NUM_REGS];
static unsigned char dev_dll;
static unsigned char dev_dlm;

// Modem status returned on MSR read and in interrupt packets
static unsigned char dev_msr = UART_MSR_CTS | UART_MSR_DSR;

// Loopback buffer: bulk OUT data waiting to be sent back via bulk IN
#define LOOPBACK_SIZE	512

static char loopback_buf[LOOPBACK_SIZE];
static int loopback_len = 0;

// Requests from test_thread to the emulator threads
static atomic_bool req_msr_change = ATOMIC_VAR_INIT(false);
static atomic_bool req_line_error = ATOMIC_VAR_INIT(false);
static atomic_bool req_rx_data    = ATOMIC_VAR_INIT(false);

static void dev_write_reg(int reg, unsigned char val) {
	pthread_mutex_lock(&dev_lock);
	if (reg == UART_DLL && (dev_regs[UART_LCR] & UART_LCR_DLAB))
		dev_dll = val;
	else if (reg == UART_DLM && (dev_regs[UART_LCR] & UART_LCR_DLAB))
		dev_dlm = val;
	else if (reg < ARK3116_NUM_REGS)
		dev_regs[reg] = val;
	pthread_mutex_unlock(&dev_lock);
}

static unsigned char dev_read_reg(int reg) {
	unsigned char val = 0;

	pthread_mutex_lock(&dev_lock);
	switch (reg) {
	case UART_RX:
		val = 0;
		break;
	case UART_LSR:
		val = UART_LSR_TEMT | UART_LSR_THRE;
		break;
	case UART_MSR:
		val = dev_msr;
		break;
	default:
		if (reg < ARK3116_NUM_REGS)
			val = dev_regs[reg];
		break;
	}
	pthread_mutex_unlock(&dev_lock);

	return val;
}

static void print_dev_regs(void) {
	pthread_mutex_lock(&dev_lock);
	printf("[TEST]     device: IER 0x%02x FCR 0x%02x LCR 0x%02x"
		" MCR 0x%02x HCR 0x%02x EVAL 0x%02x divisor %d\n",
		dev_regs[UART_IER], dev_regs[UART_FCR], dev_regs[UART_LCR],
		dev_regs[UART_MCR], dev_regs[ARK3116_HCR],
		dev_regs[ARK3116_EVAL], dev_dll | (dev_dlm << 8));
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

	// serial_open -> ark3116_open: generic open (bulk IN URBs),
	// read RX/MSR/LSR, submit interrupt URB, IER = MSI | RLSI,
	// FCR = DMA_SELECT, ark3116_set_termios(NULL)
	int ttyfd = usb_tty_open();
	if (ttyfd < 0) {
		printf("[TEST] ERR: ttyUSB not found\n");
		goto done;
	}
	printf("[TEST] OK: open succeeded\n");
	print_dev_regs();

	// ark3116_set_termios: nothing changed, no register writes
	usb_tty_set_line(ttyfd, B9600, CS8);
	print_dev_regs();

	// ark3116_set_termios: divisor, LCR and HCR (hardware handshake)
	usb_tty_set_line(ttyfd, B115200, CS7 | PARENB | CSTOPB | CRTSCTS);
	print_dev_regs();

	// ark3116_set_termios: 460800 and 921600 use register 0xe
	usb_tty_set_line(ttyfd, B460800, CS6 | PARENB | PARODD);
	print_dev_regs();
	usb_tty_set_line(ttyfd, B921600, CS5 | PARENB | CMSPAR);
	print_dev_regs();

	// ark3116_set_termios: out of range baud rates fall back to 9600
	usb_tty_set_line(ttyfd, B50, CS8);
	usb_tty_set_line(ttyfd, B4000000, CS8);
	print_dev_regs();

	// ark3116_set_termios: B0 is not written back to termios
	usb_tty_set_line(ttyfd, B0, CS8);
	usb_tty_set_line(ttyfd, B19200, CS8);
	print_dev_regs();

	// ark3116_tiocmset: MCR register, ark3116_tiocmget: cached MCR/MSR
	usb_tty_set_mctrl(ttyfd, TIOCMBIS, TIOCM_DTR | TIOCM_RTS |
					TIOCM_OUT1 | TIOCM_OUT2);
	usb_tty_print_mctrl(ttyfd);
	usb_tty_set_mctrl(ttyfd, TIOCMBIC, TIOCM_RTS | TIOCM_OUT1);
	usb_tty_print_mctrl(ttyfd);
	print_dev_regs();

	// ark3116_break_ctl: LCR SBC bit
	usb_tty_break(ttyfd, true);
	print_dev_regs();
	usb_tty_break(ttyfd, false);
	print_dev_regs();

	// ark3116_read_int_callback: IIR = MSI -> ark3116_update_msr()
	atomic_store(&req_msr_change, true);
	for (int i = 0; ; i++) {
		if (usb_tty_get_icount(ttyfd, &icount) == 0 && icount.cts) {
			printf("[TEST] OK: modem status interrupt sent\n");
			break;
		}
		if (i == 200) {
			printf("[TEST] ERR: timeout waiting for cts counter\n");
			break;
		}
		usleep(10000);
	}
	usb_tty_print_mctrl(ttyfd);
	usb_tty_print_icount(ttyfd);

	// ark3116_read_int_callback: IIR = RLSI -> ark3116_update_lsr()
	atomic_store(&req_line_error, true);
	for (int i = 0; ; i++) {
		if (usb_tty_get_icount(ttyfd, &icount) == 0 && icount.brk) {
			printf("[TEST] OK: line status interrupt sent\n");
			break;
		}
		if (i == 200) {
			printf("[TEST] ERR: timeout waiting for brk counter\n");
			break;
		}
		usleep(10000);
	}
	usb_tty_print_icount(ttyfd);

	// ark3116_process_read_urb: the whole next data block is flagged
	// TTY_BREAK (BI has priority over PE/FE), OE adds a TTY_OVERRUN
	// char which n_tty drops
	usb_tty_set_parmrk(ttyfd, true);
	atomic_store(&req_rx_data, true);
	rv = usb_tty_read(ttyfd, buf, 6, 2000);
	if (rv == 6)
		usb_tty_print_hex("[TEST] OK: read after line error:", buf, rv);
	else
		usb_tty_print_hex("[TEST] ERR: short read:", buf, rv);
	usb_tty_set_parmrk(ttyfd, false);

	// usb_serial_generic_write, data is looped back via bulk IN
	usb_tty_loopback(ttyfd, "ark3116 loopback");
	usb_tty_print_icount(ttyfd);

	// ark3116_close: FCR = 0, IER = 0, kill URBs
	usb_tty_close(ttyfd);
	printf("[TEST] OK: closed\n");
	print_dev_regs();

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

#define USB_VENDOR		0x6547	// Arkmicro Technologies Inc.
#define USB_PRODUCT		0x0232	// ARK3116 Serial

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
	.bcdDevice =		__constant_cpu_to_le16(0x0001),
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
				memcpy(io.inner.data, loopback_buf,
							loopback_len);
				io.inner.length = loopback_len;
				loopback_len = 0;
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

// ep_int_in_loop: sends 0xe8 IIR LSR MSR packets on request.
void *ep_int_in_loop(void *arg) {
	int fd = (int)(long)arg;

	struct usb_raw_bulk_io io;
	io.inner.ep    = ep_int_in;
	io.inner.flags = 0;

	while (!atomic_load(&ep_threads_en))
		usleep(1000);

	while (keep_running) {
		io.inner.length = 0;

		if (atomic_exchange(&req_msr_change, false)) {
			// CTS and DSR dropped, DCD raised, RI pulse ended
			pthread_mutex_lock(&dev_lock);
			dev_msr = UART_MSR_DCD;
			pthread_mutex_unlock(&dev_lock);

			io.inner.data[0] = ARK3116_INT_MAGIC;
			io.inner.data[1] = UART_IIR_MSI;
			io.inner.data[2] = UART_LSR_TEMT | UART_LSR_THRE;
			io.inner.data[3] = UART_MSR_DCD | UART_MSR_DDCD |
					UART_MSR_TERI | UART_MSR_DDSR |
					UART_MSR_DCTS;
			io.inner.length = ARK3116_INT_SIZE;
		} else if (atomic_exchange(&req_line_error, false)) {
			io.inner.data[0] = ARK3116_INT_MAGIC;
			io.inner.data[1] = UART_IIR_RLSI;
			io.inner.data[2] = UART_LSR_TEMT | UART_LSR_THRE |
					UART_LSR_BI | UART_LSR_FE |
					UART_LSR_PE | UART_LSR_OE;
			io.inner.data[3] = UART_MSR_DCD;
			io.inner.length = ARK3116_INT_SIZE;
		}

		if (io.inner.length == 0) {
			usleep(1000);
			continue;
		}

		if (!ep_write(fd, &io, "ep_int_in"))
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
		if (event->ctrl.bRequest != ARK3116_REQ)
			return false;
		switch (event->ctrl.bRequestType) {
		case ARK3116_REQ_WRITE:
			// ark3116_write_reg: value in wValue, no data stage
			dev_write_reg(event->ctrl.wIndex,
					event->ctrl.wValue & 0xff);
			io->inner.length = 0;
			return true;
		case ARK3116_REQ_READ:
			// ark3116_read_reg: one byte
			io->data[0] = dev_read_reg(event->ctrl.wIndex);
			io->inner.length = 1;
			return true;
		default:
			return false;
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
