// SPDX-License-Identifier: Apache-2.0
//
// Emulates a Fintek F81232 USB-to-Serial adapter (VID: 0x1934,
// PID: 0x0706).
// This is a high-speed USB 2.0 test fixture for dummy_hcd.
// Descriptor strings, revision and packet sizes are synthetic.
// Three endpoints (bulk IN, bulk OUT, interrupt IN) are configured.
// Handles standard USB control requests (e.g., GET_DESCRIPTOR,
// SET_CONFIGURATION) and F81232 register requests (bRequest = 0xa0,
// bRequestType = 0xc0 for reads, 0x40 for writes, wValue = register,
// 1 byte of data). The UART registers start at 0x120 (16550 layout),
// the clock source register is 0x106.
//
// Device model:
//   The emulator keeps the registers written by the driver (including
//   the divisor latch). MSR has delta bits which are cleared when MSR
//   is read, LSR always reports an empty transmitter.
//   Bulk IN data are [LSR][DATA] pairs: tty data written to bulk OUT is
//   looped back with LSR = 0x60. Before the first data packet a 1 byte
//   packet with the current LSR is sent (the device sends it after the
//   port is opened), the driver discards it. On request from the test
//   thread the emulator sends interrupt packets (IIR: MSR change, TX
//   empty, RX data, LSR change), changes the modem lines and sends
//   chars with line errors.
//
// The emulator exercises the f81232 driver via /dev/ttyUSB*:
// open(), ioctl(TCSETS) (clock source selection, divisor, LCR, B0, rates
// that cannot be set), ioctl(TIOCGSERIAL), ioctl(TIOCMBIS/TIOCMBIC/
// TIOCMGET), ioctl(TIOCSBRK/TIOCCBRK), ioctl(TIOCMIWAIT),
// ioctl(TIOCGICOUNT) -> ENOTTY, write(), tcdrain() (tx_empty), read(),
// close().
//
// Vasiliy Kovalev <kovalev@altlinux.org>

#include "../usb_gadget_tests.h"

/*----------------------------------------------------------------------*/

static atomic_bool keep_running = ATOMIC_VAR_INIT(true);

static pthread_t ep0_tid;

/*----------------------------------------------------------------------*/

#define F81232_REGISTER_REQUEST		0xa0
#define F81232_GET_REGISTER		0xc0
#define F81232_SET_REGISTER		0x40

#define F81232_CLK_REGISTER		0x106
#define SERIAL_BASE_ADDRESS		0x120
#define RECEIVE_BUFFER_REGISTER		(0x00 + SERIAL_BASE_ADDRESS)
#define INTERRUPT_ENABLE_REGISTER	(0x01 + SERIAL_BASE_ADDRESS)
#define FIFO_CONTROL_REGISTER		(0x02 + SERIAL_BASE_ADDRESS)
#define LINE_CONTROL_REGISTER		(0x03 + SERIAL_BASE_ADDRESS)
#define MODEM_CONTROL_REGISTER		(0x04 + SERIAL_BASE_ADDRESS)
#define LINE_STATUS_REGISTER		(0x05 + SERIAL_BASE_ADDRESS)
#define MODEM_STATUS_REGISTER		(0x06 + SERIAL_BASE_ADDRESS)

#define UART_LCR_DLAB		0x80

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

// IIR values in the interrupt packets
#define IIR_MSR_CHANGE		0x00
#define IIR_TX_EMPTY		0x02
#define IIR_RX_DATA		0x04
#define IIR_LSR_CHANGE		0x06

#define LSR_IDLE		(UART_LSR_TEMT | UART_LSR_THRE)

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
		if (ctrl->bRequest == F81232_REGISTER_REQUEST)
			printf("  req = %s register 0x%x\n",
				(ctrl->bRequestType & USB_DIR_IN) ?
					"get" : "set", ctrl->wValue);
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

// Registers written by the driver
static unsigned char dev_ier;
static unsigned char dev_fcr;
static unsigned char dev_lcr;
static unsigned char dev_mcr;
static unsigned char dev_clk;
static unsigned char dev_dll;
static unsigned char dev_dlm;

// Modem lines and pending delta bits: CTS and DSR are asserted at
// power-up, so the first MSR read reports their deltas
static unsigned char dev_msr_lines = UART_MSR_CTS | UART_MSR_DSR;
static unsigned char dev_msr_delta = UART_MSR_DCTS | UART_MSR_DDSR;

static int dev_lsr_reads = 0;
static int dev_msr_reads = 0;

// Loopback buffer: bulk OUT data waiting to be sent back via bulk IN
#define LOOPBACK_SIZE	4096

static char loopback_buf[LOOPBACK_SIZE];
static int loopback_len = 0;

// Requests from test_thread to the emulator threads
static atomic_bool req_msr_change = ATOMIC_VAR_INIT(false);
static atomic_bool req_ring       = ATOMIC_VAR_INIT(false);
static atomic_bool req_line_error = ATOMIC_VAR_INIT(false);

// Control requests fetched and completely handled by ep0_loop.
// The host may see a control OUT transfer completed before ep0_loop
// has handled the data stage, so the test waits until both are equal.
static atomic_int ep0_fetched = ATOMIC_VAR_INIT(0);
static atomic_int ep0_handled = ATOMIC_VAR_INIT(0);

static void wait_ep0_idle(void) {
	while (atomic_load(&ep0_fetched) != atomic_load(&ep0_handled))
		usleep(1000);
}

static void dev_set_register(int reg, unsigned char val) {
	pthread_mutex_lock(&dev_lock);
	switch (reg) {
	case RECEIVE_BUFFER_REGISTER:
		if (dev_lcr & UART_LCR_DLAB)
			dev_dll = val;
		break;
	case INTERRUPT_ENABLE_REGISTER:
		if (dev_lcr & UART_LCR_DLAB)
			dev_dlm = val;
		else
			dev_ier = val;
		break;
	case FIFO_CONTROL_REGISTER:
		dev_fcr = val;
		break;
	case LINE_CONTROL_REGISTER:
		dev_lcr = val;
		break;
	case MODEM_CONTROL_REGISTER:
		dev_mcr = val;
		break;
	case F81232_CLK_REGISTER:
		dev_clk = val;
		break;
	}
	pthread_mutex_unlock(&dev_lock);
}

static unsigned char dev_get_register(int reg) {
	unsigned char val = 0;

	pthread_mutex_lock(&dev_lock);
	switch (reg) {
	case LINE_STATUS_REGISTER:
		val = LSR_IDLE;
		dev_lsr_reads++;
		break;
	case MODEM_STATUS_REGISTER:
		val = dev_msr_lines | dev_msr_delta;
		dev_msr_delta = 0;
		dev_msr_reads++;
		break;
	case LINE_CONTROL_REGISTER:
		val = dev_lcr;
		break;
	case MODEM_CONTROL_REGISTER:
		val = dev_mcr;
		break;
	case F81232_CLK_REGISTER:
		val = dev_clk;
		break;
	}
	pthread_mutex_unlock(&dev_lock);

	return val;
}

static void print_dev_regs(void) {
	wait_ep0_idle();

	pthread_mutex_lock(&dev_lock);
	printf("[TEST]     device: IER 0x%02x FCR 0x%02x LCR 0x%02x"
		" MCR 0x%02x CLK %d divisor %d\n", dev_ier, dev_fcr, dev_lcr,
		dev_mcr, dev_clk, dev_dll | (dev_dlm << 8));
	pthread_mutex_unlock(&dev_lock);
}

/*----------------------------------------------------------------------*/
/* Device file test */
/*----------------------------------------------------------------------*/

static void print_serial(int ttyfd) {
	struct serial_struct ss;

	memset(&ss, 0, sizeof(ss));
	if (ioctl(ttyfd, TIOCGSERIAL, &ss) < 0)
		printf("[TEST] ERR: TIOCGSERIAL: %s\n", strerror(errno));
	else
		printf("[TEST] OK: TIOCGSERIAL: baud_base %d\n", ss.baud_base);
}

void *test_thread(void *arg) {
	char buf[64];
	int rv;

	printf("[TEST] Waiting for device...\n");

	// serial_open -> f81232_open: f81232_port_enable (FCR, IER = MSI),
	// f81232_set_termios(NULL), submit interrupt URB, generic open;
	// f81232_dtr_rts(1): MCR = OUT2 | DTR | RTS
	int ttyfd = usb_tty_open();
	if (ttyfd < 0) {
		printf("[TEST] ERR: ttyUSB not found\n");
		goto done;
	}
	printf("[TEST] OK: open succeeded\n");
	print_dev_regs();

	// f81232_get_serial: baud_base of the selected clock
	print_serial(ttyfd);

	// f81232_tiocmget -> f81232_read_msr: the first read reports
	// the CTS/DSR deltas
	usb_tty_print_mctrl(ttyfd);

	// port->icount is only used by usb_serial_generic_tiocmiwait()
	usb_tty_check_enotty(ttyfd, TIOCGICOUNT, "TIOCGICOUNT");

	// f81232_set_termios: tty_termios_hw_change() is false
	usb_tty_set_line(ttyfd, B9600, CS8);

	// f81232_set_termios/f81232_set_baudrate: f81232_find_clk()
	// selects the clock source, then divisor and LCR
	usb_tty_set_line(ttyfd, B115200, CS7 | PARENB | CSTOPB);
	print_dev_regs();
	usb_tty_set_line(ttyfd, B230400, CS6 | PARENB | PARODD);
	print_dev_regs();
	print_serial(ttyfd);
	usb_tty_set_line(ttyfd, B1152000, CS5 | PARENB | CMSPAR);
	print_dev_regs();
	usb_tty_set_line(ttyfd, B1500000, CS8 | CSTOPB);
	print_dev_regs();

	// f81232_set_baudrate: no clock for 2000000, the old rate is kept
	usb_tty_set_line(ttyfd, B2000000, CS8);
	print_dev_regs();

	// f81232_set_termios: B0 drops DTR/RTS, leaving B0 raises them
	usb_tty_set_line(ttyfd, B0, CS8);
	print_dev_regs();
	usb_tty_set_line(ttyfd, B9600, CS8);
	print_dev_regs();

	// f81232_tiocmset -> f81232_set_mctrl: OUT2 is always set,
	// no request when neither DTR nor RTS is changed
	usb_tty_set_mctrl(ttyfd, TIOCMBIC, TIOCM_DTR | TIOCM_RTS);
	usb_tty_set_mctrl(ttyfd, TIOCMBIS, TIOCM_RTS);
	usb_tty_set_mctrl(ttyfd, TIOCMBIS, TIOCM_OUT1);
	usb_tty_print_mctrl(ttyfd);
	print_dev_regs();
	usb_tty_set_mctrl(ttyfd, TIOCMBIS, TIOCM_DTR);

	// f81232_break_ctl: LCR SBC bit
	usb_tty_break(ttyfd, true);
	print_dev_regs();
	usb_tty_break(ttyfd, false);
	print_dev_regs();

	// f81232_read_int_callback: IIR TX empty, RX data, LSR change are
	// ignored; IIR MSR change -> interrupt_work -> f81232_read_msr()
	atomic_store(&req_msr_change, true);
	if (usb_tty_wait_mctrl(ttyfd, TIOCM_CD | TIOCM_CTS, TIOCM_CD) == 0)
		printf("[TEST] OK: MSR change interrupt sent\n");
	else
		printf("[TEST] ERR: timeout waiting for modem change\n");
	usb_tty_print_mctrl(ttyfd);

	// usb_serial_generic_tiocmiwait: the emulator reports RI trailing
	// edges until the wait returns
	atomic_store(&req_ring, true);
	int mask = TIOCM_RNG;
	if (ioctl(ttyfd, TIOCMIWAIT, mask) == 0)
		printf("[TEST] OK: TIOCMIWAIT: RI changed\n");
	else
		printf("[TEST] ERR: TIOCMIWAIT: %s\n", strerror(errno));
	atomic_store(&req_ring, false);
	usb_tty_print_mctrl(ttyfd);

	// f81232_process_read_urb/f81232_handle_lsr: per char LSR
	// BI -> TTY_BREAK, PE -> TTY_PARITY, FE -> TTY_FRAME,
	// OE -> extra TTY_OVERRUN char (dropped by n_tty) + LSR read
	usb_tty_set_parmrk(ttyfd, true);
	atomic_store(&req_line_error, true);
	rv = usb_tty_read(ttyfd, buf, 10, 2000);
	if (rv == 10)
		usb_tty_print_hex("[TEST] OK: read after line errors:", buf, rv);
	else
		usb_tty_print_hex("[TEST] ERR: short read:", buf, rv);
	usb_tty_set_parmrk(ttyfd, false);

	// usb_serial_generic_write, data is looped back in [LSR][DATA]
	// pairs; tcdrain -> f81232_tx_empty reads LSR
	usb_tty_loopback(ttyfd, "f81232 loopback");
	usb_tty_loopback_size(ttyfd, 1024);

	// f81232_dtr_rts(0), f81232_close: IER = 0, kill URBs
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

#define USB_VENDOR		0x1934	// Feature Integration Technology
#define USB_PRODUCT		0x0706	// F81232 Serial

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
	.bcdDevice =		__constant_cpu_to_le16(0x0002),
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

// ep_bulk_in_loop: sends [LSR][DATA] pairs: looped back data, or chars
// with line errors requested by test_thread.
void *ep_bulk_in_loop(void *arg) {
	int fd = (int)(long)arg;
	bool first = true;

	struct usb_raw_bulk_io io;
	io.inner.ep    = ep_bulk_in;
	io.inner.flags = 0;

	while (!atomic_load(&ep_threads_en))
		usleep(1000);

	while (keep_running) {
		io.inner.length = 0;

		if (atomic_exchange(&req_line_error, false)) {
			const unsigned char err[] = {
				LSR_IDLE | UART_LSR_BI, 'b',
				LSR_IDLE | UART_LSR_PE, 'p',
				LSR_IDLE | UART_LSR_FE, 'f',
				LSR_IDLE | UART_LSR_OE, 'o',
			};

			memcpy(io.inner.data, err, sizeof(err));
			io.inner.length = sizeof(err);
			if (!ep_write(fd, &io))
				break;
			continue;
		}

		pthread_mutex_lock(&dev_lock);
		if (loopback_len > 0) {
			int len = loopback_len;

			if (len > BULK_BUF / 2)
				len = BULK_BUF / 2;
			for (int i = 0; i < len; i++) {
				io.inner.data[2 * i] = LSR_IDLE;
				io.inner.data[2 * i + 1] = loopback_buf[i];
			}
			memmove(loopback_buf, &loopback_buf[len],
						loopback_len - len);
			loopback_len -= len;
			io.inner.length = 2 * len;
		}
		pthread_mutex_unlock(&dev_lock);

		if (io.inner.length == 0) {
			usleep(1000);
			continue;
		}

		if (first) {
			struct usb_raw_bulk_io extra;

			extra.inner.ep    = ep_bulk_in;
			extra.inner.flags = 0;

			// 1 byte: current LSR, discarded by the driver
			extra.inner.data[0] = LSR_IDLE;
			extra.inner.length = 1;
			if (!ep_write(fd, &extra))
				break;

			first = false;
		}

		if (!ep_write(fd, &io))
			break;
	}

	return NULL;
}

// ep_int_in_loop: sends IIR packets on request from test_thread.
void *ep_int_in_loop(void *arg) {
	int fd = (int)(long)arg;

	struct usb_raw_bulk_io io;
	io.inner.ep    = ep_int_in;
	io.inner.flags = 0;

	while (!atomic_load(&ep_threads_en))
		usleep(1000);

	while (keep_running) {
		if (atomic_load(&req_ring)) {
			// RI trailing edge, the lines are not changed
			pthread_mutex_lock(&dev_lock);
			dev_msr_delta = UART_MSR_TERI;
			pthread_mutex_unlock(&dev_lock);

			io.inner.data[0] = IIR_MSR_CHANGE;
			io.inner.length = 1;
			if (!ep_write(fd, &io))
				break;
			usleep(20000);
			continue;
		}

		if (!atomic_exchange(&req_msr_change, false)) {
			usleep(1000);
			continue;
		}

		// ignored by f81232_update_line_status()
		const unsigned char iir[] = {
			IIR_TX_EMPTY, IIR_RX_DATA, IIR_LSR_CHANGE
		};

		io.inner.length = 0;
		if (!ep_write(fd, &io))
			break;
		for (int i = 0; i < sizeof(iir); i++) {
			io.inner.data[0] = iir[i];
			io.inner.length = 1;
			if (!ep_write(fd, &io))
				return NULL;
		}

		// CTS dropped, DCD raised, RI pulse ended
		pthread_mutex_lock(&dev_lock);
		dev_msr_lines = UART_MSR_DSR | UART_MSR_DCD;
		dev_msr_delta = UART_MSR_DCTS | UART_MSR_DDCD | UART_MSR_TERI;
		pthread_mutex_unlock(&dev_lock);

		io.inner.data[0] = IIR_MSR_CHANGE;
		io.inner.length = 1;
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
		if (event->ctrl.bRequest != F81232_REGISTER_REQUEST)
			return false;
		switch (event->ctrl.bRequestType) {
		case F81232_GET_REGISTER:
			// f81232_get_register: one byte
			io->data[0] = dev_get_register(event->ctrl.wValue);
			io->inner.length = 1;
			return true;
		case F81232_SET_REGISTER:
			// f81232_set_register: value in the data stage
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

// Handles the data stage of the register write requests
void ep0_data_out(struct usb_raw_control_event *event,
				struct usb_raw_control_io *io, int len) {
	if (event->ctrl.bRequestType != F81232_SET_REGISTER ||
	    event->ctrl.bRequest != F81232_REGISTER_REQUEST || len < 1)
		return;

	dev_set_register(event->ctrl.wValue, io->data[0]);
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
