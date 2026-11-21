// SPDX-License-Identifier: Apache-2.0
//
// Emulates a Garmin GPS receiver (VID: 0x091e, PID: 0x0003).
// This is a high-speed USB 2.0 test fixture for dummy_hcd.
// Descriptor strings, revision and packet sizes are synthetic.
// Three endpoints (interrupt IN, bulk IN, bulk OUT) are configured.
// Handles standard USB control requests (e.g., GET_DESCRIPTOR,
// SET_CONFIGURATION), the driver does not use any vendor requests.
//
// Protocol:
//   Garmin USB packets have a 12 byte header: layer id, packet id, data size
//   (32 bit LE each). garmin_port_probe() starts a session with three
//   START_SESSION requests (transport layer), the device answers each
//   with a START_SESSION reply on interrupt IN that carries the unit
//   serial number. Application layer (20) responses are announced with
//   a BULK_IN_AVAIL packet on interrupt IN, then sent on bulk IN and
//   terminated by a zero length packet. Application data may also come
//   on interrupt IN.
//
//   The driver handles private packets (layer 0x01106e4b) written to the
//   tty: INFO_REQ, SET_MODE, SET_DEF_MODE. In native mode the tty data
//   are raw USB packets, in Garmin serial mode the driver converts
//   DLE/ETX framed serial packets and sends ACK packets to the tty.
//
// The emulator exercises the garmin_gps driver via /dev/ttyUSB*:
// open(), private INFO_REQ/SET_MODE/SET_DEF_MODE, native mode
// write() (packet split in two writes), bulk and interrupt responses,
// abort transfer command, serial mode packets with ACK, DLE stuffing and
// a bad checksum, ioctl(TIOCMGET/TIOCSBRK) -> ENOTTY, close().
//
// Vasiliy Kovalev <kovalev@altlinux.org>

#include "../usb_gadget_tests.h"

/*----------------------------------------------------------------------*/

static atomic_bool keep_running = ATOMIC_VAR_INIT(true);

static pthread_t ep0_tid;

/*----------------------------------------------------------------------*/

#define GARMIN_PKTHDR_LENGTH		12

#define GARMIN_LAYERID_TRANSPORT	0
#define GARMIN_LAYERID_APPL		20
#define GARMIN_LAYERID_PRIVATE		0x01106E4B

#define GARMIN_PKTID_START_SESSION_REQ	5
#define GARMIN_PKTID_L001_COMMAND_DATA	10
#define GARMIN_PKTID_PVT_DATA		51
#define GARMIN_PKTID_PRODUCT_RQST	254
#define GARMIN_PKTID_PRODUCT_DATA	255

#define PRIV_PKTID_SET_MODE		2
#define PRIV_PKTID_INFO_REQ		3
#define PRIV_PKTID_INFO_RESP		4
#define PRIV_PKTID_SET_DEF_MODE		6

#define MODE_NATIVE			0
#define MODE_GARMIN_SERIAL		1

#define ETX	0x03
#define DLE	0x10
#define ACK	0x06

// Test serial number returned by the emulator.
#define GARMIN_UNIT_SERIAL		0x12345678

static const unsigned char garmin_start_session_reply[] = {
	0, 0, 0, 0,  6, 0, 0, 0,  4, 0, 0, 0
};
static const unsigned char garmin_bulk_in_avail_reply[] = {
	0, 0, 0, 0,  2, 0, 0, 0,  0, 0, 0, 0
};
static const unsigned char garmin_stop_transfer_req[] = {
	20, 0, 0, 0,  10, 0, 0, 0,  2, 0, 0, 0,  0, 0
};

// Synthetic product data for DLE stuffing, including a test version.
static const unsigned char garmin_product_data[] = {
	0x10, 0x00, 0xcc, 0x01, 'e', 'T', 'r', 'e', 'x', 0x00
};

// Four sentinel bytes for packet routing, not a decoded GPS fix.
static const unsigned char garmin_pvt_data[] = {
	0x01, 0x02, 0x03, 0x04
};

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

static int dev_session_reqs = 0;
static int dev_appl_pkts = 0;
static int dev_last_id = -1;
static int dev_last_size = -1;
static int dev_other_pkts = 0;

// Queue of packets to send: on interrupt IN or bulk IN
#define TX_QUEUE_SIZE	16
#define TX_PKT_SIZE	64

struct tx_packet {
	bool		bulk;
	int		len;
	unsigned char	data[TX_PKT_SIZE];
};

static struct tx_packet tx_queue[TX_QUEUE_SIZE];
static int tx_head = 0;
static int tx_tail = 0;

static void tx_queue_add(bool bulk, const void *data, int len) {
	pthread_mutex_lock(&dev_lock);
	tx_queue[tx_tail].bulk = bulk;
	tx_queue[tx_tail].len = len;
	memcpy(tx_queue[tx_tail].data, data, len);
	tx_tail = (tx_tail + 1) % TX_QUEUE_SIZE;
	pthread_mutex_unlock(&dev_lock);
}

static int make_usb_packet(unsigned char *buf, int layer, int id,
				const unsigned char *data, int size) {
	__le32 hdr[3];

	hdr[0] = __cpu_to_le32(layer);
	hdr[1] = __cpu_to_le32(id);
	hdr[2] = __cpu_to_le32(size);
	memcpy(buf, hdr, sizeof(hdr));
	if (size)
		memcpy(&buf[GARMIN_PKTHDR_LENGTH], data, size);
	return GARMIN_PKTHDR_LENGTH + size;
}

// Response to a product request: BULK_IN_AVAIL on interrupt IN, the
// product data on bulk IN, zero length packet ends the bulk data
static void queue_product_data(void) {
	unsigned char pkt[TX_PKT_SIZE];
	int len;

	tx_queue_add(false, garmin_bulk_in_avail_reply,
				sizeof(garmin_bulk_in_avail_reply));
	len = make_usb_packet(pkt, GARMIN_LAYERID_APPL,
			GARMIN_PKTID_PRODUCT_DATA, garmin_product_data,
			sizeof(garmin_product_data));
	tx_queue_add(true, pkt, len);
	tx_queue_add(true, pkt, 0);
}

// Application data sent on interrupt IN
static void queue_pvt_data(void) {
	unsigned char pkt[TX_PKT_SIZE];
	int len;

	len = make_usb_packet(pkt, GARMIN_LAYERID_APPL,
			GARMIN_PKTID_PVT_DATA, garmin_pvt_data,
			sizeof(garmin_pvt_data));
	tx_queue_add(false, pkt, len);
}

static void wait_tx_queue_empty(void) {
	while (true) {
		pthread_mutex_lock(&dev_lock);
		bool empty = (tx_head == tx_tail);
		pthread_mutex_unlock(&dev_lock);
		if (empty)
			break;
		usleep(1000);
	}
}

// Waits until the device has received the expected number of
// START_SESSION and application packets (max 2 seconds), then prints
// what it has received
static void print_dev_state(int session_reqs, int appl_pkts) {
	for (int i = 0; i < 200; i++) {
		pthread_mutex_lock(&dev_lock);
		bool done = (dev_session_reqs >= session_reqs &&
					dev_appl_pkts >= appl_pkts);
		pthread_mutex_unlock(&dev_lock);
		if (done)
			break;
		usleep(10000);
	}

	pthread_mutex_lock(&dev_lock);
	printf("[TEST]     device: START_SESSION requests %d,"
		" application packets %d (last id %d, size %d), other %d\n",
		dev_session_reqs, dev_appl_pkts, dev_last_id, dev_last_size,
		dev_other_pkts);
	pthread_mutex_unlock(&dev_lock);
}

/*----------------------------------------------------------------------*/
/* Device file test */
/*----------------------------------------------------------------------*/

static int write_private(int ttyfd, int id, int size, int value) {
	unsigned char pkt[GARMIN_PKTHDR_LENGTH + 4];
	__le32 param = __cpu_to_le32(value);

	int len = make_usb_packet(pkt, GARMIN_LAYERID_PRIVATE, id,
					(unsigned char *)&param, size);
	return write(ttyfd, pkt, len);
}

// Builds a Garmin serial packet (DLE stuffing, checksum, DLE ETX)
static int gsp_encode(unsigned char *buf, int id,
				const unsigned char *data, int size) {
	unsigned char cksum = id + size;
	int n = 0;

	buf[n++] = DLE;
	buf[n++] = id;
	buf[n++] = size;
	if (size == DLE)
		buf[n++] = DLE;
	for (int i = 0; i < size; i++) {
		buf[n++] = data[i];
		cksum += data[i];
		if (data[i] == DLE)
			buf[n++] = DLE;
	}
	cksum = -cksum;
	buf[n++] = cksum;
	if (cksum == DLE)
		buf[n++] = DLE;
	buf[n++] = DLE;
	buf[n++] = ETX;
	return n;
}

// Reads len bytes and compares them with the expected data
static void read_expect(int ttyfd, const char *name,
				const unsigned char *expected, int len) {
	char buf[128];

	int rv = usb_tty_read(ttyfd, buf, len, 2000);
	if (rv == len && memcmp(buf, expected, len) == 0) {
		char prefix[64];

		snprintf(prefix, sizeof(prefix), "[TEST] OK: read %s:", name);
		usb_tty_print_hex(prefix, buf, rv);
	} else
		printf("[TEST] ERR: read %s: %d of %d bytes\n", name, rv, len);
}

static void test_info_req(int ttyfd) {
	__le32 val[6];
	int rv = 0;

	// garmin_write: PRIV_PKTID_INFO_REQ -> priv_status_resp(); the
	// serial number comes from the START_SESSION reply processed in
	// garmin_read_int_callback(), repeat until it is there
	for (int i = 0; i < 20; i++) {
		write_private(ttyfd, PRIV_PKTID_INFO_REQ, 0, 0);
		rv = usb_tty_read(ttyfd, (char *)val, sizeof(val), 2000);
		if (rv == sizeof(val) &&
		    __le32_to_cpu(val[5]) == GARMIN_UNIT_SERIAL)
			break;
		usleep(50000);
	}

	if (rv != sizeof(val) ||
	    __le32_to_cpu(val[0]) != GARMIN_LAYERID_PRIVATE ||
	    __le32_to_cpu(val[1]) != PRIV_PKTID_INFO_RESP ||
	    __le32_to_cpu(val[2]) != 12 ||
	    __le32_to_cpu(val[5]) != GARMIN_UNIT_SERIAL) {
		printf("[TEST] ERR: INFO_RESP: read %d bytes\n", rv);
		return;
	}

	printf("[TEST] OK: INFO_RESP: version %d.%d, mode %d,"
		" serial 0x%08x\n", __le32_to_cpu(val[3]) >> 16,
		__le32_to_cpu(val[3]) & 0xffff, __le32_to_cpu(val[4]),
		__le32_to_cpu(val[5]));
}

static void test_native_mode(int ttyfd) {
	unsigned char pkt[64];
	char buf[64];
	int len;

	// garmin_write: PRIV_PKTID_SET_MODE (native)
	if (write_private(ttyfd, PRIV_PKTID_SET_MODE, 4, MODE_NATIVE) ==
					GARMIN_PKTHDR_LENGTH + 4)
		printf("[TEST] OK: SET_MODE native\n");
	else
		printf("[TEST] ERR: SET_MODE native: %s\n", strerror(errno));
	test_info_req(ttyfd);

	// nat_receive: the packet is collected from two writes, then
	// garmin_write_bulk() sends it
	len = make_usb_packet(pkt, GARMIN_LAYERID_APPL,
				GARMIN_PKTID_PRODUCT_RQST, NULL, 0);
	if (write(ttyfd, pkt, 5) == 5 &&
	    write(ttyfd, &pkt[5], len - 5) == len - 5)
		printf("[TEST] OK: write product request (in two parts)\n");
	else
		printf("[TEST] ERR: write product request: %s\n",
							strerror(errno));

	// garmin_read_int_callback: BULK_IN_AVAIL -> submit bulk read,
	// garmin_read_bulk_callback: data to the tty, ZLP ends the data
	queue_product_data();
	len = make_usb_packet(pkt, GARMIN_LAYERID_APPL,
			GARMIN_PKTID_PRODUCT_DATA, garmin_product_data,
			sizeof(garmin_product_data));
	read_expect(ttyfd, "product data", pkt, len);
	print_dev_state(3, 1);

	// garmin_read_int_callback: application data on interrupt IN
	queue_pvt_data();
	len = make_usb_packet(pkt, GARMIN_LAYERID_APPL,
			GARMIN_PKTID_PVT_DATA, garmin_pvt_data,
			sizeof(garmin_pvt_data));
	read_expect(ttyfd, "PVT data", pkt, len);

	// nat_receive: abort transfer command sets FLAGS_DROP_DATA,
	// garmin_read_process: received data is dropped
	if (write(ttyfd, garmin_stop_transfer_req,
		  sizeof(garmin_stop_transfer_req)) ==
					sizeof(garmin_stop_transfer_req))
		printf("[TEST] OK: write abort transfer command\n");
	else
		printf("[TEST] ERR: write abort transfer command\n");
	queue_pvt_data();
	wait_tx_queue_empty();
	if (usb_tty_read(ttyfd, buf, sizeof(buf), 300) == 0)
		printf("[TEST] OK: PVT data dropped after abort\n");
	else
		printf("[TEST] ERR: PVT data received after abort\n");

	// garmin_write_bulk: next request clears FLAGS_DROP_DATA
	len = make_usb_packet(pkt, GARMIN_LAYERID_APPL,
				GARMIN_PKTID_PRODUCT_RQST, NULL, 0);
	if (write(ttyfd, pkt, len) == len)
		printf("[TEST] OK: write product request\n");
	else
		printf("[TEST] ERR: write product request\n");
	queue_product_data();
	len = make_usb_packet(pkt, GARMIN_LAYERID_APPL,
			GARMIN_PKTID_PRODUCT_DATA, garmin_product_data,
			sizeof(garmin_product_data));
	read_expect(ttyfd, "product data", pkt, len);
	print_dev_state(3, 3);
}

static void test_serial_mode(int ttyfd) {
	unsigned char pkt[64];
	unsigned char ack[8];
	int len;

	// garmin_write: PRIV_PKTID_SET_MODE (Garmin serial protocol)
	if (write_private(ttyfd, PRIV_PKTID_SET_MODE, 4,
			MODE_GARMIN_SERIAL) == GARMIN_PKTHDR_LENGTH + 4)
		printf("[TEST] OK: SET_MODE serial\n");
	else
		printf("[TEST] ERR: SET_MODE serial: %s\n", strerror(errno));

	// gsp_receive/gsp_rec_packet: bad checksum, the packet is dropped
	len = gsp_encode(pkt, GARMIN_PKTID_PRODUCT_RQST, NULL, 0);
	pkt[3]++;
	if (write(ttyfd, pkt, len) == len)
		printf("[TEST] OK: write serial packet with bad checksum\n");
	else
		printf("[TEST] ERR: write serial packet\n");

	// gsp_rec_packet: converted to a USB packet,
	// garmin_write_bulk_callback -> gsp_send_ack()
	len = gsp_encode(pkt, GARMIN_PKTID_PRODUCT_RQST, NULL, 0);
	if (write(ttyfd, pkt, len) == len)
		printf("[TEST] OK: write serial product request\n");
	else
		printf("[TEST] ERR: write serial product request\n");
	ack[0] = GARMIN_PKTID_PRODUCT_RQST;
	ack[1] = 0;
	len = gsp_encode(pkt, ACK, ack, 2);
	read_expect(ttyfd, "ACK", pkt, len);
	print_dev_state(3, 4);

	// pkt_add/gsp_next_packet/gsp_send: the USB packet is converted to
	// a serial packet (DLE in the data is stuffed)
	queue_product_data();
	len = gsp_encode(pkt, GARMIN_PKTID_PRODUCT_DATA, garmin_product_data,
					sizeof(garmin_product_data));
	read_expect(ttyfd, "serial product data", pkt, len);

	// gsp_receive: ACK from the tty side, no more queued packets
	ack[0] = GARMIN_PKTID_PRODUCT_DATA;
	ack[1] = 0;
	len = gsp_encode(pkt, ACK, ack, 2);
	if (write(ttyfd, pkt, len) == len)
		printf("[TEST] OK: write ACK\n");
	else
		printf("[TEST] ERR: write ACK\n");
}

void *test_thread(void *arg) {
	printf("[TEST] Waiting for device...\n");

	// serial_open -> garmin_open: mode = initial_mode (serial)
	int ttyfd = usb_tty_open();
	if (ttyfd < 0) {
		printf("[TEST] ERR: ttyUSB not found\n");
		goto done;
	}
	printf("[TEST] OK: open succeeded\n");
	usb_tty_set_line(ttyfd, B9600, CS8);

	// garmin_port_probe -> garmin_init_session: START_SESSION x3
	test_info_req(ttyfd);
	print_dev_state(3, 0);

	// garmin_write: PRIV_PKTID_SET_MODE with a wrong size,
	// -EINVPKT is translated to -EIO
	if (write_private(ttyfd, PRIV_PKTID_SET_MODE, 2, 0) < 0 &&
							errno == EIO)
		printf("[TEST] OK: SET_MODE with wrong size: %s\n",
							strerror(errno));
	else
		printf("[TEST] ERR: SET_MODE with wrong size\n");

	// garmin_write: PRIV_PKTID_SET_DEF_MODE, keep the default
	if (write_private(ttyfd, PRIV_PKTID_SET_DEF_MODE, 4,
			MODE_GARMIN_SERIAL) == GARMIN_PKTHDR_LENGTH + 4)
		printf("[TEST] OK: SET_DEF_MODE serial\n");
	else
		printf("[TEST] ERR: SET_DEF_MODE: %s\n", strerror(errno));

	test_native_mode(ttyfd);
	test_serial_mode(ttyfd);

	// serial_tiocmget/serial_break: no driver callbacks
	usb_tty_check_enotty(ttyfd, TIOCMGET, "TIOCMGET");
	usb_tty_check_enotty(ttyfd, TIOCSBRK, "TIOCSBRK");

	// garmin_close: clear queues, kill URBs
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

#define USB_VENDOR		0x091e	// Garmin International
#define USB_PRODUCT		0x0003	// GPS (various models)

#define STRING_ID_MANUFACTURER	1
#define STRING_ID_PRODUCT	2
#define STRING_ID_SERIAL	3
#define STRING_ID_CONFIG	4
#define STRING_ID_INTERFACE	5

#define EP_MAX_PACKET_CONTROL	64
#define EP_MAX_PACKET_BULK	512
#define EP_MAX_PACKET_INT	64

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
	.bInterfaceSubClass =	USB_CLASS_VENDOR_SPEC,
	.bInterfaceProtocol =	USB_CLASS_VENDOR_SPEC,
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
pthread_t ep_tx_thread;

atomic_bool ep_threads_en = ATOMIC_VAR_INIT(false);

// ep_bulk_out_loop: receives USB packets from the driver. Each
// START_SESSION request is answered with a START_SESSION reply.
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

		if (rv < GARMIN_PKTHDR_LENGTH) {
			pthread_mutex_lock(&dev_lock);
			dev_other_pkts++;
			pthread_mutex_unlock(&dev_lock);
			continue;
		}

		__le32 hdr[3];
		memcpy(hdr, io.inner.data, sizeof(hdr));
		int layer = __le32_to_cpu(hdr[0]);
		int id = __le32_to_cpu(hdr[1]);

		if (layer == GARMIN_LAYERID_TRANSPORT &&
		    id == GARMIN_PKTID_START_SESSION_REQ) {
			unsigned char reply[16];
			__le32 serial = __cpu_to_le32(GARMIN_UNIT_SERIAL);

			memcpy(reply, garmin_start_session_reply,
				sizeof(garmin_start_session_reply));
			memcpy(&reply[GARMIN_PKTHDR_LENGTH], &serial, 4);
			tx_queue_add(false, reply, sizeof(reply));

			pthread_mutex_lock(&dev_lock);
			dev_session_reqs++;
			pthread_mutex_unlock(&dev_lock);
			continue;
		}

		pthread_mutex_lock(&dev_lock);
		if (layer == GARMIN_LAYERID_APPL) {
			dev_appl_pkts++;
			dev_last_id = id;
			dev_last_size = __le32_to_cpu(hdr[2]);
		} else
			dev_other_pkts++;
		pthread_mutex_unlock(&dev_lock);
	}

	return NULL;
}

// ep_tx_loop: sends the queued packets in order, on interrupt IN or
// bulk IN.
void *ep_tx_loop(void *arg) {
	int fd = (int)(long)arg;

	struct usb_raw_bulk_io io;
	io.inner.flags = 0;

	while (!atomic_load(&ep_threads_en))
		usleep(1000);

	while (keep_running) {
		bool have = false;

		pthread_mutex_lock(&dev_lock);
		if (tx_head != tx_tail) {
			struct tx_packet *pkt = &tx_queue[tx_head];

			io.inner.ep = pkt->bulk ? ep_bulk_in : ep_int_in;
			io.inner.length = pkt->len;
			memcpy(io.inner.data, pkt->data, pkt->len);
			have = true;
		}
		pthread_mutex_unlock(&dev_lock);

		if (!have) {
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

		pthread_mutex_lock(&dev_lock);
		tx_head = (tx_head + 1) % TX_QUEUE_SIZE;
		pthread_mutex_unlock(&dev_lock);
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
			rv = pthread_create(&ep_tx_thread, 0,
					ep_tx_loop, (void *)(long)fd);
			if (rv != 0) {
				fprintf(stderr, "pthread_create(ep_tx): %s\n", strerror(rv));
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
	usb_raw_init(fd, USB_SPEED_HIGH, driver, device);
	usb_raw_run(fd);

	ep0_loop(fd);

	close(fd);

	return 0;
}
