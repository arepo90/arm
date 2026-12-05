// USB device controller (USB1, the Teensy's micro USB port) as one CDC ACM serial port. Follows the
// Teensy core's usb.c and usb_serial.c for the USB_SERIAL type: the same descriptors (minus its
// unused vendor interface), endpoints, and buffering: 4 x 2 KB of transmit buffers, a partly
// filled one sent 75 us after the last write, 8 x 512 B of receive buffers.
//
// The controller works through queue heads (one per endpoint and direction) and transfer
// descriptors in RAM (reference manual 42.5.5); everything it reads or writes is in DTCM, which
// isn't cached, so no cache maintenance is needed.

#include <string.h>

#include "board.h"
#include "usb_serial.h"

#define EP0_SIZE 64
#define ACM_EP 2  // notifications (interrupt IN, never used)
#define RX_EP 3   // bulk OUT
#define TX_EP 4   // bulk IN
#define ACM_SIZE 16
#define NUM_EP 4
#define TX_NUM 4
#define TX_SIZE 2048
#define RX_NUM 8
#define RX_SIZE 512
#define TX_FLUSH_US 75
#define TX_TIMEOUT_MS 120
#define ACTIVE (1 << 7)  // transfer status: still owned by the controller

typedef struct {  // transfer descriptor (dTD); the controller needs them 32-byte aligned
  uint32_t next, status, pointer[5], param;
} __attribute__((aligned(32))) transfer_t;

typedef struct {  // queue head (dQH): 48 bytes for the controller, then ours
  uint32_t config, current, next, status, pointer[5], reserved, setup0, setup1;
  transfer_t *first, *last;
  void (*callback)(transfer_t *);
  uint32_t unused;
} endpoint_t;

static endpoint_t qh[(NUM_EP + 1) * 2] __attribute__((aligned(4096)));  // [2n] OUT, [2n+1] IN
static transfer_t ep0_data, ep0_ack;
static transfer_t tx_transfer[TX_NUM];
static transfer_t rx_transfer[RX_NUM];
static uint8_t tx_buffer[TX_NUM][TX_SIZE] __attribute__((aligned(32)));
static uint8_t rx_buffer[RX_NUM][RX_SIZE] __attribute__((aligned(32)));
static uint8_t ep0_buffer[8], reply[8];
static uint8_t descriptor[80] __attribute__((aligned(32)));  // what GET_DESCRIPTOR sends

static volatile uint8_t configuration;
static uint32_t ep0_notify;  // ENDPTCOMPLETE bit of an ep0 transfer whose completion we act on
static uint64_t ep0_setup_saved;
static uint8_t line_coding[7];
static volatile uint8_t line_dtr;
static volatile uint32_t line_dtr_ms;
static uint8_t reboot_timer;

// Transmit state: tx_head is the buffer being filled, tx_available what's left in it (0: not
// claimed yet). The code outside the interrupt works on them with the USB interrupt held off
// (usb_irq_off()): the flush timer and a new configuration change them too.
static uint8_t tx_head;
static uint16_t tx_available, tx_packet;
static uint8_t tx_previous_timeout;

// Receive state: completed buffers in arrival order, from rx_tail + 1 to rx_head.
static uint16_t rx_count[RX_NUM], rx_index[RX_NUM], rx_packet;
static volatile uint8_t rx_head, rx_tail;
static uint8_t rx_list[RX_NUM + 1];
static volatile uint32_t rx_available;

// ---- Descriptors (as the Teensy core's usb_desc.c for USB_SERIAL) ----------------------
#define LSB(n) ((n) & 0xFF)
#define MSB(n) ((n) >> 8 & 0xFF)

static const uint8_t device_descriptor[18] = {
    18, 1, 0x00, 0x02,         // device, USB 2.0
    0xEF, 0x02, 0x01,          // class: miscellaneous, with an interface association
    EP0_SIZE, 0xC0, 0x16,      // VID 16C0 (PJRC)
    0x83, 0x04, 0x80, 0x02,    // PID 0483 (Teensyduino Serial), bcdDevice 2.80 (Teensy 4.1)
    1, 2, 3, 1,                // strings: manufacturer, product, serial; 1 configuration
};

static const uint8_t qualifier_descriptor[10] = {10, 6, 0x00, 0x02, 0xEF, 0x02, 0x01, EP0_SIZE, 1, 0};

// For 480 Mbit/s; config_descriptor() patches the packet sizes and interval for 12 Mbit/s.
#define CONFIG_SIZE 75
static const uint8_t config_template[CONFIG_SIZE] = {
    9, 2, CONFIG_SIZE, 0, 2, 1, 0, 0xC0, 50,  // configuration: 2 interfaces, self-powered, 100 mA
    8, 11, 0, 2, 0x02, 0x02, 0x01, 0,         // interface association: interfaces 0-1, CDC ACM
    9, 4, 0, 0, 1, 0x02, 0x02, 0x01, 0,       // interface 0: CDC communication, 1 endpoint
    5, 0x24, 0x00, 0x10, 0x01,                // CDC header, version 1.10
    5, 0x24, 0x01, 0x01, 1,                   // call management: data on interface 1
    4, 0x24, 0x02, 0x06,                      // ACM: line coding, line state, break
    5, 0x24, 0x06, 0, 1,                      // union: interface 0 controls interface 1
    7, 5, 0x80 | ACM_EP, 0x03, ACM_SIZE, 0, 5,          // notifications: interrupt, every 2 ms
    9, 4, 1, 0, 2, 0x0A, 0x00, 0x00, 0,                 // interface 1: CDC data, 2 endpoints
    7, 5, RX_EP, 0x02, LSB(512), MSB(512), 0,           // OUT, bulk
    7, 5, 0x80 | TX_EP, 0x02, LSB(512), MSB(512), 0,    // IN, bulk
};
enum { kAcmInterval = 51, kRxSize = 65, kTxSize = 72 };  // offsets in config_template

static const uint8_t language_string[4] = {4, 3, 0x09, 0x04};  // US English
static uint8_t manufacturer_string[2 + 2 * 11], product_string[2 + 2 * 10], serial_string[2 + 2 * 10];

static void make_string(uint8_t *d, const char *s) {
  int n = 0;
  for (; s[n]; ++n) {
    d[2 + 2 * n] = s[n];
    d[3 + 2 * n] = 0;
  }
  d[0] = 2 + 2 * n;
  d[1] = 3;
}

static bool high_speed(void) { return USB1_PORTSC1 & USB_PORTSC1_HSP; }

// The configuration for the speed we run at (or, other_speed, the other one: descriptor type 7).
static void config_descriptor(uint8_t *d, bool other_speed) {
  memcpy(d, config_template, CONFIG_SIZE);
  if (high_speed() == other_speed) {  // 12 Mbit/s
    d[kAcmInterval] = 16;               // notification interval: 16 ms
    d[kRxSize] = d[kTxSize] = 64;       // bulk packets: 64 bytes
    d[kRxSize + 1] = d[kTxSize + 1] = 0;
  }
  if (other_speed) d[1] = 7;
}

// ---- Transfers ---------------------------------------------------------------------------
static void prepare(transfer_t *t, const void *data, uint32_t len, uint32_t param) {
  const uint32_t a = (uint32_t)data;
  t->next = 1;
  t->status = len << 16 | ACTIVE;
  for (int i = 0; i < 5; ++i) t->pointer[i] = a + 4096 * i;
  t->param = param;
}

// Adds a transfer to an endpoint's chain and primes the endpoint if it is idle (reference manual
// 42.5.6.6.3: the ATDTW tripwire reads ENDPTSTATUS safely while the controller may be advancing).
static void schedule(endpoint_t *ep, uint32_t mask, transfer_t *t) {
  if (ep->callback) t->status |= 1 << 15;  // interrupt on completion
  uint32_t primask;
  __asm__ volatile("mrs %0, primask" : "=r"(primask));
  irq_disable();
  transfer_t *last = ep->last;
  if (last) {
    last->next = (uint32_t)t;
    if (USB1_ENDPTPRIME & mask) goto done;
    uint32_t status;
    const uint32_t start = cycles();
    do {
      USB1_USBCMD |= USB_USBCMD_ATDTW;
      status = USB1_ENDPTSTATUS;
    } while (!(USB1_USBCMD & USB_USBCMD_ATDTW) && cycles() - start < 2400);
    if (status & mask) goto done;  // still running: it will reach t
  } else {
    ep->first = t;
  }
  ep->next = (uint32_t)t;
  ep->status = 0;
  USB1_ENDPTPRIME |= mask;
done:
  ep->last = t;
  if (!primask) irq_enable();
}

// The completed transfers at the start of an endpoint's chain, oldest first, to its callback.
static void run_callbacks(endpoint_t *ep) {
  transfer_t *first = ep->first, *t = first;
  if (!first) return;
  int count = 0;
  for (;;) {
    if (t->status & ACTIVE) {
      ep->first = t;
      break;
    }
    ++count;
    t = (transfer_t *)t->next;
    if ((uint32_t)t == 1) {
      ep->first = ep->last = NULL;
      break;
    }
  }
  while (count--) {
    transfer_t *next = (transfer_t *)first->next;
    ep->callback(first);
    first = next;
  }
}

static void ep0_transmit(const void *data, uint32_t len, bool notify) {
  if (len) {
    prepare(&ep0_data, data, len, 0);
    qh[1].next = (uint32_t)&ep0_data;
    qh[1].status = 0;
    USB1_ENDPTPRIME |= 1 << 16;
    while (USB1_ENDPTPRIME) {
    }
  }
  prepare(&ep0_ack, NULL, 0, 0);
  if (notify) ep0_ack.status |= 1 << 15;
  qh[0].next = (uint32_t)&ep0_ack;  // status stage: the host's empty OUT
  qh[0].status = 0;
  USB1_ENDPTCOMPLETE = 1 << 0 | 1 << 16;
  USB1_ENDPTPRIME |= 1 << 0;
  ep0_notify = notify ? 1 << 0 : 0;
  while (USB1_ENDPTPRIME) {
  }
}

static void ep0_receive(void *data, uint32_t len, bool notify) {
  if (len) {
    prepare(&ep0_data, data, len, 0);
    qh[0].next = (uint32_t)&ep0_data;
    qh[0].status = 0;
    USB1_ENDPTPRIME |= 1 << 0;
    while (USB1_ENDPTPRIME) {
    }
  }
  prepare(&ep0_ack, NULL, 0, 0);
  if (notify) ep0_ack.status |= 1 << 15;
  qh[1].next = (uint32_t)&ep0_ack;  // status stage: our empty IN
  qh[1].status = 0;
  USB1_ENDPTCOMPLETE = 1 << 0 | 1 << 16;
  USB1_ENDPTPRIME |= 1 << 16;
  ep0_notify = notify ? 1 << 16 : 0;
  while (USB1_ENDPTPRIME) {
  }
}

// The code outside the interrupt holds it off while it works on the transfer state.
static void usb_irq_off(void) {
  NVIC_DISABLE_IRQ(IRQ_USB1);
  __asm__ volatile("dsb\n isb" ::: "memory");  // in force before the next instruction
}
static void usb_irq_on(void) {
  __asm__ volatile("" ::: "memory");  // the state written meanwhile is stored first
  NVIC_ENABLE_IRQ(IRQ_USB1);
}

// ---- Serial port: receive -----------------------------------------------------------------
static void rx_queue(int i) {
  prepare(&rx_transfer[i], rx_buffer[i], rx_packet, i);
  schedule(&qh[RX_EP * 2], 1 << RX_EP, &rx_transfer[i]);
}

static void rx_event(transfer_t *t) {
  const int len = rx_packet - (t->status >> 16 & 0x7FFF), i = t->param;
  if (len <= 0) {
    rx_queue(i);
    return;
  }
  rx_count[i] = len;
  rx_index[i] = 0;
  uint32_t head = rx_head;
  if (++head > RX_NUM) head = 0;
  rx_list[head] = i;
  rx_head = head;
  rx_available += len;
}

int usb_serial_available(void) { return rx_available; }

int usb_serial_read(void) {
  int c = -1;
  usb_irq_off();
  uint32_t tail = rx_tail;
  if (tail != rx_head) {
    if (++tail > RX_NUM) tail = 0;
    const int i = rx_list[tail];
    c = rx_buffer[i][rx_index[i]++];
    --rx_available;
    if (rx_index[i] >= rx_count[i]) {  // buffer empty: back to the controller
      rx_tail = tail;
      rx_queue(i);
    }
  }
  usb_irq_on();
  return c;
}

// ---- Serial port: transmit ----------------------------------------------------------------

// Sends the first len bytes of the buffer being filled, and moves on to the next one.
static void tx_send(uint32_t len) {
  transfer_t *t = &tx_transfer[tx_head];
  prepare(t, tx_buffer[tx_head], len, 0);
  schedule(&qh[TX_EP * 2 + 1], 1 << (TX_EP + 16), t);
  if (++tx_head >= TX_NUM) tx_head = 0;
  tx_available = 0;
}

static void tx_flush_timer(void) {  // the USB interrupt, TX_FLUSH_US after the last write
  if (!configuration || !tx_available) return;
  tx_send(TX_SIZE - tx_available);
}

int usb_serial_write_room(void) {
  int sum = 0;
  usb_irq_off();
  for (int i = 0; i < TX_NUM; ++i) {
    if (i != tx_head && !(tx_transfer[i].status & ACTIVE)) sum += TX_SIZE;
  }
  usb_irq_on();
  return sum;
}

int usb_serial_write(const void *data, int n) {
  const uint8_t *p = data;
  int sent = 0;
  while (n > 0) {
    const uint32_t wait_from = millis();
    usb_irq_off();
    while (!tx_available) {  // claim the next buffer once the controller is done with it
      if (!configuration) {
        usb_irq_on();
        return sent;
      }
      if (!(tx_transfer[tx_head].status & ACTIVE)) {
        tx_available = TX_SIZE;
        tx_previous_timeout = 0;
        break;
      }
      usb_irq_on();
      // A host that doesn't read: give up after TX_TIMEOUT_MS, and right away the next times.
      if (tx_previous_timeout) return sent;
      if (millis() - wait_from > TX_TIMEOUT_MS) {
        tx_previous_timeout = 1;
        return sent;
      }
      usb_irq_off();
    }
    uint8_t *dst = tx_buffer[tx_head] + TX_SIZE - tx_available;
    if (n >= tx_available) {  // fills the buffer: send it whole
      memcpy(dst, p, tx_available);
      p += tx_available;
      n -= tx_available;
      sent += tx_available;
      tx_send(TX_SIZE);
      USB1_GPTIMER0CTRL = 0;
    } else {
      memcpy(dst, p, n);
      tx_available -= n;
      sent += n;
      n = 0;
      USB1_GPTIMER0CTRL = USB_GPTIMERCTRL_GPTRUN | USB_GPTIMERCTRL_GPTRST;  // (re)start the flush timer
    }
    usb_irq_on();
  }
  return sent;
}

void usb_serial_flush(void) {
  usb_irq_off();
  if (configuration && tx_available) tx_send(TX_SIZE - tx_available);
  usb_irq_on();
  const uint32_t start = millis();
  for (int i = 0; i < TX_NUM; ++i) {
    while ((tx_transfer[i].status & ACTIVE) && configuration && millis() - start < TX_TIMEOUT_MS) {
    }
  }
}

bool usb_configured(void) { return configuration; }

// As the Teensy's bool(Serial): DTR set for at least 15 ms.
bool usb_serial_connected(void) { return configuration && (line_dtr & 1) && millis() - line_dtr_ms >= 15; }

static void serial_configure(void) {
  USB1_ENDPTFLUSH = 0x001C001C;  // endpoints 2-4, both directions: cancel what they were doing
  while (USB1_ENDPTFLUSH & 0x001C001C) {
  }
  tx_packet = high_speed() ? 512 : 64;
  rx_packet = tx_packet;
  memset(tx_transfer, 0, sizeof tx_transfer);
  memset(rx_transfer, 0, sizeof rx_transfer);
  tx_head = tx_available = 0;
  rx_head = rx_tail = 0;
  rx_available = 0;
  memset(&qh[4], 0, sizeof(endpoint_t) * 6);  // endpoints 2-4
  qh[ACM_EP * 2 + 1].config = ACM_SIZE << 16 | 1 << 29;  // no zero-length packets
  qh[ACM_EP * 2 + 1].next = 1;
  qh[RX_EP * 2].config = rx_packet << 16 | 1 << 29;
  qh[RX_EP * 2].next = 1;
  qh[RX_EP * 2].callback = rx_event;
  qh[TX_EP * 2 + 1].config = tx_packet << 16;  // a transfer of whole packets ends with a zero-length one
  qh[TX_EP * 2 + 1].next = 1;
  for (int i = 0; i < RX_NUM; ++i) rx_queue(i);
  USB1_GPTIMER0CTRL = 0;
  USB1_GPTIMER0LD = TX_FLUSH_US - 1;  // 1 MHz
  USB1_USBINTR |= USB_USBINTR_TIE0;
}

// ---- Control requests (endpoint 0) --------------------------------------------------------
static void ep0_setup(uint64_t setup) {
  const uint16_t request = setup, value = setup >> 16, index = setup >> 32, length = setup >> 48;
  const uint8_t *data = NULL;
  uint32_t len = 0;
  volatile uint32_t *ctrl = &USB1_ENDPTCTRL0 + (index & 0x7F);
  switch (request) {
    case 0x0500:  // SET_ADDRESS
      ep0_receive(NULL, 0, false);
      USB1_DEVICEADDR = USB_DEVICEADDR_USBADR(value) | USB_DEVICEADDR_USBADRA;
      return;
    case 0x0900:  // SET_CONFIGURATION
      configuration = value;
      USB1_ENDPTCTRL2 = 0x00CC0002;  // IN interrupt (OUT unused)
      USB1_ENDPTCTRL3 = 0x000200C8;  // OUT bulk
      USB1_ENDPTCTRL4 = 0x00C80002;  // IN bulk
      serial_configure();
      ep0_receive(NULL, 0, false);
      return;
    case 0x0880:  // GET_CONFIGURATION
      reply[0] = configuration;
      ep0_transmit(reply, 1, false);
      return;
    case 0x0080:  // GET_STATUS (device)
      reply[0] = reply[1] = 0;
      ep0_transmit(reply, 2, false);
      return;
    case 0x0082:  // GET_STATUS (endpoint): halted?
      if ((index & 0x7F) > 7) break;
      reply[0] = (*ctrl & ((index & 0x80) ? USB_ENDPTCTRL_TXS : USB_ENDPTCTRL_RXS)) ? 1 : 0;
      reply[1] = 0;
      ep0_transmit(reply, 2, false);
      return;
    case 0x0302:  // SET_FEATURE (endpoint halt)
    case 0x0102:  // CLEAR_FEATURE (endpoint halt)
      if ((index & 0x7F) > 7) break;
      if (request == 0x0302) *ctrl |= (index & 0x80) ? USB_ENDPTCTRL_TXS : USB_ENDPTCTRL_RXS;
      else  // un-halt, and restart the data toggle as the host does
        *ctrl = (*ctrl & ~((index & 0x80) ? USB_ENDPTCTRL_TXS : USB_ENDPTCTRL_RXS)) |
                ((index & 0x80) ? USB_ENDPTCTRL_TXR : USB_ENDPTCTRL_RXR);
      ep0_receive(NULL, 0, false);
      return;
    case 0x0680:  // GET_DESCRIPTOR
    case 0x0681:
      switch (value) {
        case 0x0100: data = device_descriptor, len = sizeof device_descriptor; break;
        case 0x0600: data = qualifier_descriptor, len = sizeof qualifier_descriptor; break;
        case 0x0200: case 0x0700:
          config_descriptor(descriptor, value == 0x0700);
          data = descriptor, len = CONFIG_SIZE;
          break;
        case 0x0300: data = language_string; break;
        case 0x0301: data = manufacturer_string; break;
        case 0x0302: data = product_string; break;
        case 0x0303: data = serial_string; break;
      }
      if (!data) break;
      if ((value >> 8) == 3) len = data[0];
      if (len > length) len = length;
      if (data != descriptor) memcpy(descriptor, data, len);
      ep0_transmit(descriptor, len, false);
      return;
    case 0x2221:  // CDC SET_CONTROL_LINE_STATE: DTR, RTS
      if (index == 0) {
        line_dtr_ms = millis();
        line_dtr = value;
      }
      ep0_receive(NULL, 0, false);
      return;
    case 0x2321:  // CDC SEND_BREAK
      ep0_receive(NULL, 0, false);
      return;
    case 0x2021:  // CDC SET_LINE_CODING: its 7 bytes follow (ep0_complete())
      if (length != 7) break;
      ep0_setup_saved = setup;
      ep0_receive(ep0_buffer, 7, true);
      return;
    case 0x21A1:  // CDC GET_LINE_CODING
      memcpy(reply, line_coding, 7);
      ep0_transmit(reply, length < 7 ? length : 7, false);
      return;
  }
  USB1_ENDPTCTRL0 = 0x00010001;  // anything else: stall
}

// The data stage of a request we asked to be told about has arrived.
static void ep0_complete(void) {
  const uint16_t request = ep0_setup_saved, index = ep0_setup_saved >> 32;
  if (request == 0x2021 && index == 0) {
    memcpy(line_coding, ep0_buffer, 7);
    if (line_coding[0] == 134 && !line_coding[1] && !line_coding[2] && !line_coding[3]) {
      // 134 baud: reboot into the bootloader, after 80 start-of-frames (10 ms at 480 Mbit/s) so the
      // host gets the status stage first.
      reboot_timer = 80;
      USB1_USBSTS = USB_USBSTS_SRI;
      USB1_USBINTR |= USB_USBINTR_SRE;
    }
  }
}

// ---- Interrupt ----------------------------------------------------------------------------
void usb_isr(void) {
  const uint32_t status = USB1_USBSTS;
  USB1_USBSTS = status;
  if (status & USB_USBSTS_UI) {
    uint32_t setup_status = USB1_ENDPTSETUPSTAT;
    while (setup_status) {
      USB1_ENDPTSETUPSTAT = setup_status;
      uint32_t w1, w2;
      do {  // the setup tripwire: read the 8 setup bytes without a new setup packet overwriting them
        USB1_USBCMD |= USB_USBCMD_SUTW;
        w1 = qh[0].setup0;
        w2 = qh[0].setup1;
      } while (!(USB1_USBCMD & USB_USBCMD_SUTW));
      USB1_USBCMD &= ~USB_USBCMD_SUTW;
      USB1_ENDPTFLUSH = 1 << 16 | 1 << 0;  // cancel what endpoint 0 was doing
      while (USB1_ENDPTFLUSH & (1 << 16 | 1 << 0)) {
      }
      ep0_notify = 0;
      ep0_setup((uint64_t)w2 << 32 | w1);
      setup_status = USB1_ENDPTSETUPSTAT;
    }
    const uint32_t complete = USB1_ENDPTCOMPLETE;
    if (complete) {
      USB1_ENDPTCOMPLETE = complete;
      if (complete & ep0_notify) {
        ep0_notify = 0;
        ep0_complete();
      }
      if (complete & 1 << RX_EP) run_callbacks(&qh[RX_EP * 2]);
    }
  }
  if (status & USB_USBSTS_URI) {  // bus reset: forget every transfer
    USB1_ENDPTSETUPSTAT = USB1_ENDPTSETUPSTAT;
    USB1_ENDPTCOMPLETE = USB1_ENDPTCOMPLETE;
    while (USB1_ENDPTPRIME) {
    }
    USB1_ENDPTFLUSH = 0xFFFFFFFF;
    configuration = 0;
  }
  if (status & USB_USBSTS_TI0) tx_flush_timer();
  if ((USB1_USBINTR & USB_USBINTR_SRE) && (status & USB_USBSTS_SRI) && reboot_timer && !--reboot_timer) {
    reboot_bootloader();
  }
}

// ---- Start ----------------------------------------------------------------------------------
void usb_init(void) {
  // Strings; the serial number from the chip's MAC fuses, as the Teensy (the PC sees the same port).
  make_string(manufacturer_string, "Teensyduino");
  make_string(product_string, "USB Serial");
  uint32_t num = HW_OCOTP_MAC0 & 0xFFFFFF;
  if (num < 10000000) num *= 10;  // the Teensy's workaround for a macOS CDC driver bug
  char digits[11];
  int n = 0;
  for (uint32_t v = num; v; v /= 10) digits[n++] = '0' + v % 10;
  char text[11];
  for (int i = 0; i < n; ++i) text[i] = digits[n - 1 - i];
  text[n] = 0;
  make_string(serial_string, text);

  PMU_REG_3P0 = PMU_REG_3P0_OUTPUT_TRG(0x0F) | PMU_REG_3P0_BO_OFFSET(6) | PMU_REG_3P0_ENABLE_LINREG;  // 3.0 V for the PHY
  CCM_CCGR6 |= CCM_CCGR6_USBOH3(CCM_CCGR_ON);
  USB1_BURSTSIZE = 0x0404;
  // After a reboot without power loss the PHY and controller may still be running: reset them.
  if ((USBPHY1_PWD & (USBPHY_PWD_RXPWDRX | USBPHY_PWD_RXPWDDIFF | USBPHY_PWD_RXPWD1PT1 | USBPHY_PWD_RXPWDENV |
                      USBPHY_PWD_TXPWDV2I | USBPHY_PWD_TXPWDIBIAS | USBPHY_PWD_TXPWDFS)) ||
      (USB1_USBMODE & USB_USBMODE_CM_MASK)) {
    USBPHY1_CTRL_SET = USBPHY_CTRL_SFTRST;
    USB1_USBCMD |= USB_USBCMD_RST;
    while (USB1_USBCMD & USB_USBCMD_RST) {
    }
    NVIC_CLEAR_PENDING(IRQ_USB1);
    USBPHY1_CTRL_CLR = USBPHY_CTRL_SFTRST;
    delay_ms(25);
  }
  USBPHY1_CTRL_CLR = USBPHY_CTRL_CLKGATE;
  USBPHY1_PWD = 0;
  USB1_USBMODE = USB_USBMODE_CM(2) | USB_USBMODE_SLOM;  // device mode; setup lockout off (tripwire instead)
  memset(qh, 0, sizeof qh);
  qh[0].config = EP0_SIZE << 16 | 1 << 15;  // interrupt on setup packets
  qh[1].config = EP0_SIZE << 16;
  USB1_ENDPOINTLISTADDR = (uint32_t)qh;
  USB1_USBINTR = USB_USBINTR_UE | USB_USBINTR_UEE | USB_USBINTR_URE | USB_USBINTR_SLE;
  NVIC_SET_PRIORITY(IRQ_USB1, PRIO_USB);
  NVIC_ENABLE_IRQ(IRQ_USB1);
  USB1_USBCMD = USB_USBCMD_RS;  // connect
}
