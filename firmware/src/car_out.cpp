#include "car_out.h"
#include "board_pins.h"
#include "settings.h"
#include <Arduino.h>

static bool s_started = false;
static uint32_t s_seq = 0, s_sent = 0;

void carOutBegin() {
  if (s_started || !settings.carOut) return;
  Serial1.begin(CAR_UART_BAUD, SERIAL_8N1, CAR_UART_RX, CAR_UART_TX);
  s_started = true;
}

// Line format (NMEA-style checksum = XOR of the chars between '$' and '*'):
//   $D,<seq>,<steer -1000..1000>,<throttle 0..1000>,<mode 0=stop 1=manual 2=auto>*HH\r\n
void carOutSend(const planner::Decision& d, planner::Mode mode) {
  ++s_seq;
  if (!settings.carOut) return;
  if (!s_started) carOutBegin();
  char body[64];
  int n = snprintf(body, sizeof body, "D,%lu,%d,%d,%d", (unsigned long)s_seq,
                   (int)lroundf(d.steer * 1000), (int)lroundf(d.throttle * 1000), (int)mode);
  uint8_t cs = 0;
  for (int i = 0; i < n; ++i) cs ^= (uint8_t)body[i];
  Serial1.printf("$%s*%02X\r\n", body, cs);
  ++s_sent;
}

uint32_t carOutCount() { return s_sent; }
