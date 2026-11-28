/*
This example reads all Classic CAN and CAN-FD frames from the bus and prints them to Serial,
with proper FDCAN initialization order and periodic health/error reporting.
*/

#include "PBR_STM32_FDCAN.h"
STM32_CAN Can(PB_12, PB_13);  // Use PA11/12 pins for FDCAN1 (or PB_12, PB_13 for FDCAN2).

static CAN_message_t CAN_RX_msg;

void setup() {
  Serial.begin(115200);

#if defined(HAL_FDCAN_MODULE_ENABLED)
  // Configure frame format and bus-off recovery BEFORE Can.begin()
  // Can.setFrameFormat(STM32_CAN::FRAME_FORMAT::CLASSIC);    // Classic CAN only (default)
  // Can.setFrameFormat(STM32_CAN::FRAME_FORMAT::FD_NO_BRS);  // FD mode without baudrate switch
  Can.setFrameFormat(STM32_CAN::FRAME_FORMAT::FD_BRS);  // FD mode with baudrate switch
  Can.setAutoBusOffRecovery(true);                      // Automatically rejoin bus after bus-off

  // Pass nominal and data bitrates directly to begin() (must not call begin() with 0 args first)
  if (!Can.begin(1000000, 5000000)) {
    Serial.print("CAN failed to start: ");
    Serial.println(Can.errorString());
    while (1) {
      delay(1000);
    }
  }
#else
  Can.setAutoBusOffRecovery(true);
  if (!Can.begin(500000)) {
    Serial.println("CAN failed to start");
    while (1) {
      delay(1000);
    }
  }
#endif

  Serial.println("CAN RX started");
}

void loop() {
  static uint32_t rxCount = 0;
  static uint32_t lastReport = 0;

  // Drain all pending frames from the RX queue
  while (Can.read(CAN_RX_msg)) {
    rxCount++;

    Serial.print("Channel:");
    Serial.print(CAN_RX_msg.bus);
    if (!CAN_RX_msg.flags.extended) {
      Serial.print(" Standard ID: 0x");
    } else {
      Serial.print(" Extended ID: 0x");
    }
    Serial.print(CAN_RX_msg.id, HEX);

#if defined(HAL_FDCAN_MODULE_ENABLED)
    if (CAN_RX_msg.flags.fd_rateswitch) {
      Serial.print(" [FD-BRS]");
    } else if (CAN_RX_msg.flags.fd_frame) {
      Serial.print(" [FD]");
    } else {
      Serial.print(" [CLASSIC]");
    }
#endif

    Serial.print(" Len: ");
    Serial.print(CAN_RX_msg.len);

    if (!CAN_RX_msg.flags.remote) {
      Serial.print(" buf: ");
      for (uint8_t i = 0; i < CAN_RX_msg.len; i++) {
        Serial.print("0x");
        if (CAN_RX_msg.buf[i] < 0x10) {
          Serial.print('0');  // Zero-pad single-digit hex bytes for aligned output
        }
        Serial.print(CAN_RX_msg.buf[i], HEX);
        if (i != (CAN_RX_msg.len - 1)) {
          Serial.print(' ');
        }
      }
      Serial.println();
    } else {
      Serial.println(" Data: REMOTE REQUEST FRAME");
    }
  }

  // Print health & error status once per second
#if defined(HAL_FDCAN_MODULE_ENABLED)
  if (millis() - lastReport >= 1000) {
    lastReport = millis();
    CAN_stats_t s = Can.getStats();

    static uint32_t prevErrors = 0;
    uint32_t totalErrors = s.ackErrors + s.bitErrors + s.stuffErrors +
                           s.formErrors + s.crcErrors + s.busOffEvents +
                           s.txQueueFull + s.rxOverflow;

    if (totalErrors == prevErrors && !s.errorPassive && !s.busOff) {
      Can.clearError();
    }
    prevErrors = totalErrors;

    Serial.print("[Status] RX frames: ");
    Serial.print(rxCount);
    Serial.print(" | rx lost: ");
    Serial.print(s.rxOverflow);
    Serial.print(" | TEC/REC: ");
    Serial.print(s.txErrorCount);
    Serial.print('/');
    Serial.print(s.rxErrorCount);
    Serial.print(" | last: ");
    Serial.println(Can.errorString());
  }
#endif
}