/*
This example sends Classic CAN and CAN-FD frames at a 20 Hz rate using non-blocking millis() timing,
with proper FDCAN initialization order and runtime error tracking.
*/

#include "PBR_STM32_FDCAN.h"
STM32_CAN Can(PA_11, PA_12);  // Use PA11/12 pins for FDCAN1 (or PB_12, PB_13 for FDCAN2).

void setup() {
  Serial.begin(115200);

#if defined(HAL_FDCAN_MODULE_ENABLED)
  // Configure mode and error handling BEFORE Can.begin()
  // Can.setFrameFormat(STM32_CAN::FRAME_FORMAT::CLASSIC);    // Classic CAN only (default)
  // Can.setFrameFormat(STM32_CAN::FRAME_FORMAT::FD_NO_BRS);  // FD mode without baudrate switch
  Can.setFrameFormat(STM32_CAN::FRAME_FORMAT::FD_BRS);  // FD mode with baudrate switch
  Can.setNoAckAbort(16);                                // Abort stuck frames after 16 missed ACKs
  Can.setAutoBusOffRecovery(true);                      // Automatically rejoin bus after bus-off

  // Pass nominal and data bitrates directly to begin() (must not call begin() with 0 args first)
  if (!Can.begin(500000, 1000000)) {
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

  Serial.println("CAN started");
}

void loop() {
  static uint32_t lastSend = 0;
  static uint32_t lastReport = 0;
  static uint8_t Counter = 0;

  // Send 5-frame burst at 20 Hz (every 50 ms)
  if (millis() - lastSend >= 50) {
    lastSend = millis();

    // 1. Standard ID Classic Frame (0x1A5)
    CAN_message_t msg1;  // Fresh struct zeroes all flags and buf[] automatically
    msg1.id = 0x1A5;
    msg1.len = 8;
    msg1.buf[0] = 0x03;
    msg1.buf[1] = 0x41;
    msg1.buf[2] = 0x11;
    msg1.buf[3] = Counter;
    Can.write(msg1);

    // 2. Extended ID Classic Frame (0x1AC32CF5)
    CAN_message_t msg2;
    msg2.id = 0x1AC32CF5;
    msg2.flags.extended = true;
    msg2.len = 8;
    msg2.buf[0] = 0x03;
    msg2.buf[1] = 0x41;
    msg2.buf[3] = 0x21;
    msg2.buf[5] = Counter;
    msg2.buf[7] = 0xFF;
    Can.write(msg2);

    // 3. Extended ID Classic Frame (0xA63 — kept extended flag from original example)
    CAN_message_t msg3;
    msg3.id = 0xA63;
    msg3.flags.extended = true;
    msg3.len = 8;
    msg3.buf[0] = 0x63;
    msg3.buf[1] = 0x49;
    msg3.buf[2] = 0x11;
    msg3.buf[3] = 0x22;
    msg3.buf[6] = Counter;
    Can.write(msg3);

    // 4. Standard ID 64-byte CAN-FD Frame without BRS (0x23)
    CAN_message_t msg4;
    msg4.id = 0x23;
    msg4.buf[0] = 0x03;
    msg4.buf[1] = 0x41;
    msg4.buf[2] = 0x11;
    msg4.buf[3] = 0x33;
    msg4.buf[7] = Counter;
#if defined(HAL_FDCAN_MODULE_ENABLED)
    msg4.len = 64;
    msg4.flags.fd_frame = true;
    msg4.flags.fd_rateswitch = false;
    msg4.buf[52] = 0x03;
    msg4.buf[53] = 0x41;
    msg4.buf[54] = 0x11;
    msg4.buf[59] = 0x33;
    msg4.buf[63] = Counter;
#else
    msg4.len = 8;
#endif
    Can.write(msg4);

    // 5. Standard ID 8-byte CAN-FD Frame WITH Bit Rate Switching (0x55)
    CAN_message_t msg5;
    msg5.id = 0x55;
    msg5.len = 8;
    msg5.buf[0] = 0x03;
    msg5.buf[1] = 0x44;
    msg5.buf[2] = 0x31;
    msg5.buf[3] = 0x53;
    msg5.buf[5] = Counter;
#if defined(HAL_FDCAN_MODULE_ENABLED)
    msg5.flags.fd_frame = true;  // Required whenever fd_rateswitch is true
    msg5.flags.fd_rateswitch = true;
#endif
    Can.write(msg5);

    Counter++;  // uint8_t wraps from 255 to 0 naturally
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

    Serial.print("Sent counter: 0x");
    Serial.print(Counter, HEX);
    Serial.print(" | acks missed: ");
    Serial.print(s.ackErrors);
    Serial.print(" | TEC/REC: ");
    Serial.print(s.txErrorCount);
    Serial.print('/');
    Serial.print(s.rxErrorCount);
    Serial.print(" | last: ");
    Serial.println(Can.errorString());
  }
#endif
}