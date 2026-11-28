/*
This example shows how to read filtered CAN messages from the bus and send data out at 50 Hz using a hardware timer.
*/

#include "PBR_STM32_FDCAN.h"

static CAN_message_t CAN_outMsg_1;
static CAN_message_t CAN_outMsg_2;
static CAN_message_t CAN_outMsg_3;
static CAN_message_t CAN_inMsg;

STM32_CAN Can(PA_11, PA_12);  // Use PA11/12 pins for FDCAN1 (or PB_12, PB_13 for FDCAN2).

volatile uint8_t Counter = 0;
volatile bool sendFlag = false;

void onTimerISR() {
  // Keep ISRs minimal: flag the main loop instead of calling Serial.print() inside an interrupt
  sendFlag = true;
}

void sendData() {
  uint8_t currentCount = Counter++;  // Wraps naturally from 255 to 0

  CAN_outMsg_1.buf[3] = currentCount;
  Can.write(CAN_outMsg_1);

  CAN_outMsg_2.buf[5] = currentCount;
  Can.write(CAN_outMsg_2);

  CAN_outMsg_3.buf[6] = currentCount;
  Can.write(CAN_outMsg_3);

  Serial.print("Sent: 0x");
  Serial.println(currentCount, HEX);
}

void readCanMessage() {
  Serial.print("Channel:");
  Serial.print(CAN_inMsg.bus);
  if (!CAN_inMsg.flags.extended) {
    Serial.print(" Standard ID: 0x");
  } else {
    Serial.print(" Extended ID: 0x");
  }
  Serial.print(CAN_inMsg.id, HEX);

#if defined(HAL_FDCAN_MODULE_ENABLED)
  if (CAN_inMsg.flags.fd_rateswitch) {
    Serial.print(" [FD-BRS]");
  } else if (CAN_inMsg.flags.fd_frame) {
    Serial.print(" [FD]");
  } else {
    Serial.print(" [CLASSIC]");
  }
#endif

  Serial.print(" Len: ");
  Serial.print(CAN_inMsg.len);
  if (!CAN_inMsg.flags.remote) {
    Serial.print(" buf: ");
    for (uint8_t i = 0; i < CAN_inMsg.len; i++) {
      Serial.print("0x");
      if (CAN_inMsg.buf[i] < 0x10) {
        Serial.print('0');
      }
      Serial.print(CAN_inMsg.buf[i], HEX);
      if (i != (CAN_inMsg.len - 1)) {
        Serial.print(' ');
      }
    }
    Serial.println();
  } else {
    Serial.println(" Data: REMOTE REQUEST FRAME");
  }
}

void setup() {
  Serial.begin(115200);

  // Configure filters before begin() so FDCAN allocates the exact filter banks during init
  Can.setFilterSingleMask(0, 0x153, 0x1FFFFFFF, AUTO);
  Can.setFilterSingleMask(1, 0x613, 0x1FFFFFFF, AUTO);
  Can.setFilterSingleMask(2, 0x615, 0x1FFFFFFF, STD);
  Can.setFilterSingleMask(3, 0x1F0, 0x1FFFFFFF, EXT);

#if defined(HAL_FDCAN_MODULE_ENABLED)
  Can.setFrameFormat(STM32_CAN::FRAME_FORMAT::FD_BRS);
  Can.setNoAckAbort(16);
  Can.setAutoBusOffRecovery(true);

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

  // Initialize static message fields once
  CAN_outMsg_1.id = 0x1A5;
  CAN_outMsg_1.len = 8;
  CAN_outMsg_1.buf[0] = 0x03;
  CAN_outMsg_1.buf[1] = 0x41;
  CAN_outMsg_1.buf[2] = 0x11;

  CAN_outMsg_2.id = 0x7E8;
#if defined(HAL_FDCAN_MODULE_ENABLED)
  CAN_outMsg_2.len = 64;
  CAN_outMsg_2.flags.fd_frame = true;
#else
  CAN_outMsg_2.len = 8;
#endif
  CAN_outMsg_2.buf[0] = 0x03;
  CAN_outMsg_2.buf[1] = 0x41;
  CAN_outMsg_2.buf[3] = 0x21;
  CAN_outMsg_2.buf[7] = 0xFF;

  CAN_outMsg_3.id = 0xA63;
  CAN_outMsg_3.len = 8;
  CAN_outMsg_3.buf[0] = 0x63;
  CAN_outMsg_3.buf[1] = 0x49;
  CAN_outMsg_3.buf[2] = 0x11;
  CAN_outMsg_3.buf[3] = 0x22;
#if defined(HAL_FDCAN_MODULE_ENABLED)
  CAN_outMsg_3.flags.fd_frame = true;
  CAN_outMsg_3.flags.fd_rateswitch = true;
#endif

  // Setup hardware timer to trigger at 50 Hz
#if defined(TIM1)
  TIM_TypeDef *Instance = TIM1;
#else
  TIM_TypeDef *Instance = TIM2;
#endif
  HardwareTimer *SendTimer = new HardwareTimer(Instance);
  SendTimer->setOverflow(50, HERTZ_FORMAT);
#if (STM32_CORE_VERSION_MAJOR < 2)
  SendTimer->attachInterrupt(1, onTimerISR);
  SendTimer->setMode(1, TIMER_OUTPUT_COMPARE);
#else
  SendTimer->attachInterrupt(onTimerISR);
#endif
  SendTimer->resume();

  Serial.println("CAN started");
}

void loop() {
  static uint32_t lastReport = 0;

  if (sendFlag) {
    sendFlag = false;
    sendData();
  }

  while (Can.read(CAN_inMsg)) {
    readCanMessage();
  }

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

    Serial.print("[Status] acks missed: ");
    Serial.print(s.ackErrors);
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