/*
Time sync CLIENT. The client never needs to know the server's time: it just calls markEvent() when
something happens and the server works out when that was.

markEvent() is safe to call from an interrupt, so the timestamp is taken within a microsecond or two of the
event. It returns false until the first sync frame has arrived (or if the last one is older than ~250 ms).
Pick any CAN ID except the sync ID; it just must not be used by another node. You can attach up to 5 data bytes.
Clients and server must use the same baudrate and sync ID.
*/

#include "PBR_STM32_FDCAN.h"
STM32_CAN Can(PA_11, PA_12);  // FDCAN1 pins (or PB_12, PB_13 for FDCAN2).

#ifndef USER_BTN
#define USER_BTN PC13  // Nucleo user button on most boards
#endif

volatile uint32_t eventsSent = 0;
volatile uint32_t eventsDropped = 0;

void onButton() {
  // markEvent() is interrupt-safe; avoid Serial.print() inside the ISR
  if (Can.markEvent(0x123)) {  // Optional: markEvent(0x123, bytes, count) with up to 5 bytes
    eventsSent++;
  } else {
    eventsDropped++;
  }
}

void setup() {
  Serial.begin(115200);

  // Configure time sync client and error handling BEFORE Can.begin()
  Can.timeSyncClient();             // Default sync ID 0x000. Must be called before begin().
  Can.setNoAckAbort(16);            // Abort pending TX frames after 16 missed ACKs
  Can.setAutoBusOffRecovery(true);  // Automatically rejoin bus after bus-off

  // Even if the server/bus runs FD_BRS, timeSync frames are always sent as Classic CAN 2.0
  // Can.setFrameFormat(STM32_CAN::FRAME_FORMAT::FD_BRS);
  if (!Can.begin(500000)) {
    Serial.print("CAN failed to start: ");
    Serial.println(Can.errorString());
    while (1) {
      delay(1000);
    }
  }

  pinMode(USER_BTN, INPUT);
  attachInterrupt(digitalPinToInterrupt(USER_BTN), onButton, FALLING);

  Serial.println("TimeSync Client started");
}

void loop() {
  static uint32_t lastReport = 0;

  // Print sync status, sent/dropped event counts, and bus health once per second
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

    Serial.print("Sync valid: ");
    Serial.print(Can.timeSyncValid() ? "YES" : "NO");
    Serial.print(" | sent: ");
    Serial.print(eventsSent);
    Serial.print(" | dropped (no sync): ");
    Serial.print(eventsDropped);
    Serial.print(" | acks missed: ");
    Serial.print(s.ackErrors);
    Serial.print(" | last: ");
    Serial.println(Can.errorString());
  }
}