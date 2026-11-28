/*
Time sync SERVER. Broadcasts a sync frame every 20 ms and tells you WHEN (in this board's micros() timebase)
each client event happened, accurate to a few tens of microseconds.

The only reserved CAN ID is the sync ID (0x000 by default). Every other frame sent by a client with markEvent()
arrives here as an event, carrying the CAN ID the client chose, up to 5 user bytes and the time.
Nothing else is needed: no callbacks, no polling of the CAN peripheral. Clients and server must use the same
baudrate and sync ID. Frames are classic CAN 2.0.
*/

#include "PBR_STM32_FDCAN.h"
STM32_CAN Can(PA_11, PA_12);  // FDCAN1 pins (or PB_12, PB_13 for FDCAN2).

void setup() {
  Serial.begin(115200);

  // Configure time sync server and error handling BEFORE Can.begin()
  Can.timeSyncServer();             // Sync every 20 ms on ID 0x000. Must be called before begin().
  Can.setNoAckAbort(16);            // Abort unacknowledged sync frames after 16 retries if no client is awake yet
  Can.setAutoBusOffRecovery(true);  // Automatically rejoin bus after bus-off

  // Even if the bus runs FD_BRS, timeSync frames are always sent as Classic CAN 2.0
  // Can.setFrameFormat(STM32_CAN::FRAME_FORMAT::FD_BRS);
  if (!Can.begin(500000)) {
    Serial.print("CAN failed to start: ");
    Serial.println(Can.errorString());
    while (1) {
      delay(1000);
    }
  }

  Serial.println("TimeSync Server started");
}

void loop() {
  static uint32_t eventCount = 0;
  static uint32_t lastReport = 0;

  TimeSyncEvent ev;
  while (Can.getTimeSyncEvent(ev)) {
    eventCount++;

    Serial.print("ID 0x");
    Serial.print(ev.id, HEX);
    if (ev.extended) {
      Serial.print(" [EXT]");
    }
    Serial.print("  data");
    for (uint8_t i = 0; i < ev.len; i++) {
      Serial.print(" 0x");
      if (ev.data[i] < 0x10) {
        Serial.print('0');
      }
      Serial.print(ev.data[i], HEX);
    }
    Serial.print("  at ");
    Serial.print(ev.time_us);  // Same timebase and wraparound as micros()
    Serial.print(" us   (");
    Serial.print((int32_t) (micros() - ev.time_us));
    Serial.println(" us ago)");
  }

  // Print sync health & error status once per second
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

    Serial.print("[Server] events: ");
    Serial.print(eventCount);
    Serial.print(" | dropped: ");
    Serial.print(Can.timeSyncDropped());
    Serial.print(" | acks missed: ");
    Serial.print(s.ackErrors);
    Serial.print(" | TEC/REC: ");
    Serial.print(s.txErrorCount);
    Serial.print('/');
    Serial.print(s.rxErrorCount);
    Serial.print(" | last: ");
    Serial.println(Can.errorString());
  }
}