/*
Error handling. begin() now checks that a transceiver is present and returns false with a reason if not.
At runtime failures are counted and the most recent one is kept, without any callbacks in the sketch.

Try it: run with the transceiver unplugged (begin fails), then with it plugged in but alone on the bus
(frames are not acknowledged: ackErrors climbs and TX error counter rises to error passive).
*/

#include "PBR_STM32_FDCAN.h"
STM32_CAN Can(PA_11, PA_12);  // FDCAN1 pins. Adjust for your board.

void setup() {
  Serial.begin(115200);

  // Can.setStartupCheck(false);  // skip the transceiver test, e.g. if its standby pin is not wired up yet
  // Can.setNoAckAbort(16);       // give up on a frame after 16 missing ACKs instead of retrying forever
  // Can.setAutoBusOffRecovery(false);

  if (!Can.begin(500000)) {
    Serial.print("CAN failed to start: ");
    Serial.println(Can.errorString());  // e.g. "no transceiver detected ..."
    while (1) {
      delay(1000);
    }  // the peripheral has been released, you could also fix things and call begin() again
  }
  Serial.println("CAN started");
}

void loop() {
  static uint32_t lastSend, lastReport;

  if (millis() - lastSend >= 100) {
    lastSend = millis();
    CAN_message_t msg;
    msg.id = 0x100;
    msg.len = 1;
    msg.buf[0] = (uint8_t) lastSend;
    if (!Can.write(msg)) {  // false: refused because the send queue is full
      Serial.println(Can.errorString());
    }
  }

  if (millis() - lastReport >= 1000) {
    lastReport = millis();
    CAN_stats_t s = Can.getStats();
    Serial.print("acks missed: ");
    Serial.print(s.ackErrors);
    Serial.print("  TEC/REC: ");
    Serial.print(s.txErrorCount);
    Serial.print('/');
    Serial.print(s.rxErrorCount);
    Serial.print("  bus-off x");
    Serial.print(s.busOffEvents);
    Serial.print("  queue full x");
    Serial.print(s.txQueueFull);
    Serial.print("  rx lost x");
    Serial.print(s.rxOverflow);
    Serial.print("  last: ");
    Serial.println(Can.errorString());
    if (s.errorPassive) {
      Serial.println("  (error passive: nobody is acknowledging us, or the bus is noisy)");
    }
    if (s.busOff) {
      Serial.println("  (bus off: recovering)");
    }
  }
}
