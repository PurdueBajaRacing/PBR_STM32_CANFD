# CAN bus Library for Arduino STM32

This is universal CAN library for STM32 Arduino use. Originally this was created to be used with Speeduino EFI and other
CAN bus projects used in car environment. But has since grown into universal CAN bus library for Arduino STM32.
This library should support all STM32 MCUs that are also supported in stm32duino Arduino_Core_STM32 and supports 
up to 3x CAN buses. This library is based on several STM32 CAN example libraries linked below and it has been 
combined with few things from Teensy FlexCAN library to make it compatible with CAN coding projects made for Teensy.

This works with both the classic bxCAN peripheral found in F0, F1, F2, F3, F4, L4, F7 platforms, and FDCAN peripherals found in G0, G4, C0, H5, U5, L5, H7 platforms.

Links to repositories that have helped with this:

https://github.com/nopnop2002/Arduino-STM32-CAN <br>
https://github.com/J-f-Jensen/libraries/tree/master/STM32_CAN <br>
https://github.com/jiauka/STM32F1_CAN <br>
https://github.com/pazi88/STM32_CAN
https://github.com/duckylotl/STM32_CAN/tree/FDCAN

STM32 core: https://github.com/stm32duino/Arduino_Core_STM32

## How to use.
To use this library, CAN module needs to be enabled in HAL drivers. If PIO is used, it's enough
to add `-DHAL_CAN_MODULE_ENABLED` as build flag. With Arduino IDE it's easiest to create `hal_conf_extra.h` file
to same folder with sketch and haven `#define HAL_CAN_MODULE_ENABLED` there. See examples for this.

### Setup
The sketch needs include in the header to use the library.
```Cpp
#include "STM32_CAN.h"
```
Use constructor to set which CAN interface and pins to use.
```Cpp
STM32_CAN Can1( CAN1 ); //by peripheral. Uses first pin defined in arduino PeripheralPins maps
STM32_CAN Can1( PA11 /* rx pin */, PA12 /* tx pin */); //by arduino digital pin number. Finds matching peripheral automatically
STM32_CAN Can1( PA_11, PA_12 ); //by PinName. Finds matching peripheral automatically
```
**Note**: Digital pin and PinName may not be mixed or one will be implicitly converted and possibly causing unintended behavior. PinNames are defined with an underscore between port and pin. Digital pin numbers are aliased with port and pinnumber without an underscore.
Can convert between the two with `digitalPinToPinName()` and `pinNametoDigitalPin()`.

Tx pin may be defined as `PNUM_NOT_DEFINED` (digital pin number) or `NC` (PinName). Then only Rx is setup, allowing a listen only mode.

The original method by choosing from 3 sets of fixed pin combinations can still be used as well for compatibility (not for FDCAN devices).
```Cpp
STM32_CAN Can1( CAN1, DEF );
```
Depending on the STM32 model, there is CAN1, CAN2 and CAN3 available.
The pins are:
 - CAN1
   - DEF: PA11/12
   - ALT: PB8/9
   - ALT_2: PD0/1
 - CAN2
   - DEF: PB12/13
   - ALT: PB5/6
 - CAN3
   - DEF: PA8/15
   - ALT: PB3/4

In constructor you can optionally set TX and RX buffer sizes. Default is 16 messages.
```Cpp
STM32_CAN Can1 (PA_11, PA_12, RX_SIZE_256, TX_SIZE_256);
```

#### Additional settings
Following settings may be changed before starting the driver with `begin()`.
```Cpp
setIRQPriority(uint32_t preemptPriority, uint32_t subPriority); // default: lowest prio
setAutoRetransmission(bool enabled);  //default: true
setRxFIFOLock(bool fifo0locked);      //default: false
setTxBufferMode(TX_BUFFER_MODE mode); //default: FIFO
setTimestampCounter(bool enabled);    //default: false
setMode(MODE mode);                   //default: NORMAL
//only for bxCAN devices
setAutoBusOffRecovery(bool enabled);  //default: false
//only for FDCAN devices
setFrameFormat(FRAME_FORMAT format);  //default: CLASSIC
setTransmitPause(bool enabled);       //default: false
setProtocolException(bool enabled);   //default: true
setExtIdAndMask(uint32_t mask);       //default: 0x1FFFFFFFUL
setFilterGlobalNonMatching(FILTER_ACTION actionStd, FILTER_ACTION actionExt); //default: REJECT, REJECT
setFilterGlobalRTR(bool rejectStdRTR, bool rejectExtRTR); //default: false, false
setCommonClockDiv(uint8_t div);       //default: 1
```
**Note**: `setTimestampCounter()` should always be set `false` on bxCAN devices. Feature is marked as non functioning in Erratas.

#### Start / Stop bus

Before using library commands, begin must be called.
```Cpp
Can1.begin();
```
Optionally baud rate may be passed to start bus right away.
```Cpp
Can1.begin(500000);
```
Or set baud rate by using.
```Cpp
Can1.setBaudRate(500000);
```
500 kbit/s in this case.

`setBaudRate()` may be called before or after begin. Bus starts once begin is called and baud rate settings are valid.

`begin()` and `setBaudRate()` will return `true` if bus was started successfully.

`setBaudRate()` may also be called while running to change baudrate.

For FDCAN devices a 2nd argument may be passed to specify the baud rate for the data phase for switched CAN-FD mode.
```Cpp
Can1.begin(500000, 1000000);
Can1.setBaudRate(500000, 1000000);
```

Call
```Cpp
Can1.end();
```
to stop the bus and release all resources. Will be implicitly called by destructor when freeing object.
Only one STM32_CAN instance can control a CAN Peripheral at one time. It reserves the peripheral from begin() to end().

#### Filters
Filters may only be set after bus is started (`begin()` & `setBaudRate()` was called).

By default bank 0 will receive CAN messages with all IDs. But using filters, we can set the CAN to receive
only specific message IDs. The CAN peripherals have many different methods of defining filters for messages. The different peripherals have different types of filter definitions, so some are only available with those peripherals.
These functions help setting up filters:
```Cpp
bool setFilterSingleMask(uint8_t bank_num, uint32_t id,  uint32_t mask,  IDE std_ext);
bool setFilterDualID    (uint8_t bank_num, uint32_t id1, uint32_t id2,   IDE std_ext1, IDE std_ext2);
//only for bxCAN devices
bool setFilterDualMask  (uint8_t bank_num, uint32_t id1, uint32_t mask1, IDE std_ext1, uint32_t id2, uint32_t mask2, IDE std_ext2);
bool setFilterQuadID    (uint8_t bank_num, uint32_t id1, IDE std_ext1, uint32_t id2, IDE std_ext2, uint32_t id3, IDE std_ext3, uint32_t id4, IDE std_ext4);
//only for FDCAN devices
bool setFilterRange     (uint8_t bank_num, uint32_t id1, uint32_t id2,  IDE std_ext);
```
The simplest one is `setFilterSingleMask`. The others allow setting multiple filters into a single filter bank. When using the functions `setFilterDualMask` and `setFilterQuadID` for extended ids, the 15 LSBs of the ID are always masked out.

Example: we want to receive only messages with standard ID 0x153 and extended ID 0x613, so we use bank 0 and 1.
```Cpp
Can1.setFilterSingleMask( 0, 0x153, 0x7FF, STD);
Can1.setFilterSingleMask( 1, 0x613, 0x1FFFFFFF, EXT);
```
First number is the bank number. Second is message ID. 3rd ID mask. And last one defines ID type: `AUTO`, `STD` or `EXT`.


**Note**: optional args of filter settings allow storing messages into the non-default RxFIFO. `read()` currently only reads from the default FIFO, so messages will not be accessible if sent to other FIFO.

**Note**: the following function allowed setting filters in the past. This function was bugged and did only work as long as optional args filter_mode and filter_scale where not changed.
Its behavior was kept in the broken state for compatibility. It has a 4th arg for ID type, defaults to `AUTO`.
```Cpp
bool setFilter(uint8_t bank_num, uint32_t filter_id, uint32_t mask)
```

To disable a filter bank call (`true` to re-enable it)
```Cpp
Can1.setFilter(bank_num, false);
```

The filter bank layout differs between bxCAN and FDCAN devices. On bxCAN devices there is a single set of filter banks for each instance that is shared between standard and extended filters. On FDCAN devices there are 2 sets of filter banks, one for standard and one for extended filters.

For example, on bxCAN Devices to define a standard and an extended filter the bank number has to be incremented. While on FDCAN both can be set to the 0th bank, since STD and EXT filters have dedicated filter banks.
```Cpp
//bxCAN
Can1.setFilterSingleMask( 0, 0x153, 0x7FF, STD);
Can1.setFilterSingleMask( 1, 0x613, 0x1FFFFFFF, EXT); //using bank 0 here would overwrite above filter
//FDCAN
Can1.setFilterSingleMask( 0, 0x153, 0x7FF, STD);
Can1.setFilterSingleMask( 0, 0x613, 0x1FFFFFFF, EXT); //this does not overwrite above since id type differs
```

This function may be used to detect if filter banks are shared for each id type, or if there are separate banks for each type.
```Cpp
Can1.hasSharedFilterBanks() // true for bxCAN, false for FDCAN
```

The amount of available filter banks can be queried with:
```Cpp
Can1.getFilterBankCount(IDE std_ext)
```
If filter banks are shared, the argument is ignored and there is only a single amount of filter banks.

bxCAN devices with a single CAN have 14, dual CAN devices 28. Driver does split the 28 into 14 for each CAN instance.

For FDCAN devices the filter bank count depends on ID type. Typically there are 28 banks for standard IDs and 14 for extended.


### Main loop
The library defines this structure to describe a CAN message.
```Cpp
typedef struct CAN_message_t {
  uint32_t id = 0;         // can identifier
  uint16_t timestamp = 0;  // time when message arrived
  uint8_t idhit = 0;       // filter that id came from
  struct {
    bool extended = 0;     // identifier is extended (29-bit)
    bool remote = 0;       // remote transmission request packet type
    bool overrun = 0;      // message overrun
    bool reserved = 0;
    //only on FDCAN devices
    bool fd_frame = false;
    bool fd_rateswitch = false;
  } flags;
  uint8_t len = 8;         // length of data
  //buf size is 64 on FDCAN devices
  uint8_t buf[8] = { 0 };  // data
  int8_t mb = 0;           // used to identify mailbox reception
  uint8_t bus = 1;         // used to identify where the message came (CAN1, CAN2 or CAN3)
  bool seq = 0;            // sequential frames
} CAN_message_t;
```

Define variable to store a message
```Cpp
CAN_message_t CAN_msg;
```

To read CAN messages from buffer:
```Cpp
Can1.read(CAN_msg);
```
This will return true if there is messages available on receive buffer.

To write messages to send queue.
```Cpp
Can1.write(CAN_msg);
```
This will return true if there room in the send queue.

## Time synchronization (FDCAN only)
Lets a server learn *when* something happened on a client, to a few tens of microseconds, using only classic CAN 2.0 frames.
Clients never need to know the server's time. No callbacks or polling are needed in the sketch.

```Cpp
// Server
Can.timeSyncServer();              // before begin(). Optional: period in ms (default 20), sync ID (default 0x000)
Can.begin(500000);
TimeSyncEvent ev;
while (Can.getTimeSyncEvent(ev)) { /* ev.id, ev.extended, ev.len, ev.data[], ev.time_us */ }

// Client
Can.timeSyncClient();              // before begin()
Can.begin(500000);
Can.markEvent(0x123);              // or markEvent(0x123, bytes, count) with up to 5 data bytes. Safe from an interrupt.
```
`ev.time_us` is in the server's `micros()` timebase and wraps like `micros()`. See the `TimeSync_Server` and `TimeSync_Client` examples.

How it works: the server sends a 1 byte sync frame every period. Every node latches its FDCAN timestamp counter at the start of
that frame in hardware. When a client marks an event it sends a frame with its own CAN ID whose first 3 data bytes are
{sync sequence, ticks since that sync}. The client's clock offset cancels out, and the server converts its own hardware TX
timestamp of that sync to `micros()` and adds the delta. The frame can be sent any time later, queueing delay does not matter.

Notes:
 - The sync ID is the only reserved ID (standard 11 bit). Every other frame from a client is an event; IDs are yours to choose (11 or 29 bit) but two clients must never share one.
 - Call the setup functions before `begin()`. All nodes must use the same baudrate and sync ID.
 - An event frame has 3 bytes of sync info and up to 5 user bytes. A frame with fewer than 3 data bytes is not an event and still comes out of `read()` on the server.
 - A client uses its highest standard filter bank for the sync ID; `getFilterBankCount(STD)` returns one less there.
 - The timestamp tick is ~8 us (a function of the baudrate only). Clients refuse to report if their last sync is older than ~250 ms.
 - `timeSyncDropped()` counts events the server could not resolve. Changing the baudrate while running changes the tick length.
 - Not supported on STM32C5, whose HAL uses a different FDCAN API than this library.

## Error handling (FDCAN only)
`begin()` returns `false` when something is wrong and `getLastError()` / `errorString()` say what:

```Cpp
if (!Can.begin(500000)) { Serial.println(Can.errorString()); }
```
Startup failures: `CAN_ERR_NO_TRANSCEIVER`, `CAN_ERR_BUS_STUCK_DOMINANT`, `CAN_ERR_INVALID_PINS`, `CAN_ERR_PERIPHERAL_BUSY`, `CAN_ERR_BAUDRATE`, `CAN_ERR_INIT`.
A failed `begin()` releases the peripheral so it can be called again.

**Transceiver check.** A controller can't sense its transceiver directly, so the library drives the TX pin by hand (test mode, only possible
before the peripheral joins the bus) and checks the RX pin: with TX recessive RX must be seen recessive (else the bus/RX is held dominant),
then with TX dominant for ~4 us RX must follow (else the signal never got through a transceiver: absent, unpowered, in standby, or a broken wire).
 - It briefly disturbs a frame that happens to be in flight on a live bus.
 - It is skipped in loopback and silent mode. Turn it off with `setStartupCheck(false)`, e.g. if the transceiver's standby pin is driven by the sketch and it isn't awake yet.

**At runtime** nothing is thrown, failures are counted and the latest is remembered:
```Cpp
CAN_stats_t s = Can.getStats();   // ackErrors, bit/stuff/form/crcErrors, busOffEvents, txAborted, txQueueFull, rxOverflow,
                                  // txErrorCount, rxErrorCount, errorPassive, busOff
Can.getLastError();  Can.clearError();  Can.resetStats();  Can.isBusOff();
```
 - `write()` returns `false` if the frame was refused because the send queue is full (`CAN_ERR_TX_QUEUE_FULL`).
 - A frame nobody acknowledges is retried by the hardware forever (standard CAN). Each failed attempt counts in `ackErrors` and sets `CAN_ERR_TX_NO_ACK`.
   `setNoAckAbort(n)` instead discards everything pending after `n` consecutive missing ACKs (counted in `txAborted`). Each retry raises an interrupt.
   Receiving any frame resets the count, since then someone else is on the bus. `setAutoRetransmission(false)` gives one-shot transmission.
 - After bus-off the node rejoins the bus by itself (`setAutoBusOffRecovery(false)` to disable). Watch `busOffEvents`.
 - See the `ErrorHandling` example.

