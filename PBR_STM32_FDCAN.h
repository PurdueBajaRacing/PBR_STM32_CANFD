/*
This is universal CAN library for STM32 that was made to be used with Speeduino EFI and in my other projects.
It should support all STM32 MCUs that are also supported in stm32duino Arduino_Core_STM32 and supports up to 3x CAN buses.
The library is created because at least currently (year 2021) there is no official CAN library in the STM32 core.
This library is based on several STM32 CAN example libraries linked below and it has been combined with few
things from Teensy FlexCAN library to make it compatible with CAN coding projects made for Teensy.
Links to repositories that have helped with this:
https://github.com/nopnop2002/Arduino-STM32-CAN
https://github.com/J-f-Jensen/libraries/tree/master/STM32_CAN
https://github.com/jiauka/STM32F1_CAN

STM32 core: https://github.com/stm32duino/Arduino_Core_STM32

IMPORTANT NOTE! To use this library, CAN module needs to be enabled in HAL drivers. If PIO is used, it's enough
to add -DHAL_CAN_MODULE_ENABLED as build flag. With Arduino IDE it's easiest to create hal_conf_extra.h -file
to same folder with sketch and haven #define HAL_CAN_MODULE_ENABLED there. See examples for this.
*/

#ifndef STM32_CAN_H
#define STM32_CAN_H

#include <Arduino.h>

/** Handling special cases for IRQ Handlers */
#if defined(STM32F0xx)
#if defined(STM32F042x6) || defined(STM32F072xB) || defined(STM32F091xC) || defined(STM32F098xx)

/**
   * NOTE: STM32F0 share IRQ Handler with HDMI CEC
   * and there is only a single IRQ Handler not 4
   * CEC_CAN_IRQn | CEC_CAN_IRQHandler
   * 
   * define all in one alias for IRQn and Handler
   */
#define CAN1_IRQn_AIO CEC_CAN_IRQn
#define CAN1_IRQHandler_AIO CEC_CAN_IRQHandler
/**
   * NOTE: CAN IRQ is shared with CEC
   * To use CEC with CAN declare:
   * CEC_HandleTypeDef * phcec;
   * and point to your CEC handle.
   * Internal IRQ Handler will call CEC Handler as well.
   */
#define STM32_CAN1_SHARED_WITH_CEC

#endif
#endif

#if defined(STM32F1xx)
#if defined(STM32F103x6) || defined(STM32F103xB) || defined(STM32F103xE) || defined(STM32F103xG)
/**
 * NOTE: STM32F103xx uses shared IRQ Handler with USB
 * USB_HP_CAN1_TX_IRQn  | USB_HP_CAN1_TX_IRQHandler
 * USB_LP_CAN1_RX0_IRQn | USB_LP_CAN1_RX0_IRQHandler
 * 
 * the CMSIS files define already aliases for the CAN *_IRQHandler and *_IRQn
 * conforming with standard naming convention:
 * CAN1_TX_IRQn  | CAN1_TX_IRQHandler
 * CAN1_RX0_IRQn | CAN1_RX0_IRQHandler
 * 
 * when USB is enabled the USBDevice driver also implements these making a concurrent use impossible.
 * 
 * Following are unaffected:
 * CAN1_RX1_IRQn | CAN1_RX1_IRQHandler
 * CAN1_SCE_IRQn | CAN1_SCE_IRQHandler
 */

#ifdef USBCON
#define STM32_CAN1_TX_RX0_BLOCKED_BY_USB
#endif

#endif
#endif

#if defined(STM32F3xx)
#if defined(STM32F302x8) || defined(STM32F302xC) || defined(STM32F302xE) || defined(STM32F303xC) || defined(STM32F303xE)

/**
   * NOTE: STM32F3 with USB share IRQ Handler with it
   * USB_HP_CAN_TX_IRQn  | USB_HP_CAN_TX_IRQHandler
   * USB_LP_CAN_RX0_IRQn | USB_LP_CAN_RX0_IRQHandler
   * 
   * the CMSIS files define already aliases for the CAN *_IRQHandler and *_IRQn
   * missing peripheral index:
   * CAN_TX_IRQn  | CAN_TX_IRQHandler
   * CAN_RX0_IRQn | CAN_RX0_IRQHandler
   * 
   * when USB is enabled the USBDevice driver also implements these making a concurrent use impossible.
   * 
   * Following are unaffected:
   * CAN_RX1_IRQn | CAN_RX1_IRQHandler
   * CAN_SCE_IRQn | CAN_SCE_IRQHandler
   * 
   * define more aliases with peripheral index
   */

#define CAN1_TX_IRQn USB_HP_CAN_TX_IRQn
#define CAN1_RX0_IRQn USB_LP_CAN_RX0_IRQn
#define CAN1_RX1_IRQn CAN_RX1_IRQn
#define CAN1_SCE_IRQn CAN_SCE_IRQn

#define CAN1_TX_IRQHandler USB_HP_CAN_TX_IRQHandler
#define CAN1_RX0_IRQHandler USB_LP_CAN_RX0_IRQHandler
#define CAN1_RX1_IRQHandler CAN_RX1_IRQHandler
#define CAN1_SCE_IRQHandler CAN_SCE_IRQHandler

/** NOTE: USE_USB_INTERRUPT_REMAPPED may be used to use 
   * different USB IRQs and not block the CAN IRQ handlers */
#if defined(USBCON) && !defined(USE_USB_INTERRUPT_REMAPPED)
#define STM32_CAN1_TX_RX0_BLOCKED_BY_USB
#endif

#elif defined(STM32F303x8) || defined(STM32F328xx) || defined(STM32F334x8) || defined(STM32F358xx) || defined(STM32F373xC) || defined(STM32F378xx) || defined(STM32F398xx)

/**
   * NOTE: STM32F3 without USB define symbols without peripheral index
   * define more aliases with peripheral index
   */

#define CAN1_TX_IRQn CAN_TX_IRQn
#define CAN1_RX0_IRQn CAN_RX0_IRQn
#define CAN1_RX1_IRQn CAN_RX1_IRQn
#define CAN1_SCE_IRQn CAN_SCE_IRQn

#define CAN1_TX_IRQHandler CAN_TX_IRQHandler
#define CAN1_RX0_IRQHandler CAN_RX0_IRQHandler
#define CAN1_RX1_IRQHandler CAN_RX1_IRQHandler
#define CAN1_SCE_IRQHandler CAN_SCE_IRQHandler
#endif
#endif

#if defined(STM32U5xx) || defined(STM32L5xx) || defined(STM32C0xx)
//single FDCAN platforms, alias clock enable macro
#define __HAL_RCC_FDCAN_CLK_ENABLE __HAL_RCC_FDCAN1_CLK_ENABLE
#define __HAL_RCC_FDCAN_CLK_DISABLE __HAL_RCC_FDCAN1_CLK_DISABLE
#endif
#if defined(STM32C0xx) && !defined(RCC_PERIPHCLK_FDCAN)
#define RCC_PERIPHCLK_FDCAN RCC_PERIPHCLK_FDCAN1
#endif

#if defined(HAL_CAN_MODULE_ENABLED)
#if defined(STM32_CAN1_TX_RX0_BLOCKED_BY_USB) && !defined(STM32_CAN_USB_WORKAROUND_POLLING)
#error "USB and CAN interrupts are shared on the F1/F3 platform, driver is not compatible with USBDevice of Arduino core. Can define STM32_CAN_USB_WORKAROUND_POLLING to disable error msg and call STM32_CAN_Poll_IRQ_Handler to poll for Tx IRQ events. Only use FIFO 1."
#elif defined(USBCON) && defined(STM32_CAN_USB_WORKAROUND_POLLING)
#warning "CAN IRQ Handler is used by USBDevice driver, call STM32_CAN_Poll_IRQ_Handler() frequently to handle CAN events."
extern "C" void STM32_CAN_Poll_IRQ_Handler(void);
#define CAN_FILTER_DEFAULT_FIFO CAN_FILTER_FIFO1
#define CAN_FILTER_DEFAULT_ACTION STORE_FIFO1
#else
#define CAN_FILTER_DEFAULT_FIFO CAN_FILTER_FIFO0
#define CAN_FILTER_DEFAULT_ACTION STORE_FIFO0
#endif

#elif defined(HAL_FDCAN_MODULE_ENABLED)
#define CAN_FILTER_DEFAULT_FIFO FDCAN_FILTER_FIFO0
#define CAN_FILTER_DEFAULT_ACTION STORE_FIFO0
#endif
#if defined(STM32G0xx) || defined(STM32G4xx) || defined(STM32H5xx) || defined(STM32U5xx) || defined(STM32L5xx) || defined(STM32C0xx)
#define STM32_FDCAN_MEM_LAYOUT_FIXED

#elif defined(STM32H7xx)
#define STM32_FDCAN_HAS_CLOCK_CALIBRATION_UNIT
#define STM32_FDCAN_MEM_LAYOUT_CONFIGURABLE
#endif

// This struct is directly copied from Teensy FlexCAN library to retain compatibility with it. Not all are in use with STM32.
// Source: https://github.com/tonton81/FlexCAN_T4/

typedef struct CAN_message_t {
  uint32_t id = 0;         // can identifier
  uint16_t timestamp = 0;  // time when message arrived
  uint8_t idhit = 0;       // filter that id came from

  struct {
    bool extended = 0;  // identifier is extended (29-bit)
    bool remote = 0;    // remote transmission request packet type
    bool overrun = 0;   // message overrun
    bool reserved = 0;
    bool fd_frame = false;
    bool fd_rateswitch = false;
    bool tx_event = false;  // FDCAN only: capture a hardware TX timestamp for this frame (used by time sync)
  } flags;

  uint8_t len = 8;  // length of data
#if defined(HAL_CAN_MODULE_ENABLED)
  uint8_t buf[8] = {0};  // data
#elif defined(HAL_FDCAN_MODULE_ENABLED)
  uint8_t buf[64] = {0};  // data
#endif
  int8_t mb = 0;       // used to identify mailbox reception
  uint8_t bus = 1;     // used to identify where the message came (CAN1, CAN2 or CAN3)
  bool seq = 0;        // sequential frames
  uint8_t marker = 0;  // FDCAN only: message marker echoed in the TX event (used by time sync)
} CAN_message_t;

#if defined(HAL_FDCAN_MODULE_ENABLED)
/** Reason for the most recent failure, see getLastError(). */
typedef enum CAN_error_t : uint8_t {
  CAN_ERR_NONE = 0,
  /* begin() failures */
  CAN_ERR_NO_TRANSCEIVER,      // TX does not reach RX: no transceiver, unpowered, in standby, or wiring broken
  CAN_ERR_BUS_STUCK_DOMINANT,  // RX never recessive: CANH/CANL shorted, or RX line held low
  CAN_ERR_INVALID_PINS,        // rx/tx pins don't map to a CAN peripheral
  CAN_ERR_PERIPHERAL_BUSY,     // that CAN peripheral is already used by another instance
  CAN_ERR_BAUDRATE,            // baudrate can't be generated exactly from the peripheral clock
  CAN_ERR_INIT,                // HAL refused to initialize/start the peripheral
  /* runtime */
  CAN_ERR_TX_NO_ACK,      // our frame was not acknowledged by anyone: alone on the bus, wrong baudrate or broken wiring
  CAN_ERR_TX_QUEUE_FULL,  // write() had no room, frame was not sent
  CAN_ERR_BUS_OFF,        // too many transmit errors, node disconnected itself from the bus
  CAN_ERR_RX_OVERFLOW,    // received frames were lost because they weren't read fast enough
  CAN_ERR_BIT,            // bus level differs from what we transmitted
  CAN_ERR_STUFF,          // bit stuffing violation (noise, wrong baudrate)
  CAN_ERR_FORM,           // frame format violation
  CAN_ERR_CRC,            // CRC mismatch
  CAN_ERR_RAM_ACCESS      // message RAM failure
} CAN_error_t;

/** Counters since begin() (or resetStats()) and the live state of the node. */
typedef struct CAN_stats_t {
  uint32_t ackErrors;  // transmissions nobody acknowledged (each retry counts)
  uint32_t bitErrors, stuffErrors, formErrors, crcErrors;
  uint32_t busOffEvents;
  uint32_t txAborted;    // frames discarded by setNoAckAbort()
  uint32_t txQueueFull;  // frames refused because the send queue was full
  uint32_t rxOverflow;   // received frames lost (hardware FIFO or read() queue full)
  uint8_t txErrorCount;  // live transmit error counter (>127: error passive, >255: bus off)
  uint8_t rxErrorCount;  // live receive error counter
  bool errorPassive;
  bool busOff;
} CAN_stats_t;
#endif

#if defined(HAL_FDCAN_MODULE_ENABLED)
/** One frame sent by a time sync client with markEvent(), as seen by the time sync server. */
typedef struct TimeSyncEvent {
  uint32_t id;       // CAN ID the client sent it with (this is the event's identity)
  bool extended;     // true if it was a 29 bit ID
  uint8_t len;       // number of user data bytes, 0..5 (classic) or 0..61 (FD)
  uint8_t data[61];  // user data bytes
  uint32_t time_us;  // when the event happened, in the SERVER's micros() timebase (wraps like micros())
  bool synced;
} TimeSyncEvent;
#endif

typedef struct {
  uint32_t baudrate;
  uint16_t prescaler;
  uint8_t time_quanta;
  uint8_t timeseg1;
  uint8_t timeseg2;
} Baudrate_entry_t;

typedef enum CAN_PINS { DEF,
                        ALT,
                        ALT_2,
} CAN_PINS;

typedef enum RXQUEUE_TABLE {
  RX_SIZE_2 = (uint16_t) 2,
  RX_SIZE_4 = (uint16_t) 4,
  RX_SIZE_8 = (uint16_t) 8,
  RX_SIZE_16 = (uint16_t) 16,
  RX_SIZE_32 = (uint16_t) 32,
  RX_SIZE_64 = (uint16_t) 64,
  RX_SIZE_128 = (uint16_t) 128,
  RX_SIZE_256 = (uint16_t) 256,
  RX_SIZE_512 = (uint16_t) 512,
  RX_SIZE_1024 = (uint16_t) 1024
} RXQUEUE_TABLE;

typedef enum TXQUEUE_TABLE {
  TX_SIZE_2 = (uint16_t) 2,
  TX_SIZE_4 = (uint16_t) 4,
  TX_SIZE_8 = (uint16_t) 8,
  TX_SIZE_16 = (uint16_t) 16,
  TX_SIZE_32 = (uint16_t) 32,
  TX_SIZE_64 = (uint16_t) 64,
  TX_SIZE_128 = (uint16_t) 128,
  TX_SIZE_256 = (uint16_t) 256,
  TX_SIZE_512 = (uint16_t) 512,
  TX_SIZE_1024 = (uint16_t) 1024
} TXQUEUE_TABLE;

/* Teensy FlexCAN uses Mailboxes for different RX filters, but in STM32 there is Filter Banks. These work practically same way,
so the Filter Banks are named as mailboxes in "setMBFilter" -functions, to retain compatibility with Teensy FlexCAN library.
*/
typedef enum CAN_BANK {
  MB0 = 0,
  MB1 = 1,
  MB2 = 2,
  MB3 = 3,
  MB4 = 4,
  MB5 = 5,
  MB6 = 6,
  MB7 = 7,
  MB8 = 8,
  MB9 = 9,
  MB10 = 10,
  MB11 = 11,
  MB12 = 12,
  MB13 = 13,
  MB14 = 14,
  MB15 = 15,
  MB16 = 16,
  MB17 = 17,
  MB18 = 18,
  MB19 = 19,
  MB20 = 20,
  MB21 = 21,
  MB22 = 22,
  MB23 = 23,
  MB24 = 24,
  MB25 = 25,
  MB26 = 26,
  MB27 = 27
} CAN_BANK;

typedef enum CAN_FLTEN {
  ACCEPT_ALL = 0,
  REJECT_ALL = 1
} CAN_FLTEN;

typedef enum IDE {
  STD = 0,
  EXT = 1,
  AUTO = 2
} IDE;

typedef struct {
  void *__this;
#if defined(HAL_CAN_MODULE_ENABLED)
  CAN_HandleTypeDef handle;
#elif defined(HAL_FDCAN_MODULE_ENABLED)
  FDCAN_HandleTypeDef handle;
#endif
  uint32_t bus;
} stm32_can_t;

class STM32_CAN {

public:
  enum MODE {
#if defined(HAL_CAN_MODULE_ENABLED)
    NORMAL = CAN_MODE_NORMAL,
    SILENT = CAN_MODE_SILENT,
    SILENT_LOOPBACK = CAN_MODE_SILENT_LOOPBACK,
    LOOPBACK = CAN_MODE_LOOPBACK
#elif defined(HAL_FDCAN_MODULE_ENABLED)
    NORMAL = FDCAN_MODE_NORMAL,
    /** alias of CAN names for compatibility */
    SILENT = FDCAN_MODE_BUS_MONITORING,
    SILENT_LOOPBACK = FDCAN_MODE_INTERNAL_LOOPBACK,
    LOOPBACK = FDCAN_MODE_EXTERNAL_LOOPBACK,
    /** FDCAN names */
    BUS_MONITORING = FDCAN_MODE_BUS_MONITORING,             /**SILENT */
    INTERNAL_LOOPBACK = FDCAN_MODE_INTERNAL_LOOPBACK,       /**SILENT LOOPBACK*/
    EXTERNAL_LOOPBACK = FDCAN_MODE_EXTERNAL_LOOPBACK,       /** LOOPBACK */
    RESTRICTED_OPERATION = FDCAN_MODE_RESTRICTED_OPERATION, /** Like NORMAL, but no active error or overload frames */
#endif
  };

  enum FILTER_ACTION {
    STORE_FIFO0,
    STORE_FIFO1,
#if defined(HAL_FDCAN_MODULE_ENABLED)
    REJECT,
    HIGH_PRIORITY, /** No storage, just set IRQ flag*/
    STORE_FIFO0_HIGH_PRIORITY,
    STORE_FIFO1_HIGH_PRIORITY,
#ifdef FDCAN_FILTER_TO_RXBUFFER
    STORE_RX_BUFFER,
#endif
#endif
  };

  enum TX_BUFFER_MODE {
#if defined(HAL_CAN_MODULE_ENABLED)
    FIFO = ENABLE,  /** Sequential transfers order */
    QUEUE = DISABLE /** Sequence based on msg ID priorities. Only effects hardware queue. */
#elif defined(HAL_FDCAN_MODULE_ENABLED)
    FIFO = FDCAN_TX_FIFO_OPERATION,  /** Sequential transfers order */
    QUEUE = FDCAN_TX_QUEUE_OPERATION /** Sequence based on msg ID priorities. Only effects hardware queue. */
#endif
  };

#if defined(HAL_FDCAN_MODULE_ENABLED)
  enum FRAME_FORMAT {
    CLASSIC = FDCAN_FRAME_CLASSIC,
    FD_NO_BRS = FDCAN_FRAME_FD_NO_BRS,
    FD_BRS = FDCAN_FRAME_FD_BRS
  };
#endif

  // Default buffer sizes are set to 16. But this can be changed by using constructor in main code.
  STM32_CAN(uint32_t rx, uint32_t tx = PNUM_NOT_DEFINED, RXQUEUE_TABLE rxSize = RX_SIZE_16, TXQUEUE_TABLE txSize = TX_SIZE_16);
  STM32_CAN(PinName rx, PinName tx = NC, RXQUEUE_TABLE rxSize = RX_SIZE_16, TXQUEUE_TABLE txSize = TX_SIZE_16);

  ~STM32_CAN();
  /**-------------------------------------------------------------
 *     setup functions
 *     no effect after begin()
 * -------------------------------------------------------------
 */
  void setIRQPriority(uint32_t preemptPriority, uint32_t subPriority);

  /** send message again on arbitration failure */
  void setAutoRetransmission(bool enabled);

  /** If locked incoming msg is dropped when fifo is full,
     *  when unlocked last msg in fifo is overwritten
     *  2nd arg has no effect, setting effects both fifos */
  void setRxFIFOLock(bool fifo0locked, bool fifo1locked = true);
  void setTxBufferMode(TX_BUFFER_MODE mode);
  void setTimestampCounter(bool enabled);

#if defined(HAL_FDCAN_MODULE_ENABLED)
  /**-------------------------------------------------------------
 *     error handling (FDCAN only)
 *
 *     begin() returns false when something is wrong and getLastError() says what:
 *       if (!can.begin(500000)) { Serial.println(can.errorString()); }
 *     Startup check (default on): before joining the bus the transceiver is tested by briefly (~4 us)
 *     driving TX dominant and checking that RX follows. This disturbs a frame that happens to be in flight
 *     on a live bus. Skipped in loopback and silent mode. Disable with setStartupCheck(false), for example
 *     when the transceiver's standby pin is controlled by the sketch and the transceiver isn't awake yet.
 *     A failed begin() releases the peripheral, so it can be called again.
 *
 *     At runtime, errors are counted in getStats() and the most recent one is kept in getLastError().
 *     write() returns false if the frame was refused (queue full). A frame that is accepted but never
 *     acknowledged is retried by the hardware until someone acks it (standard CAN behaviour);
 *     setNoAckAbort(n) discards pending frames after n consecutive missing ACKs instead.
 *     Each retry raises an interrupt, a stuck frame costs a few percent CPU on a fast bus.
 * -------------------------------------------------------------
 */
  void setStartupCheck(bool enabled);             // before begin(), default true
  void setAutoBusOffRecovery(bool enabled);       // default true: rejoin the bus after bus-off (hardware waits 128x11 recessive bits)
  void setNoAckAbort(uint8_t consecutiveNoAcks);  // default 0 = never abort, keep retrying

  CAN_error_t getLastError() {
    return es.last;
  }

  void clearError() {
    es.last = CAN_ERR_NONE;
  }

  static const char *errorString(CAN_error_t e);

  const char *errorString() {
    return errorString(es.last);
  }

  CAN_stats_t getStats();
  void resetStats();
  bool isBusOff();

  /** Used from interrupt handlers, not for use in sketches. */
  void onProtocolError(uint32_t halErrorCode);
  void onErrorStatus(uint32_t errorStatusITs);

  void errRxFifoLost() {
    es.rxOver++;
    es.last = CAN_ERR_RX_OVERFLOW;
  }

  void errBusAlive() {
    es.consecAck = 0;
  }
#endif

#if defined(HAL_FDCAN_MODULE_ENABLED)
  /**-------------------------------------------------------------
 *     time sync (FDCAN only, classic 2.0 frames, no extra code needed in the sketch)
 *     call before begin(). Every node must use the same baudrate and syncId.
 *
 *     The only reserved CAN ID is syncId (standard 11 bit, default 0x000 = highest priority).
 *     Every other frame on the bus is a time stamped event frame.
 *
 *     SERVER: sends a sync frame every period_ms and receives every event frame.
 *       can.timeSyncServer();  can.begin(500000);
 *       TimeSyncEvent ev;  while (can.getTimeSyncEvent(ev)) { ... ev.id, ev.time_us ... }
 *
 *     CLIENT: needs no knowledge of the server's time.
 *       can.timeSyncClient();  can.begin(500000);
 *       can.markEvent(0x123);                      // CAN ID 0x123, at the time of this call
 *       can.markEvent(0x123, bytes, 3);            // with up to 5 user data bytes
 *
 *     Clients choose their own IDs, they just must not be shared by two clients. An event frame carries
 *     3 bytes of sync information, which leaves 5 bytes for user data. The client's highest standard
 *     filter bank is used internally for the sync frame and is not available to the user.
 * -------------------------------------------------------------
 */
  void timeSyncServer(uint16_t period_ms = 20, uint16_t syncId = 0x000);
  void timeSyncClient(uint16_t syncId = 0x000);

  /** SERVER: pops the oldest pending event. Returns false if there is none. */
  bool getTimeSyncEvent(TimeSyncEvent &ev);

  /** CLIENT: timestamp "now" and send an event frame with CAN ID id (> 0x7FF = extended ID).
     *  len is at most 5. Returns false if no recent sync has been received yet (or it is older than
     *  ~250 ms), if the ID is the sync ID, or if the frame could not be queued. Safe to call from an interrupt. */
  bool markEvent(uint32_t id, const uint8_t *data = nullptr, uint8_t len = 0, bool fd = false);
  /** CLIENT: same, but for a time previously captured with timestampNow() (e.g. in a GPIO ISR). */
  bool markEventAt(uint16_t timestamp, uint32_t id, const uint8_t *data = nullptr, uint8_t len = 0, bool fd = false);
  /** CLIENT: send a non-time-synced frame using the uniform 3-byte event header (seq = 0, delta = INT16_MIN).
     *  Keeps payload offsets identical to markEvent() without requiring an active sync or touching sync state. */
  bool markUnsyncedEvent(uint32_t id, const uint8_t *data = nullptr, uint8_t len = 0, bool fd = false);
  uint16_t timestampNow();

  /** CLIENT: true while a sync frame newer than ~250 ms is available. SERVER: true once running. */
  bool timeSyncValid();

  /** Count of events the server had to drop (no matching sync, or event queue full). */
  uint32_t timeSyncDropped() {
    return ts.dropped;
  }

  /** Length of one timestamp tick in nanoseconds (valid after begin()). */
  uint32_t timeSyncTickNs() {
    return ts.tickNs;
  }

  /** Used from interrupt handlers, not for use in sketches. */
  bool timeSyncOnRx(const CAN_message_t &msg);
  void timeSyncOnTxEvents(void);
  void timeSyncOnTick(void);
#endif

  void setMode(MODE mode);
  void enableLoopBack(bool yes = 1);
  void enableSilentMode(bool yes = 1);
  void enableSilentLoopBack(bool yes = 1);

#if defined(HAL_CAN_MODULE_ENABLED)
  void setAutoBusOffRecovery(bool enabled);

#elif defined(HAL_FDCAN_MODULE_ENABLED)
  /** FD modes not supported yet */
  void setFrameFormat(FRAME_FORMAT format);

  /** Adds pause after message before sending next message.
     * Allows other nodes to send potentially lower priority messages in the pauses
     * in case this node takes up much of the bus while sending message bursts. */
  void setTransmitPause(bool enabled);
  void setProtocolException(bool enabled);

  /** Mask applied to all Ext Id filters (except for range filters with nEIDM=true) */
  void setExtIdAndMask(uint32_t mask);

  /** Valid actions only STORE_FIFO0, STORE_FIFO1, REJECT */
  void setFilterGlobalNonMatching(FILTER_ACTION actionStd, FILTER_ACTION actionExt);
  void setFilterGlobalRTR(bool rejectStdRTR, bool rejectExtRTR);

  /** Set common clock divider. Applies to all FDCAN instances. 
     * Does only update right away while FDCAN1 is inactive (not called begin() yet).
     * Otherwise setting will be applied once FDCAN1 is restarted (end()/begin()). */
  static void setCommonClockDiv(uint8_t div);
#endif

  /**-------------------------------------------------------------
 *     lifecycle functions
 *     setBaudRate may be called before or after begin
 * -------------------------------------------------------------
 */

  /** Start the CAN Peripheral
     * 
     * Fails if peripheral was already started from another instance.
     * Returns true if successfully started.
     * 
     * If no baudrates are passed will use values from previous setBaudRate calls.
     * If baudrates are not set / not reachable, will return false. Call setBaudRate with valid rates to start.
     * */
  bool begin(uint32_t baudrate = 0UL, uint32_t baudrate_data = 0UL);
  void end(void);

  /** Set baudrate in Hz, baudrate_data only used if frame format is FD_NO_BRS or FD_BRS.
     * Returns true if baudrate can be reached and bus was successfully set to this rate.
     * If called before begin() always returns false since peripheral is not owned/started yet
     * */
  bool setBaudRate(uint32_t baudrate, uint32_t baudrate_data = 0UL);

  /**-------------------------------------------------------------
 *     post begin(), setup filters, data transfer
 * -------------------------------------------------------------
 */
  bool write(CAN_message_t &CAN_tx_msg, bool sendMB = false);
  bool read(CAN_message_t &CAN_rx_msg);

  /** returns number of available filter banks. If hasSharedFilterBanks() is false counts may differ by id type. */
  uint8_t getFilterBankCount(IDE std_ext = STD);

  /** returns if filter count and index are shared (true) or dedicated per id type (false) */
  bool hasSharedFilterBanks() {
#if defined(HAL_CAN_MODULE_ENABLED)
    return true;
#elif defined(HAL_FDCAN_MODULE_ENABLED)
    return false;
#endif
  }

  /** 
     * Manually set STM32 filter bank parameters
     * These return true on success
     */
  /** set filter state and action, keeps filter rules intact */
#if defined(HAL_CAN_MODULE_ENABLED)
  bool setFilter(uint8_t bank_num, bool enabled, FILTER_ACTION action = CAN_FILTER_DEFAULT_ACTION);
#elif defined(HAL_FDCAN_MODULE_ENABLED)
  bool setFilter(uint8_t bank_num, bool enabled, FILTER_ACTION action = CAN_FILTER_DEFAULT_ACTION, IDE std_ext = STD);
#endif

  bool setFilterSingleMask(uint8_t bank_num, uint32_t id, uint32_t mask, IDE std_ext, FILTER_ACTION action = CAN_FILTER_DEFAULT_ACTION, bool enabled = true);
  /** NOTE: FDCAN does not support dual filter with different id types. std_ext1 has to be equal to std_ext2 */
  bool setFilterDualID(uint8_t bank_num, uint32_t id1, uint32_t id2, IDE std_ext1, IDE std_ext2, FILTER_ACTION action = CAN_FILTER_DEFAULT_ACTION, bool enabled = true);

#if defined(HAL_CAN_MODULE_ENABLED)
  bool setFilterDualMask(uint8_t bank_num, uint32_t id1, uint32_t mask1, IDE std_ext1, uint32_t id2, uint32_t mask2, IDE std_ext2, FILTER_ACTION action = CAN_FILTER_DEFAULT_ACTION, bool enabled = true);
  bool setFilterQuadID(uint8_t bank_num, uint32_t id1, IDE std_ext1, uint32_t id2, IDE std_ext2, uint32_t id3, IDE std_ext3, uint32_t id4, IDE std_ext4, FILTER_ACTION action = CAN_FILTER_DEFAULT_ACTION, bool enabled = true);
  bool setFilterRaw(uint8_t bank_num, uint32_t id, uint32_t mask, uint32_t filter_mode, uint32_t filter_scale, FILTER_ACTION action = CAN_FILTER_DEFAULT_ACTION, bool enabled = true);

#elif defined(HAL_FDCAN_MODULE_ENABLED)
  /** nEIDM only relevant for ext ID filters. If true will not use the global Ext Id And Mask with this filter. */
  bool setFilterRange(uint8_t bank_num, uint32_t id1, uint32_t id2, IDE std_ext, FILTER_ACTION action = CAN_FILTER_DEFAULT_ACTION, bool enabled = true, bool nEIDM = false);
#ifdef FDCAN_FILTER_TO_RXBUFFER
  bool setFilterSingleRxBuf(uint8_t bank_num, uint32_t id, IDE std_ext, uint8_t buf_index, bool cal_msg = false, bool enabled = true);
#endif
  bool setFilterRaw(uint8_t bank_num, uint32_t id, uint32_t mask, IDE std_ext, uint32_t filter_type, FILTER_ACTION action = CAN_FILTER_DEFAULT_ACTION, bool enabled = true);
#endif

#if defined(HAL_CAN_MODULE_ENABLED)
  /** Legacy, broken! Only works correctly for 32 bit mask mode 
     * Returns true on Error, false on Success (like Teensy functions, opposite of STM32 function)
    */
  bool setFilter(uint8_t bank_num, uint32_t filter_id, uint32_t mask, IDE = AUTO, uint32_t filter_mode = CAN_FILTERMODE_IDMASK, uint32_t filter_scale = CAN_FILTERSCALE_32BIT, uint32_t fifo = CAN_FILTER_DEFAULT_FIFO);
#endif

  /**-------------------------------------------------------------
 *     Teensy FlexCAN compatibility functions
 * -------------------------------------------------------------
 * These return false on success
 */
  bool setMBFilterProcessing(CAN_BANK bank_num, uint32_t filter_id, uint32_t mask, IDE = AUTO);
  void setMBFilter(CAN_FLTEN input);                                           /* enable/disable traffic for all MBs (for individual masking) */
  void setMBFilter(CAN_BANK bank_num, CAN_FLTEN input);                        /* set specific MB to accept/deny traffic */
  bool setMBFilter(CAN_BANK bank_num, uint32_t id1, IDE = AUTO);               /* input 1 ID to be filtered */
  bool setMBFilter(CAN_BANK bank_num, uint32_t id1, uint32_t id2, IDE = AUTO); /* input 2 ID's to be filtered */

  void enableFIFO(bool status = 1);
  void enableMBInterrupts();
  void disableMBInterrupts();

#if defined(HAL_CAN_MODULE_ENABLED)
  static bool isCANFD() {
    return false;
  }
#elif defined(HAL_FDCAN_MODULE_ENABLED)
  static bool isCANFD() {
    return true;
  }
#endif

  // These are public because these are also used from interrupts.
  typedef struct RingbufferTypeDef {
    volatile uint16_t head;
    volatile uint16_t tail;
    uint16_t size;
    volatile CAN_message_t *buffer;
  } RingbufferTypeDef;

  RingbufferTypeDef rxRing;
  RingbufferTypeDef txRing;

  bool addToRingBuffer(RingbufferTypeDef &ring, const CAN_message_t &msg);
  bool removeFromRingBuffer(RingbufferTypeDef &ring, CAN_message_t &msg);

protected:
  uint16_t sizeRxBuffer;
  uint16_t sizeTxBuffer;

private:
  void init(void);
#if defined(HAL_CAN_MODULE_ENABLED)
  CAN_TypeDef *getPeripheral(void);
  bool allocatePeripheral(CAN_TypeDef *instance);
#elif defined(HAL_FDCAN_MODULE_ENABLED)
  FDCAN_GlobalTypeDef *getPeripheral(void);
  bool allocatePeripheral(FDCAN_GlobalTypeDef *instance);
#endif
  bool freePeripheral(void);
  bool hasPeripheral(void);
  bool updateBaudrateRegisters(void);
  bool start(void);
  void stop(void);
  void initializeFilters();

  bool isInitialized() {
    return rx_buffer != 0;
  }

  void initRingBuffer(RingbufferTypeDef &ring, volatile CAN_message_t *buffer, uint32_t size);
  void initializeBuffers(void);
  void freeBuffers(void);
  bool isRingBufferEmpty(RingbufferTypeDef &ring);
  uint32_t ringBufferCount(RingbufferTypeDef &ring);

  template <typename T, size_t N>
  bool lookupBaudrate(int Baudrate, const T (&table)[N]);
  bool calculateBaudrate(uint32_t baudrate, uint32_t baudrate_data = 0);
  static bool calculateBaudrateParameters(uint32_t frequency, uint32_t baudrate,
                                          uint16_t &prescaler, uint16_t &bs1, uint8_t &bs2, uint8_t &sjw,
                                          uint16_t prescaler_max, uint16_t bs1_max, uint8_t bs2_max);
  void setBaudRateValues(uint16_t prescaler, uint16_t timeseg1,
                         uint8_t timeseg2, uint8_t sjw, bool data_phase = false);
  uint32_t getCanPeripheralClock(void);
#if defined(HAL_FDCAN_MODULE_ENABLED)
  void configureFdcanClockSource(void);
#endif

  volatile CAN_message_t *rx_buffer = nullptr;
  volatile CAN_message_t *tx_buffer = nullptr;

  static constexpr Baudrate_entry_t BAUD_RATE_TABLE_48M[]{
      {1000000, 3, 16, 13, 2},
      {800000, 4, 15, 12, 2},
      {500000, 6, 16, 13, 2},
      {250000, 12, 16, 13, 2},
      {125000, 24, 16, 13, 2},
      {100000, 30, 16, 13, 2}};

  static constexpr Baudrate_entry_t BAUD_RATE_TABLE_45M[]{
      {1000000, 3, 15, 12, 2},
      {500000, 5, 18, 15, 2},
      {250000, 10, 18, 15, 2},
      {125000, 20, 18, 15, 2},
      {100000, 25, 18, 15, 2}};

#if defined(HAL_FDCAN_MODULE_ENABLED)
  CAN_error_t checkTransceiver(void);
  void errSnapshotPsr(FDCAN_ProtocolStatusTypeDef &ps);
  void errCount(uint32_t lastErrorCode);
  void abortPendingTx(void);

  struct ErrState {
    volatile CAN_error_t last;
    volatile uint32_t ack, bit, stuff, form, crc, busOff, txAborted, txQFull, rxOver;
    volatile uint8_t consecAck;
    volatile uint8_t lec, dlec;  // last error codes read from PSR (reading clears them in hardware)
    uint8_t noAckAbort;
    uint8_t txCapacity;
    bool startupCheck;
    bool autoRecover;
  } es;
#endif
#if defined(HAL_FDCAN_MODULE_ENABLED)
  void timeSyncComputeTick(bool keepPrescaler);
  void timeSyncConfigureCounters(void);  // before HAL_FDCAN_Start
  void timeSyncConfigureFilter(void);    // after initializeFilters()
  bool timeSyncReservedBank(uint8_t bank_num, IDE std_ext);

  enum TimeSyncRole : uint8_t { TS_OFF = 0,
                                TS_SERVER,
                                TS_CLIENT };

  struct TimeSyncState {
    TimeSyncRole role;
    uint16_t syncId;
    uint16_t periodMs;
    uint8_t prescaler;  // timestamp counter prescaler in bit times, 1..16
    uint32_t tickNs;    // length of one timestamp tick
    volatile uint32_t dropped;
    // server
    uint8_t seq;

    struct {
      volatile uint8_t seq;
      volatile bool valid;
      volatile uint32_t us;
    } syncTab[16];

    TimeSyncEvent evRing[16];
    volatile uint8_t evHead;
    volatile uint8_t evTail;
    bool running;
    // client
    volatile bool haveSync;
    volatile uint8_t lastSeq;
    volatile uint16_t lastRxTs;
  } ts;
#endif

  bool _canIsActive = false;

  uint32_t baudrate;

#if defined(HAL_FDCAN_MODULE_ENABLED)
  uint32_t baudrate_data;

  static uint32_t commonClockDivRegValue;

  bool timestampCounterEnabled;
  bool fifo0locked;
  bool fifo1locked;

  uint32_t extIdAndMask;
  FILTER_ACTION actionStd;
  FILTER_ACTION actionExt;
  bool rejectStdRTR;
  bool rejectExtRTR;
#endif

  bool filtersInitialized;

  PinName rx;
  PinName tx;

  uint32_t preemptPriority;
  uint32_t subPriority;

  stm32_can_t _can;
};

#endif
