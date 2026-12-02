#include "PBR_STM32_FDCAN.h"

#include "core_debug.h"

#if defined(HAL_FDCAN_MODULE_ENABLED)
#define STM32_CAN_SET_ERR(e) (es.last = (e))
#else
#define STM32_CAN_SET_ERR(e) ((void) 0)
#endif

#if defined(HAL_CEC_MODULE_ENABLED) && defined(STM32_CAN1_SHARED_WITH_CEC)
/** Pointer to CEC_HandleTypeDef structure that contains 
 * the configuration information for the specified CEC.
 * Application have to declare them properly to be able to call
 * the HAL_CEC_IRQHandler().
 */
extern CEC_HandleTypeDef *phcec;
#endif

#if defined(HAL_FDCAN_MODULE_ENABLED) && defined(STM32G0xx) && defined(FDCAN1)
/** On the G0 platform (STM32G0B1xx, STM32G0C1xx) the 2 FDCAN IRQs are shared
 * for both CAN instances. Additionally also shared with a Timer instance each.
 * The HardwareTimer driver from STM32 Arduino core already defines these IRQ
 * handlers, so we can't use them. But it does call the FDCAN IRQ Handler for us
 * if we set the following 2 pointer to a valid handler instance.
 */
FDCAN_HandleTypeDef *phfdcan1 = nullptr;
#ifdef FDCAN2
FDCAN_HandleTypeDef *phfdcan2 = nullptr;
#endif
#endif

#if defined(HAL_CAN_MODULE_ENABLED)
#define STM32_CAN_SINGLE_CAN_FILTER_COUNT 14
#define STM32_CAN_DUAL_CAN_FILTER_COUNT 28
#define STM32_CAN_CAN2_FILTER_OFFSET 14

#elif defined(HAL_FDCAN_MODULE_ENABLED)
#ifdef STM32_FDCAN_MEM_LAYOUT_FIXED
#define STM32_FDCAN_STD_FILTER_COUNT 28
#define STM32_FDCAN_EXT_FILTER_COUNT 8

#elif defined(STM32_FDCAN_MEM_LAYOUT_CONFIGURABLE)
#define STM32_FDCAN_STD_FILTER_COUNT 28
#define STM32_FDCAN_EXT_FILTER_COUNT 8
#endif

#define STM32_FDCAN_SF_Size (4U)
#define STM32_FDCAN_SF_T_Pos (30U)
#define STM32_FDCAN_SF_T_Msk (0x3UL << (STM32_FDCAN_SF_T_Pos))
#define STM32_FDCAN_SF_EC_Pos (27U)
#define STM32_FDCAN_SF_EC_Msk (0x7UL << (STM32_FDCAN_SF_EC_Pos))

#define STM32_FDCAN_EF_Size (8U)
#define STM32_FDCAN_EF_W1_T_Pos (30U)
#define STM32_FDCAN_EF_W1_T_Msk (0x3UL << (STM32_FDCAN_EF_W1_T_Pos))
#define STM32_FDCAN_EF_W0_EC_Pos (29U)
#define STM32_FDCAN_EF_W0_EC_Msk (0x7UL << (STM32_FDCAN_EF_W0_EC_Pos))

#endif

#define STM32_CAN_TIMEOUT_VALUE 10U

//Max value, lowest priority
#define MAX_IRQ_PRIO_VALUE ((1UL << __NVIC_PRIO_BITS) - 1UL)

constexpr Baudrate_entry_t STM32_CAN::BAUD_RATE_TABLE_48M[];
constexpr Baudrate_entry_t STM32_CAN::BAUD_RATE_TABLE_45M[];

uint32_t test = 0;

typedef enum {
#if defined(CAN1) || defined(FDCAN1)
  CAN1_INDEX,
#endif
#if defined(CAN2) || defined(FDCAN2)
  CAN2_INDEX,
#endif
#if defined(CAN3) || defined(FDCAN3)
  CAN3_INDEX,
#endif
  CAN_NUM,
  CAN_UNKNOWN = 0xFFFF
} can_index_t;

#if defined(HAL_FDCAN_MODULE_ENABLED)
uint32_t STM32_CAN::commonClockDivRegValue = FDCAN_CLOCK_DIV1;
#endif

static stm32_can_t *canObj[CAN_NUM] = {NULL};

#if defined(HAL_CAN_MODULE_ENABLED)
stm32_can_t *get_can_obj(CAN_HandleTypeDef *hcan)
#elif defined(HAL_FDCAN_MODULE_ENABLED)
stm32_can_t *get_can_obj(FDCAN_HandleTypeDef *hcan)
#endif
{
  stm32_can_t *obj;
  obj = (stm32_can_t *) ((char *) hcan - offsetof(stm32_can_t, handle));
  return (obj);
}

#if defined(HAL_CAN_MODULE_ENABLED)
can_index_t get_can_index(CAN_TypeDef *instance)
#elif defined(HAL_FDCAN_MODULE_ENABLED)
can_index_t get_can_index(FDCAN_GlobalTypeDef *instance)
#endif
{
  can_index_t index = CAN_UNKNOWN;
#if defined(HAL_CAN_MODULE_ENABLED)
#if defined(CAN1)
  if (instance == CAN1) {
    index = CAN1_INDEX;
  }
#endif
#if defined(CAN2)
  if (instance == CAN2) {
    index = CAN2_INDEX;
  }
#endif
#if defined(CAN3)
  if (instance == CAN3) {
    index = CAN3_INDEX;
  }
#endif

#elif defined(HAL_FDCAN_MODULE_ENABLED)
#if defined(FDCAN1)
  if (instance == FDCAN1) {
    index = CAN1_INDEX;
  }
#endif
#if defined(FDCAN2)
  if (instance == FDCAN2) {
    index = CAN2_INDEX;
  }
#endif
#if defined(FDCAN3)
  if (instance == FDCAN3) {
    index = CAN3_INDEX;
  }
#endif
#endif
  if (index == CAN_UNKNOWN) {
    Error_Handler();
  }
  return index;
}

#if defined(HAL_CAN_MODULE_ENABLED)
bool STM32_CAN::allocatePeripheral(CAN_TypeDef *instance)
#elif defined(HAL_FDCAN_MODULE_ENABLED)
bool STM32_CAN::allocatePeripheral(FDCAN_GlobalTypeDef *instance)
#endif
{
  can_index_t index = get_can_index(instance);
  if (index >= CAN_NUM) {
    return false;
  }
  if (canObj[index]) {
    //bus already in use by other instance
    Error_Handler();
    return false;
  }
  _can.handle.Instance = instance;
  //register with global, we own this instance now
  canObj[index] = &_can;
  return true;
}

bool STM32_CAN::freePeripheral() {
  if (_can.handle.Instance == nullptr) {
    return false;
  }
  can_index_t index = get_can_index(_can.handle.Instance);
  if (index >= CAN_NUM) {
    return false;
  }
  if (canObj[index] == &_can) {
    canObj[index] = nullptr;
    _can.handle.Instance = nullptr;
    return true;
  }
  Error_Handler();
  return false;
}

bool STM32_CAN::hasPeripheral() {
  if (_can.handle.Instance == nullptr) {
    return false;
  }
  can_index_t index = get_can_index(_can.handle.Instance);
  if (index >= CAN_NUM) {
    return false;
  }
  return canObj[index] == &_can;
}

STM32_CAN::STM32_CAN(uint32_t rx, uint32_t tx, RXQUEUE_TABLE rxSize, TXQUEUE_TABLE txSize)
    : sizeRxBuffer(rxSize), sizeTxBuffer(txSize),
      preemptPriority(MAX_IRQ_PRIO_VALUE), subPriority(0) {
  this->rx = digitalPinToPinName(rx);
  this->tx = digitalPinToPinName(tx);
  init();
}

STM32_CAN::STM32_CAN(PinName rx, PinName tx, RXQUEUE_TABLE rxSize, TXQUEUE_TABLE txSize)
    : sizeRxBuffer(rxSize), sizeTxBuffer(txSize), rx(rx), tx(tx),
      preemptPriority(MAX_IRQ_PRIO_VALUE), subPriority(0) {
  init();
}

STM32_CAN::~STM32_CAN() {
  end();
}

void STM32_CAN::init(void) {
  _can.__this = (void *) this;
  _can.handle.Instance = nullptr;
  baudrate = 0UL;
  filtersInitialized = false;

  setTimestampCounter(false);
#if defined(HAL_FDCAN_MODULE_ENABLED)
  memset((void *) &ts, 0, sizeof(ts));
  ts.role = TS_OFF;
  ts.syncId = 0x000;
  ts.periodMs = 20;
  memset((void *) &es, 0, sizeof(es));
  es.startupCheck = true;
  es.autoRecover = true;
#endif
  setTxBufferMode(TX_BUFFER_MODE::FIFO);
  setMode(MODE::NORMAL);
  setAutoRetransmission(true);

#if defined(HAL_CAN_MODULE_ENABLED)
  setAutoBusOffRecovery(false);
  setRxFIFOLock(false);
  _can.handle.Init.AutoWakeUp = DISABLE;

#elif defined(HAL_FDCAN_MODULE_ENABLED)
#ifndef STM32_FDCAN_HAS_CLOCK_CALIBRATION_UNIT
  _can.handle.Init.ClockDivider = commonClockDivRegValue;
#endif

  baudrate_data = 0UL;

  setFrameFormat(CLASSIC);
  setRxFIFOLock(false, false);
  setTransmitPause(false);
  setProtocolException(true);

  setExtIdAndMask(0x1FFFFFFFUL);
  setFilterGlobalNonMatching(REJECT, REJECT);
  setFilterGlobalRTR(false, false);

#ifdef STM32_FDCAN_MEM_LAYOUT_FIXED
  _can.handle.Init.StdFiltersNbr = STM32_FDCAN_STD_FILTER_COUNT;
  _can.handle.Init.ExtFiltersNbr = STM32_FDCAN_EXT_FILTER_COUNT;

#elif defined(STM32_FDCAN_MEM_LAYOUT_CONFIGURABLE)
  /**
   * space for 2560 words total, need to share with up to 3 FDCAN.
   * Setup conservative layout that is the same for all.
   * Give each instance 850 words space.
   * 
   *   (msg size, size in words)
   * 28x STD Filter      (1w) =  28 words
   *  8x EXT Filter      (2w) =   8 words
   *  8x RX FIFO0   (64, 18w) = 144 words
   *  8x RX FIFO1   (64, 18w) = 144 words
   *  0x RX Buffers (64, 18w) =   0 words
   *  8x TX FIFO    (64, 18w) = 144 words
   *  0x TX Buffers (64, 18w) =   0 words
   * 16x TX EVT          (2w) =  32 words
   * uses 500 words out of 850
   * */

  /** NOTE: don't know which peripheral we are managing yet.
   * Setting offset in begin() when peripheral is known */
  _can.handle.Init.MessageRAMOffset = 0;
  _can.handle.Init.StdFiltersNbr = STM32_FDCAN_STD_FILTER_COUNT;
  _can.handle.Init.ExtFiltersNbr = STM32_FDCAN_EXT_FILTER_COUNT;
  _can.handle.Init.RxFifo0ElmtsNbr = 8;
  _can.handle.Init.RxFifo0ElmtSize = FDCAN_DATA_BYTES_64;
  _can.handle.Init.RxFifo1ElmtsNbr = 8;
  _can.handle.Init.RxFifo1ElmtSize = FDCAN_DATA_BYTES_64;
  _can.handle.Init.RxBuffersNbr = 0;  //no dedicated rx buffers
  _can.handle.Init.RxBufferSize = FDCAN_DATA_BYTES_64;
  _can.handle.Init.TxFifoQueueElmtsNbr = 8;
  _can.handle.Init.TxElmtSize = FDCAN_DATA_BYTES_64;
  _can.handle.Init.TxBuffersNbr = 0;  //no dedicated Tx buffers
  _can.handle.Init.TxEventsNbr = 16;
#endif
#endif
}

#if defined(HAL_CAN_MODULE_ENABLED)
CAN_TypeDef *STM32_CAN::getPeripheral()
#elif defined(HAL_FDCAN_MODULE_ENABLED)
FDCAN_GlobalTypeDef *STM32_CAN::getPeripheral()
#endif
{
#if defined(HAL_CAN_MODULE_ENABLED)
  CAN_TypeDef *canPort_rx = (CAN_TypeDef *) pinmap_peripheral(rx, PinMap_CAN_RD);
  CAN_TypeDef *canPort_tx = (CAN_TypeDef *) pinmap_peripheral(tx, PinMap_CAN_TD);
#elif defined(HAL_FDCAN_MODULE_ENABLED)
  FDCAN_GlobalTypeDef *canPort_rx = (FDCAN_GlobalTypeDef *) pinmap_peripheral(rx, PinMap_CAN_RD);
  FDCAN_GlobalTypeDef *canPort_tx = (FDCAN_GlobalTypeDef *) pinmap_peripheral(tx, PinMap_CAN_TD);
#endif
  if ((canPort_rx != canPort_tx && canPort_tx != NP) || canPort_rx == NP) {
    //ensure pins relate to same peripheral OR only Rx is set/valid
    // rx only can be used as listen only but needs a 3rd node for valid ACKs

    // do not allow Tx only since that would break arbitration
    return NP;
  }

#ifdef STM32F1xx
  /** AF remapping on the F1 platform only possible in pairs
   *  Verify that both pins use the same remapping
   *  Only enforced if both pins are used, in Rx only Tx pin is not set to AF*/
  if (canPort_rx != NP && canPort_tx != NP) {
    uint32_t rx_func = pinmap_function(rx, PinMap_CAN_RD);
    uint32_t tx_func = pinmap_function(tx, PinMap_CAN_TD);
    uint32_t rx_afnum = STM_PIN_AFNUM(rx_func);
    uint32_t tx_afnum = STM_PIN_AFNUM(tx_func);
    if (rx_afnum != tx_afnum) {
      //ERROR
      return NP;
    }
  }
#endif

  //clear tx pin in case it was set but does not match a peripheral
  if (canPort_tx == NP) {
    tx = NC;
  }

  return canPort_rx;
}

/**-------------------------------------------------------------
 *     setup functions
 *     no effect after begin()
 * -------------------------------------------------------------
 */
void STM32_CAN::setIRQPriority(uint32_t preemptPriority, uint32_t subPriority) {
  //NOTE: limiting the IRQ prio, but not accounting for group setting
  this->preemptPriority = min(preemptPriority, MAX_IRQ_PRIO_VALUE);
  this->subPriority = min(subPriority, MAX_IRQ_PRIO_VALUE);
}

void STM32_CAN::setAutoRetransmission(bool enabled) {
  _can.handle.Init.AutoRetransmission = enabled ? (ENABLE) : (DISABLE);
}

void STM32_CAN::setRxFIFOLock(bool fifo0locked, bool fifo1locked) {
#if defined(HAL_CAN_MODULE_ENABLED)
  (void) fifo1locked;
  _can.handle.Init.ReceiveFifoLocked = fifo0locked ? (ENABLE) : (DISABLE);
#elif defined(HAL_FDCAN_MODULE_ENABLED)
  this->fifo0locked = fifo0locked;
  this->fifo1locked = fifo1locked;
#endif
}

void STM32_CAN::setTxBufferMode(TX_BUFFER_MODE mode) {
#if defined(HAL_CAN_MODULE_ENABLED)
  _can.handle.Init.TransmitFifoPriority = (FunctionalState) mode;
#elif defined(HAL_FDCAN_MODULE_ENABLED)
  _can.handle.Init.TxFifoQueueMode = mode;
#endif
}

void STM32_CAN::setTimestampCounter(bool enabled) {
#if defined(HAL_CAN_MODULE_ENABLED)
  _can.handle.Init.TimeTriggeredMode = enabled ? (ENABLE) : (DISABLE);
#elif defined(HAL_FDCAN_MODULE_ENABLED)
  timestampCounterEnabled = enabled;
#endif
}

void STM32_CAN::setMode(MODE mode) {
  _can.handle.Init.Mode = mode;
}

void STM32_CAN::enableLoopBack(bool yes) {
  setMode(yes ? MODE::LOOPBACK : MODE::NORMAL);
}

void STM32_CAN::enableSilentMode(bool yes) {
  setMode(yes ? MODE::SILENT : MODE::NORMAL);
}

void STM32_CAN::enableSilentLoopBack(bool yes) {
  setMode(yes ? MODE::SILENT_LOOPBACK : MODE::NORMAL);
}

#if defined(HAL_CAN_MODULE_ENABLED)
void STM32_CAN::setAutoBusOffRecovery(bool enabled) {
  _can.handle.Init.AutoBusOff = enabled ? (ENABLE) : (DISABLE);
}
#endif

#if defined(HAL_FDCAN_MODULE_ENABLED)

void STM32_CAN::setFrameFormat(FRAME_FORMAT format) {
  _can.handle.Init.FrameFormat = format;
}

void STM32_CAN::setTransmitPause(bool enabled) {
  _can.handle.Init.TransmitPause = enabled ? (ENABLE) : (DISABLE);
}

void STM32_CAN::setProtocolException(bool enabled) {
  _can.handle.Init.ProtocolException = enabled ? (ENABLE) : (DISABLE);
}

void STM32_CAN::setExtIdAndMask(uint32_t mask) {
  this->extIdAndMask = mask;
}

void STM32_CAN::setFilterGlobalNonMatching(FILTER_ACTION actionStd, FILTER_ACTION actionExt) {
  if (actionStd == STORE_FIFO0 || actionStd == STORE_FIFO1 || actionStd == REJECT) {
    this->actionStd = actionStd;
  }
  if (actionExt == STORE_FIFO0 || actionExt == STORE_FIFO1 || actionExt == REJECT) {
    this->actionExt = actionExt;
  }
}

void STM32_CAN::setFilterGlobalRTR(bool rejectStdRTR, bool rejectExtRTR) {
  this->rejectStdRTR = rejectStdRTR;
  this->rejectExtRTR = rejectExtRTR;
}

void STM32_CAN::setCommonClockDiv(uint8_t div) {
  commonClockDivRegValue = (div >> 1) & 0x0FUL;  //divider is reg*2, div/1 is 0

/* in case FDCAN1 was already initialized directly apply to init values
   * Prescaler value will be updated by HAL when FDCAN1 begin() is called. */
#ifndef STM32_FDCAN_HAS_CLOCK_CALIBRATION_UNIT
  /** if CCU is present, clockdiv get initialized differently */
  if (canObj[CAN1_INDEX]) {
    canObj[CAN1_INDEX]->handle.Init.ClockDivider = commonClockDivRegValue;
  }
#endif
  /** Also directly update prescaler value in case FDCAN1 is not running
   * This should allow setting the prescaler value for use with other FDCAN instance than FDCAN1
   * In case its running we can't do anything without disturbing FDCAN1, up to user to restart FDCAN1.
   */
  if ((FDCAN1->CCCR & FDCAN_CCCR_INIT)) {
    /* Enable configuration change */
    SET_BIT(FDCAN1->CCCR, FDCAN_CCCR_CCE);

#ifdef STM32_FDCAN_HAS_CLOCK_CALIBRATION_UNIT
    /** Bypass clock calibration unit */
    SET_BIT(FDCAN_CCU->CCFG, FDCANCCU_CCFG_BCC);
    /** NOTE: Clock calibration value has CDIV at different location, but with same encoding */
    MODIFY_REG(FDCAN_CCU->CCFG, FDCANCCU_CCFG_CDIV, (commonClockDivRegValue << FDCANCCU_CCFG_CDIV_Pos));
#else
    FDCAN_CONFIG->CKDIV = commonClockDivRegValue;
#endif
  }
}

#endif

/**-------------------------------------------------------------
 *     lifecycle functions
 *     setBaudRate may be called before or after begin
 * -------------------------------------------------------------
 */
// Init and start CAN
bool STM32_CAN::begin(uint32_t baudrate, uint32_t baudrate_data) {

  // exit if CAN already is active
  if (_canIsActive) {
    return false;
  }

  auto instance = getPeripheral();
  if (instance == NP) {
    //impossible pinconfig, done here
    STM32_CAN_SET_ERR(CAN_ERR_INVALID_PINS);
    return false;
  }
  if (!allocatePeripheral(instance)) {
    //peripheral already in use
    STM32_CAN_SET_ERR(CAN_ERR_PERIPHERAL_BUSY);
    return false;
  }

  _canIsActive = true;
  STM32_CAN_SET_ERR(CAN_ERR_NONE);

  initializeBuffers();

  /**
   * NOTE: enabling the internal pullup of RX pin
   * in case no external circuitry (CAN Transceiver) is connected this will ensure a valid recessive level.
   * A valid recessive level on RX is needed to leave init mode and enter normal mode.
   * This is even the case if loopback is enabled where the input is internally connected.
   * This lets loopback only tests without external circuitry sill function.
   */
  uint32_t rx_func = pinmap_function(rx, PinMap_CAN_RD);
  pin_function(rx, STM_PIN_DATA(STM_MODE_AF_PP, GPIO_PULLUP, STM_PIN_AFNUM(rx_func)));
  if (tx != NC) {
    pin_function(tx, pinmap_function(tx, PinMap_CAN_TD));
  }

// Configure CAN
#if defined(HAL_CAN_MODULE_ENABLED)
  if (_can.handle.Instance == CAN1) {
    //CAN1
    __HAL_RCC_CAN1_CLK_ENABLE();

#ifdef CAN1_IRQn_AIO
    // NVIC configuration for CAN1 common interrupt
    HAL_NVIC_SetPriority(CAN1_IRQn_AIO, preemptPriority, subPriority);
    HAL_NVIC_EnableIRQ(CAN1_IRQn_AIO);
#else
#if defined(STM32_CAN1_TX_RX0_BLOCKED_BY_USB) && defined(STM32_CAN_USB_WORKAROUND_POLLING)
    /** CAN Tx and Rx0 blocked by USB, only using Rx1 */
    HAL_NVIC_SetPriority(CAN1_RX1_IRQn, preemptPriority, subPriority);
    HAL_NVIC_EnableIRQ(CAN1_RX1_IRQn);
#else
    // NVIC configuration for CAN1 Reception complete interrupt
    HAL_NVIC_SetPriority(CAN1_RX0_IRQn, preemptPriority, subPriority);
    HAL_NVIC_EnableIRQ(CAN1_RX0_IRQn);
    // NVIC configuration for CAN1 Transmission complete interrupt
    HAL_NVIC_SetPriority(CAN1_TX_IRQn, preemptPriority, subPriority);
    HAL_NVIC_EnableIRQ(CAN1_TX_IRQn);
#endif
#endif /** else defined(CAN1_IRQn_AIO) */

    _can.bus = 1;
  }
#ifdef CAN2
  else if (_can.handle.Instance == CAN2) {
    //CAN2
    __HAL_RCC_CAN1_CLK_ENABLE();  // CAN1 clock needs to be enabled too, because CAN2 works as CAN1 slave.
    __HAL_RCC_CAN2_CLK_ENABLE();

    // NVIC configuration for CAN2 Reception complete interrupt
    HAL_NVIC_SetPriority(CAN2_RX0_IRQn, preemptPriority, subPriority);
    HAL_NVIC_EnableIRQ(CAN2_RX0_IRQn);
    // NVIC configuration for CAN2 Transmission complete interrupt
    HAL_NVIC_SetPriority(CAN2_TX_IRQn, preemptPriority, subPriority);
    HAL_NVIC_EnableIRQ(CAN2_TX_IRQn);

    _can.bus = 2;
  }
#endif

#ifdef CAN3
  else if (_can.handle.Instance == CAN3) {
    //CAN3
    __HAL_RCC_CAN3_CLK_ENABLE();

    // NVIC configuration for CAN3 Reception complete interrupt
    HAL_NVIC_SetPriority(CAN3_RX0_IRQn, preemptPriority, subPriority);
    HAL_NVIC_EnableIRQ(CAN3_RX0_IRQn);
    // NVIC configuration for CAN3 Transmission complete interrupt
    HAL_NVIC_SetPriority(CAN3_TX_IRQn, preemptPriority, subPriority);
    HAL_NVIC_EnableIRQ(CAN3_TX_IRQn);

    _can.bus = 3;
  }
#endif

#elif defined(HAL_FDCAN_MODULE_ENABLED)
  configureFdcanClockSource();
#if defined(FDCAN1)
  if (_can.handle.Instance == FDCAN1) {
    __HAL_RCC_FDCAN_CLK_ENABLE();

#if defined(STM32G0xx)
    HAL_NVIC_SetPriority(TIM16_FDCAN_IT0_IRQn, preemptPriority, subPriority);
    HAL_NVIC_SetPriority(TIM17_FDCAN_IT1_IRQn, preemptPriority, subPriority);
    phfdcan1 = &_can.handle;
    HAL_NVIC_EnableIRQ(TIM16_FDCAN_IT0_IRQn);
#else
    HAL_NVIC_SetPriority(FDCAN1_IT0_IRQn, preemptPriority, subPriority);
    HAL_NVIC_SetPriority(FDCAN1_IT1_IRQn, preemptPriority, subPriority);
    HAL_NVIC_EnableIRQ(FDCAN1_IT0_IRQn);
#endif
    _can.bus = 1;
  }
#endif
#if defined(FDCAN2)
  else if (_can.handle.Instance == FDCAN2) {
    __HAL_RCC_FDCAN_CLK_ENABLE();

#if defined(STM32G0xx)
    HAL_NVIC_SetPriority(TIM16_FDCAN_IT0_IRQn, preemptPriority, subPriority);
    HAL_NVIC_SetPriority(TIM17_FDCAN_IT1_IRQn, preemptPriority, subPriority);
    phfdcan2 = &_can.handle;
    HAL_NVIC_EnableIRQ(TIM16_FDCAN_IT0_IRQn);
#else
    HAL_NVIC_SetPriority(FDCAN2_IT0_IRQn, preemptPriority, subPriority);
    HAL_NVIC_SetPriority(FDCAN2_IT1_IRQn, preemptPriority, subPriority);
    HAL_NVIC_EnableIRQ(FDCAN2_IT0_IRQn);
#endif
    _can.bus = 2;
  }
#endif
#if defined(FDCAN3)
  else if (_can.handle.Instance == FDCAN3) {
    __HAL_RCC_FDCAN_CLK_ENABLE();

    HAL_NVIC_SetPriority(FDCAN3_IT0_IRQn, preemptPriority, subPriority);
    HAL_NVIC_SetPriority(FDCAN3_IT1_IRQn, preemptPriority, subPriority);
    HAL_NVIC_EnableIRQ(FDCAN3_IT0_IRQn);
    _can.bus = 3;
  }
#endif

#if defined(STM32_FDCAN_MEM_LAYOUT_CONFIGURABLE)
  /** setup mem offset, see init() for details of mem organization */
  //this can index is zero-based, re-use for mem offset calc
  can_index_t can_index = get_can_index(_can.handle.Instance);
  _can.handle.Init.MessageRAMOffset = (uint8_t) can_index * 850;
#endif
#endif

  filtersInitialized = false;

  //load up already set values if called without args
  if (baudrate == 0) {
    baudrate = this->baudrate;
  }
#if defined(HAL_FDCAN_MODULE_ENABLED)
  if (baudrate_data == 0) {
    baudrate_data = this->baudrate_data;
  }
#endif
  /** store baudrates
   * this will start as well if baudrates are valid */
  return setBaudRate(baudrate, baudrate_data);
}

void STM32_CAN::end() {
  if (!hasPeripheral()) {
    return;
  }

  stop();

  disableMBInterrupts();

#if defined(HAL_CAN_MODULE_ENABLED)
  if (_can.handle.Instance == CAN1) {
    __HAL_RCC_CAN1_CLK_DISABLE();
  }
#ifdef CAN2
  else if (_can.handle.Instance == CAN2) {
    __HAL_RCC_CAN2_CLK_DISABLE();
    //only disable CAN1 clock if its not used
    if (canObj[CAN1_INDEX] == nullptr) {
      __HAL_RCC_CAN1_CLK_DISABLE();
    }
  }
#endif
#ifdef CAN3
  else if (_can.handle.Instance == CAN3) {
    __HAL_RCC_CAN3_CLK_DISABLE();
  }
#endif
#elif defined(HAL_FDCAN_MODULE_ENABLED)
  /** NOTE: all platforms have common clock enable signal,
   * only stop clock if this is the last active instance */
  uint8_t activeCan = 0;
  activeCan += (canObj[CAN1_INDEX] != nullptr) ? 1 : 0;
#ifdef FDCAN2
  activeCan += (canObj[CAN2_INDEX] != nullptr) ? 1 : 0;
#endif
#ifdef FDCAN3
  activeCan += (canObj[CAN3_INDEX] != nullptr) ? 1 : 0;
#endif
  if (activeCan == 1) {
    // we are last active instance, shutdown
    __HAL_RCC_FDCAN_CLK_DISABLE();
  }
#endif

  /** un-init pins, enable tx PULLUP for weak driving of recessive state */
  pin_function(rx, STM_PIN_DATA(STM_MODE_INPUT, GPIO_NOPULL, GPIO_AF_NONE));
  if (tx != NC) {
    pin_function(tx, STM_PIN_DATA(STM_MODE_INPUT, GPIO_PULLUP, GPIO_AF_NONE));
  }

  freeBuffers();

  freePeripheral();

  _canIsActive = false;
}

bool STM32_CAN::setBaudRate(uint32_t baudrate, uint32_t baudrate_data) {
  this->baudrate = baudrate;
#if defined(HAL_CAN_MODULE_ENABLED)
  baudrate_data = 0;  //force to 0, not applicable
#elif defined(HAL_FDCAN_MODULE_ENABLED)
  this->baudrate_data = baudrate_data;
#endif

  if (!hasPeripheral()) {
    return false;
  }

  // Calculate and set baudrate
  if (!calculateBaudrate(baudrate, baudrate_data)) {
    STM32_CAN_SET_ERR(CAN_ERR_BAUDRATE);
    return false;
  }
#if defined(HAL_FDCAN_MODULE_ENABLED)
  if (ts.role != TS_OFF) {
    timeSyncComputeTick(true);
  }
#endif

  /** just update baudrate regs if running */
#if defined(HAL_CAN_MODULE_ENABLED)
  HAL_CAN_StateTypeDef state = HAL_CAN_GetState(&_can.handle);
  if ((state == HAL_CAN_STATE_READY) || (state == HAL_CAN_STATE_LISTENING))

#elif defined(HAL_FDCAN_MODULE_ENABLED)
  HAL_FDCAN_StateTypeDef state = HAL_FDCAN_GetState(&_can.handle);
  if ((state == HAL_FDCAN_STATE_READY) || (state == HAL_FDCAN_STATE_BUSY))
#endif
  {
    return updateBaudrateRegisters();
  } else {
    return start();
  }
}

bool STM32_CAN::updateBaudrateRegisters() {
  if (!_can.handle.Instance) {
    return false;
  }
  uint32_t tickstart;

#if defined(HAL_CAN_MODULE_ENABLED)
  bool wasStarted = !(_can.handle.Instance->MCR & CAN_MCR_INRQ);

  /* Request initialisation */
  SET_BIT(_can.handle.Instance->MCR, CAN_MCR_INRQ);
  /* Get tick */
  tickstart = HAL_GetTick();

  /* Wait initialisation acknowledge */
  while ((_can.handle.Instance->MSR & CAN_MSR_INAK) == 0U) {
    if ((HAL_GetTick() - tickstart) > STM32_CAN_TIMEOUT_VALUE) {
      return false;
    }
  }

  /* Set the bit timing register */
  WRITE_REG(_can.handle.Instance->BTR, (uint32_t) (_can.handle.Init.Mode |
                                                   _can.handle.Init.SyncJumpWidth |
                                                   _can.handle.Init.TimeSeg1 |
                                                   _can.handle.Init.TimeSeg2 |
                                                   (_can.handle.Init.Prescaler - 1U)));
  if (wasStarted) {
    /* Request leave initialisation */
    CLEAR_BIT(_can.handle.Instance->MCR, CAN_MCR_INRQ);
  }

#elif defined(HAL_FDCAN_MODULE_ENABLED)
  bool wasStarted = !(_can.handle.Instance->CCCR & FDCAN_CCCR_INIT);

  /* Request initialisation */
  SET_BIT(_can.handle.Instance->CCCR, FDCAN_CCCR_INIT);

  tickstart = HAL_GetTick();
  /* Wait until the INIT bit into CCCR register is set */
  while ((_can.handle.Instance->CCCR & FDCAN_CCCR_INIT) == 0U) {
    /* Check for the Timeout */
    if ((HAL_GetTick() - tickstart) > STM32_CAN_TIMEOUT_VALUE) {
      return false;
    }
  }

  /* Enable configuration change */
  SET_BIT(_can.handle.Instance->CCCR, FDCAN_CCCR_CCE);

  /* Set the nominal bit timing register */
  _can.handle.Instance->NBTP = ((((uint32_t) _can.handle.Init.NominalSyncJumpWidth - 1U) << FDCAN_NBTP_NSJW_Pos) |
                                (((uint32_t) _can.handle.Init.NominalTimeSeg1 - 1U) << FDCAN_NBTP_NTSEG1_Pos) |
                                (((uint32_t) _can.handle.Init.NominalTimeSeg2 - 1U) << FDCAN_NBTP_NTSEG2_Pos) |
                                (((uint32_t) _can.handle.Init.NominalPrescaler - 1U) << FDCAN_NBTP_NBRP_Pos));

  /* If FD operation with BRS is selected, set the data bit timing register */
  if (_can.handle.Init.FrameFormat == FDCAN_FRAME_FD_BRS) {
    _can.handle.Instance->DBTP = ((((uint32_t) _can.handle.Init.DataSyncJumpWidth - 1U) << FDCAN_DBTP_DSJW_Pos) |
                                  (((uint32_t) _can.handle.Init.DataTimeSeg1 - 1U) << FDCAN_DBTP_DTSEG1_Pos) |
                                  (((uint32_t) _can.handle.Init.DataTimeSeg2 - 1U) << FDCAN_DBTP_DTSEG2_Pos) |
                                  (((uint32_t) _can.handle.Init.DataPrescaler - 1U) << FDCAN_DBTP_DBRP_Pos));
  }

  if (wasStarted) {
    /* Request leave initialisation */
    CLEAR_BIT(_can.handle.Instance->CCCR, FDCAN_CCCR_INIT);
  }
#endif
  return true;
}

bool STM32_CAN::start() {
  bool res = true;
  // Initializes CAN
#if defined(HAL_CAN_MODULE_ENABLED)
  res = res && HAL_CAN_Init(&_can.handle) == HAL_OK;

#elif defined(HAL_FDCAN_MODULE_ENABLED)
  res = res && HAL_FDCAN_Init(&_can.handle) == HAL_OK;
  HAL_FDCAN_ConfigExtendedIdMask(&_can.handle, extIdAndMask);
  HAL_FDCAN_ConfigGlobalFilter(&_can.handle, this->actionStd, this->actionExt,
                               this->rejectStdRTR ? FDCAN_REJECT_REMOTE : FDCAN_FILTER_REMOTE,
                               this->rejectExtRTR ? FDCAN_REJECT_REMOTE : FDCAN_FILTER_REMOTE);
  HAL_FDCAN_ConfigRxFifoOverwrite(&_can.handle,
                                  FDCAN_RX_FIFO0, fifo0locked ? FDCAN_RX_FIFO_BLOCKING : FDCAN_RX_FIFO_OVERWRITE);
  HAL_FDCAN_ConfigRxFifoOverwrite(&_can.handle,
                                  FDCAN_RX_FIFO1, fifo1locked ? FDCAN_RX_FIFO_BLOCKING : FDCAN_RX_FIFO_OVERWRITE);

  /** timestamp counter (+ timeout counter for the time sync server) */
  timeSyncConfigureCounters();

#ifdef STM32_FDCAN_HAS_CLOCK_CALIBRATION_UNIT
  /** Don't use Clock Calibration Unit, just set the prescaler */
  FDCAN_ClkCalUnitTypeDef CCU_conf;
  CCU_conf.ClockCalibration = FDCAN_CLOCK_CALIBRATION_DISABLE;
  CCU_conf.ClockDivider = commonClockDivRegValue;
  CCU_conf.MinOscClkPeriods = 0;
  CCU_conf.CalFieldLength = FDCAN_CALIB_FIELD_LENGTH_32;
  CCU_conf.TimeQuantaPerBitTime = 4;
  CCU_conf.WatchdogStartValue = 0;
  /** NOTE: HAL only allows setting this when managing FDCAN1 instance
   * because changes can only be applied while it is not active.
   * setCommonClockDiv() already applies setting immediately if FDCAN1 is not active
   * in case other FDCAN instances are used and FDCAN1 is never initialized.
   */
  if (_can.handle.Instance == FDCAN1) {
    HAL_FDCAN_ConfigClockCalibration(&_can.handle, &CCU_conf);
  }
#endif
#endif

  initializeFilters();
#if defined(HAL_FDCAN_MODULE_ENABLED)
  timeSyncConfigureFilter();  // must come after initializeFilters(), which disables unused banks
#endif

#if defined(HAL_FDCAN_MODULE_ENABLED)
  if (res) {
    /** TX FIFO is empty right after init, so its free level is its capacity */
    es.txCapacity = (uint8_t) HAL_FDCAN_GetTxFifoFreeLevel(&_can.handle);
    /** Still in init mode with configuration enabled: the only time the test registers can be used.
     *  Loopback and silent modes don't drive the bus, nothing to check there. */
    if (es.startupCheck && _can.handle.Init.Mode == FDCAN_MODE_NORMAL) {
      const CAN_error_t chk = checkTransceiver();
      if (chk != CAN_ERR_NONE) {
        es.last = chk;
        core_debug("ERROR: CAN startup check failed: %s\n", errorString(chk));
        end();  // release the peripheral so that begin() can be called again once fixed
        return false;
      }
    }
  } else {
    STM32_CAN_SET_ERR(CAN_ERR_INIT);
  }
#endif

  // Start the CAN peripheral
#if defined(HAL_CAN_MODULE_ENABLED)
  res = res && HAL_CAN_Start(&_can.handle) == HAL_OK;
#elif defined(HAL_FDCAN_MODULE_ENABLED)
  res = res && HAL_FDCAN_Start(&_can.handle) == HAL_OK;
  if (!res && es.last == CAN_ERR_NONE) {
    es.last = CAN_ERR_INIT;
  }
#endif

  // Activate CAN notifications
#if defined(HAL_CAN_MODULE_ENABLED)
#if defined(STM32_CAN1_TX_RX0_BLOCKED_BY_USB) && defined(STM32_CAN_USB_WORKAROUND_POLLING)
  HAL_CAN_ActivateNotification(&_can.handle, CAN_IT_RX_FIFO1_MSG_PENDING);
#else
  HAL_CAN_ActivateNotification(&_can.handle, CAN_IT_RX_FIFO0_MSG_PENDING);
  HAL_CAN_ActivateNotification(&_can.handle, CAN_IT_TX_MAILBOX_EMPTY);
#endif
#elif defined(HAL_FDCAN_MODULE_ENABLED)
  HAL_FDCAN_ActivateNotification(&_can.handle, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0 /*ignored arg for this event*/);
  HAL_FDCAN_ActivateNotification(&_can.handle, FDCAN_IT_TX_FIFO_EMPTY, 0 /*ignored arg for this event*/);
  HAL_FDCAN_ActivateNotification(&_can.handle, FDCAN_IT_RX_FIFO0_MESSAGE_LOST, 0);
  HAL_FDCAN_ActivateNotification(&_can.handle, FDCAN_IT_ARB_PROTOCOL_ERROR, 0);
  HAL_FDCAN_ActivateNotification(&_can.handle, FDCAN_IT_DATA_PROTOCOL_ERROR, 0);
  HAL_FDCAN_ActivateNotification(&_can.handle, FDCAN_IT_BUS_OFF, 0);
  if (ts.role == TS_SERVER) {
    HAL_FDCAN_ActivateNotification(&_can.handle, FDCAN_IT_TX_EVT_FIFO_NEW_DATA, 0);
    HAL_FDCAN_ActivateNotification(&_can.handle, FDCAN_IT_TIMEOUT_OCCURRED, 0);
  }
  ts.running = res && (ts.role == TS_SERVER);
#endif
  return res;
}

void STM32_CAN::stop() {
#if defined(HAL_CAN_MODULE_ENABLED)
#if defined(STM32_CAN1_TX_RX0_BLOCKED_BY_USB) && defined(STM32_CAN_USB_WORKAROUND_POLLING)
  HAL_CAN_DeactivateNotification(&_can.handle, CAN_IT_RX_FIFO1_MSG_PENDING);
#else
  HAL_CAN_DeactivateNotification(&_can.handle, CAN_IT_RX_FIFO0_MSG_PENDING);
  HAL_CAN_DeactivateNotification(&_can.handle, CAN_IT_TX_MAILBOX_EMPTY);
#endif
#elif defined(HAL_FDCAN_MODULE_ENABLED)
  HAL_FDCAN_DeactivateNotification(&_can.handle, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
  HAL_FDCAN_DeactivateNotification(&_can.handle, FDCAN_IT_TX_FIFO_EMPTY);
  HAL_FDCAN_DeactivateNotification(&_can.handle, FDCAN_IT_TX_EVT_FIFO_NEW_DATA);
  HAL_FDCAN_DeactivateNotification(&_can.handle, FDCAN_IT_TIMEOUT_OCCURRED);
  HAL_FDCAN_DeactivateNotification(&_can.handle, FDCAN_IT_RX_FIFO0_MESSAGE_LOST);
  HAL_FDCAN_DeactivateNotification(&_can.handle, FDCAN_IT_ARB_PROTOCOL_ERROR);
  HAL_FDCAN_DeactivateNotification(&_can.handle, FDCAN_IT_DATA_PROTOCOL_ERROR);
  HAL_FDCAN_DeactivateNotification(&_can.handle, FDCAN_IT_BUS_OFF);
  ts.running = false;
#endif

/** Calls Stop internally, clears all errors */
#if defined(HAL_CAN_MODULE_ENABLED)
  HAL_CAN_DeInit(&_can.handle);
#elif defined(HAL_FDCAN_MODULE_ENABLED)
  HAL_FDCAN_DeInit(&_can.handle);
#endif
}

/**-------------------------------------------------------------
 *     post begin(), setup filters, data transfer
 * -------------------------------------------------------------
 */

#if defined(HAL_CAN_MODULE_ENABLED)
bool STM32_CAN::write(CAN_message_t &CAN_tx_msg, bool sendMB) {
  bool ret = true;
  uint32_t TxMailbox;
  CAN_TxHeaderTypeDef TxHeader;
  if (!_can.handle.Instance) {
    return false;
  }

#if !defined(STM32_CAN1_TX_RX0_BLOCKED_BY_USB)
  __HAL_CAN_DISABLE_IT(&_can.handle, CAN_IT_TX_MAILBOX_EMPTY);
#endif

  if (CAN_tx_msg.flags.extended == 1)  // Extended ID when CAN_tx_msg.flags.extended is 1
  {
    TxHeader.ExtId = CAN_tx_msg.id;
    TxHeader.IDE = CAN_ID_EXT;
  } else  // Standard ID otherwise
  {
    TxHeader.StdId = CAN_tx_msg.id;
    TxHeader.IDE = CAN_ID_STD;
  }

  if (CAN_tx_msg.flags.remote == 1)  // Remote frame when CAN_tx_msg.flags.remote is 1
  {
    TxHeader.RTR = CAN_RTR_REMOTE;
    TxHeader.DLC = 0;
  } else {
    TxHeader.RTR = CAN_RTR_DATA;
    TxHeader.DLC = CAN_tx_msg.len;
  }

  TxHeader.TransmitGlobalTime = DISABLE;

  if (HAL_CAN_AddTxMessage(&_can.handle, &TxHeader, CAN_tx_msg.buf, &TxMailbox) != HAL_OK) {
    /* in normal situation we add up the message to TX ring buffer, if there is no free TX mailbox. But the TX mailbox interrupt is using this same function
    to move the messages from ring buffer to empty TX mailboxes, so for that use case, there is this check */
    if (sendMB != true) {
      if (addToRingBuffer(txRing, CAN_tx_msg) == false) {
        ret = false;  // no more room
      }
    } else {
      ret = false;
    }
  }

#if !defined(STM32_CAN1_TX_RX0_BLOCKED_BY_USB)
  __HAL_CAN_ENABLE_IT(&_can.handle, CAN_IT_TX_MAILBOX_EMPTY);
#endif
  return ret;
}

#elif defined(HAL_FDCAN_MODULE_ENABLED)

static const uint8_t DLCtoLength[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64};

static uint8_t lengthToDLC(uint8_t length) {
  if (length <= 8) {
    return length;
  } else if (length <= 24) {
    return 8 + ((length - 5) >> 2);
  } else {
    return (12 + ((length - 1) >> 4)) & 0x0FUL;
  }
}

bool STM32_CAN::write(CAN_message_t &CAN_tx_msg, bool sendMB) {
  bool ret = true;
  FDCAN_TxHeaderTypeDef TxHeader;
  if (!_can.handle.Instance) {
    return false;
  }

  __HAL_FDCAN_DISABLE_IT(&_can.handle, FDCAN_IT_TX_FIFO_EMPTY);

  if (CAN_tx_msg.flags.extended) {
    TxHeader.Identifier = CAN_tx_msg.id & 0x1FFFFFFFU;
    TxHeader.IdType = FDCAN_EXTENDED_ID;
  } else {
    TxHeader.Identifier = CAN_tx_msg.id & 0x7FF;
    TxHeader.IdType = FDCAN_STANDARD_ID;
  }

  if (CAN_tx_msg.flags.remote) {
    TxHeader.TxFrameType = FDCAN_REMOTE_FRAME;
    TxHeader.DataLength = 0;
  } else {
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = lengthToDLC(CAN_tx_msg.len);
  }

  TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  TxHeader.FDFormat = CAN_tx_msg.flags.fd_frame ? FDCAN_FD_CAN : FDCAN_CLASSIC_CAN;
  TxHeader.BitRateSwitch = CAN_tx_msg.flags.fd_rateswitch ? FDCAN_BRS_ON : FDCAN_BRS_OFF;
  TxHeader.TxEventFifoControl = CAN_tx_msg.flags.tx_event ? FDCAN_STORE_TX_EVENTS : FDCAN_NO_TX_EVENTS;
  TxHeader.MessageMarker = CAN_tx_msg.marker;

  /** check for nonsensical combinations */
  if ((_can.handle.Init.FrameFormat == FRAME_FORMAT::CLASSIC && (CAN_tx_msg.flags.fd_frame || CAN_tx_msg.flags.fd_rateswitch || CAN_tx_msg.len > 8)) || (_can.handle.Init.FrameFormat != FRAME_FORMAT::CLASSIC && (!CAN_tx_msg.flags.fd_frame && (CAN_tx_msg.flags.fd_rateswitch || CAN_tx_msg.len > 8))) || (_can.handle.Init.FrameFormat == FRAME_FORMAT::FD_NO_BRS && CAN_tx_msg.flags.fd_rateswitch)) {
    ret = false;
  }

  /** write() may be called from main code, from interrupts of this library (time sync) and from user
   *  interrupts (markEvent). Keep the hardware FIFO put and the ring buffer insert atomic. */
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  if (ret && HAL_FDCAN_AddMessageToTxFifoQ(&_can.handle, &TxHeader, CAN_tx_msg.buf) != HAL_OK) {
    /* in normal situation we add up the message to TX ring buffer, if there is no free TX mailbox. But the TX mailbox interrupt is using this same function
    to move the messages from ring buffer to empty TX mailboxes, so for that use case, there is this check */
    if (sendMB != true) {
      if (addToRingBuffer(txRing, CAN_tx_msg) == false) {
        ret = false;  // no more room
        es.txQFull++;
        es.last = CAN_ERR_TX_QUEUE_FULL;
      }
    } else {
      ret = false;
      es.txQFull++;
    }
  }
  __set_PRIMASK(primask);
  __HAL_FDCAN_ENABLE_IT(&_can.handle, FDCAN_IT_TX_FIFO_EMPTY);
  return ret;
}
#endif /* elif defined(HAL_FDCAN_MODULE_ENABLED) */

bool STM32_CAN::read(CAN_message_t &CAN_rx_msg) {
  bool ret;
  if (!_can.handle.Instance) {
    return false;
  }

#if defined(HAL_CAN_MODULE_ENABLED)
#if defined(STM32_CAN1_TX_RX0_BLOCKED_BY_USB) && defined(STM32_CAN_USB_WORKAROUND_POLLING)
  __HAL_CAN_DISABLE_IT(&_can.handle, CAN_IT_RX_FIFO1_MSG_PENDING);
#else
  __HAL_CAN_DISABLE_IT(&_can.handle, CAN_IT_RX_FIFO0_MSG_PENDING);
#endif
#elif defined(HAL_FDCAN_MODULE_ENABLED)
  __HAL_FDCAN_DISABLE_IT(&_can.handle, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
#endif

  ret = removeFromRingBuffer(rxRing, CAN_rx_msg);

#if defined(HAL_CAN_MODULE_ENABLED)
#if defined(STM32_CAN1_TX_RX0_BLOCKED_BY_USB) && defined(STM32_CAN_USB_WORKAROUND_POLLING)
  __HAL_CAN_ENABLE_IT(&_can.handle, CAN_IT_RX_FIFO1_MSG_PENDING);
#else
  __HAL_CAN_ENABLE_IT(&_can.handle, CAN_IT_RX_FIFO0_MSG_PENDING);
#endif
#elif defined(HAL_FDCAN_MODULE_ENABLED)
  __HAL_FDCAN_ENABLE_IT(&_can.handle, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
#endif
  return ret;
}

#if defined(HAL_CAN_MODULE_ENABLED)

uint8_t STM32_CAN::getFilterBankCount(IDE std_ext) {
  (void) std_ext;
  if (_can.handle.Instance == nullptr) {
    return 0;
  }
#ifdef CAN2
  if (_can.handle.Instance == CAN1) {
    return STM32_CAN_CAN2_FILTER_OFFSET;
  }
  if (_can.handle.Instance == CAN2) {
    return STM32_CAN_DUAL_CAN_FILTER_COUNT - STM32_CAN_CAN2_FILTER_OFFSET;
  }
#endif
  return STM32_CAN_SINGLE_CAN_FILTER_COUNT;
}

static uint32_t format32bitFilter(uint32_t id, IDE std_ext, bool mask) {
  uint32_t id_reg;
  if (std_ext == AUTO) {
    std_ext = (id <= 0x7FF) ? STD : EXT;
  }
  if (std_ext == STD) {
    id <<= 18;
  }
  id_reg = id << 3;
  //set IDE bit
  if (mask || std_ext == EXT) {
    id_reg |= (1 << 2);
  }
  return id_reg;
}

static uint32_t format16bitFilter(uint32_t id, IDE std_ext, bool mask) {
  uint32_t id_reg;
  if (std_ext == AUTO) {
    std_ext = (id <= 0x7FF) ? STD : EXT;
  }
  if (std_ext == STD) {
    id <<= 18;
  }
  //set STID
  id_reg = (id >> (18 - 5)) & 0xFFE0UL;
  //set EXTI [17:15]
  id_reg |= (id >> (18 - 3)) & 0x003UL;
  //set IDE bit
  if (mask || std_ext == EXT) {
    id_reg |= (1 << 3);
  }
  return id_reg;
}

bool STM32_CAN::setFilter(uint8_t bank_num, bool enabled, FILTER_ACTION action) {
  CAN_TypeDef *can_ip = _can.handle.Instance;
  if (!_can.handle.Instance) {
    return false;
  }
/** CAN2 shares filter banks with CAN1
   * Driver allocates equal amount to each
   * Filter Banks located at CAN1 base address
  */
#ifdef CAN2
  if (_can.handle.Instance == CAN2) {
    can_ip = CAN1;
    bank_num += STM32_CAN_CAN2_FILTER_OFFSET;
  }
#endif

  uint32_t filternbrbitpos = (uint32_t) 1 << (bank_num & 0x1FU);

  /* Initialisation mode for the filter */
  SET_BIT(can_ip->FMR, CAN_FMR_FINIT);

  /* Filter Deactivation */
  CLEAR_BIT(can_ip->FA1R, filternbrbitpos);

  /* Filter FIFO assignment */
  switch (action) {
  case FILTER_ACTION::STORE_FIFO0:
    CLEAR_BIT(can_ip->FFA1R, filternbrbitpos);
    break;
  case FILTER_ACTION::STORE_FIFO1:
    SET_BIT(can_ip->FFA1R, filternbrbitpos);
    break;
  }

  /* Filter activation */
  if (enabled) {
    SET_BIT(can_ip->FA1R, filternbrbitpos);
  }
  /* Leave the initialisation mode for the filter */
  CLEAR_BIT(can_ip->FMR, CAN_FMR_FINIT);
  return true;
}

bool STM32_CAN::setFilterSingleMask(uint8_t bank_num, uint32_t id, uint32_t mask, IDE std_ext, FILTER_ACTION action, bool enabled) {
  uint32_t id_reg = format32bitFilter(id, std_ext, false);
  uint32_t mask_reg = format32bitFilter(mask, std_ext, true);
  return setFilterRaw(bank_num, id_reg, mask_reg, CAN_FILTERMODE_IDMASK, CAN_FILTERSCALE_32BIT, action, enabled);
}

bool STM32_CAN::setFilterDualID(uint8_t bank_num, uint32_t id1, uint32_t id2, IDE std_ext1, IDE std_ext2, FILTER_ACTION action, bool enabled) {
  uint32_t id = format32bitFilter(id1, std_ext1, false);
  uint32_t mask = format32bitFilter(id2, std_ext2, false);
  return setFilterRaw(bank_num, id, mask, CAN_FILTERMODE_IDLIST, CAN_FILTERSCALE_32BIT, action, enabled);
}

bool STM32_CAN::setFilterDualMask(uint8_t bank_num, uint32_t id1, uint32_t mask1, IDE std_ext1, uint32_t id2, uint32_t mask2, IDE std_ext2, FILTER_ACTION action, bool enabled) {
  uint32_t id = (uint32_t) format16bitFilter(id1, std_ext1, false) | (((uint32_t) format16bitFilter(mask1, std_ext1, true)) << 16);
  uint32_t mask = (uint32_t) format16bitFilter(id2, std_ext2, false) | (((uint32_t) format16bitFilter(mask2, std_ext2, true)) << 16);
  return setFilterRaw(bank_num, id, mask, CAN_FILTERMODE_IDMASK, CAN_FILTERSCALE_16BIT, action, enabled);
}

bool STM32_CAN::setFilterQuadID(uint8_t bank_num, uint32_t id1, IDE std_ext1, uint32_t id2, IDE std_ext2, uint32_t id3, IDE std_ext3, uint32_t id4, IDE std_ext4, FILTER_ACTION action, bool enabled) {
  uint32_t id = (uint32_t) format16bitFilter(id1, std_ext1, false) | (((uint32_t) format16bitFilter(id2, std_ext2, false)) << 16);
  uint32_t mask = (uint32_t) format16bitFilter(id3, std_ext3, false) | (((uint32_t) format16bitFilter(id4, std_ext4, false)) << 16);
  return setFilterRaw(bank_num, id, mask, CAN_FILTERMODE_IDLIST, CAN_FILTERSCALE_16BIT, action, enabled);
}

bool STM32_CAN::setFilter(uint8_t bank_num, uint32_t filter_id, uint32_t mask, IDE std_ext, uint32_t filter_mode, uint32_t filter_scale, uint32_t fifo) {
  /** NOTE: legacy, this function only implemented 32 bit scaling mode in mask mode, other modes will be broken*/
  if (filter_scale != CAN_FILTERSCALE_32BIT) {
    core_debug("WARNING: legacy function only implements 32 bit filter scale. Filter will be broken!\n");
  }
  if (filter_scale != CAN_FILTERMODE_IDMASK) {
    core_debug("WARNING: legacy function only implements ID Mask mode. Filter will be broken!\n");
  }
  /** re-implement broken implementation for legacy behaviour */
  uint32_t id_reg = format32bitFilter(filter_id, std_ext, false);
  uint32_t mask_reg = format32bitFilter(mask, std_ext, true);
  FILTER_ACTION action = (fifo == CAN_FILTER_FIFO0) ? FILTER_ACTION::STORE_FIFO0 : FILTER_ACTION::STORE_FIFO1;
  return !setFilterRaw(bank_num, id_reg, mask_reg, filter_mode, filter_scale, action);
}

bool STM32_CAN::setFilterRaw(uint8_t bank_num, uint32_t id, uint32_t mask, uint32_t filter_mode, uint32_t filter_scale, FILTER_ACTION action, bool enabled) {
  CAN_FilterTypeDef sFilterConfig;
  if (!_can.handle.Instance) {
    return false;
  }

  sFilterConfig.FilterBank = bank_num;
  sFilterConfig.FilterMode = filter_mode;
  sFilterConfig.FilterScale = filter_scale;
#if defined(STM32_CAN1_TX_RX0_BLOCKED_BY_USB) && defined(STM32_CAN_USB_WORKAROUND_POLLING)
  if (action == FILTER_ACTION::STORE_FIFO0) {
    core_debug("WARNING: RX0 IRQ is blocked by USB Driver. Events only handled by polling and RX1 events!\n");
  }
#endif
  switch (action) {
  case FILTER_ACTION::STORE_FIFO0:
    sFilterConfig.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    break;
  case FILTER_ACTION::STORE_FIFO1:
    sFilterConfig.FilterFIFOAssignment = CAN_FILTER_FIFO1;
    break;
  }
  sFilterConfig.FilterActivation = enabled ? ENABLE : DISABLE;

  sFilterConfig.FilterIdLow = id & 0xFFFFUL;
  sFilterConfig.FilterIdHigh = id >> 16;
  sFilterConfig.FilterMaskIdLow = mask & 0xFFFFUL;
  sFilterConfig.FilterMaskIdHigh = mask >> 16;

#ifdef CAN2
  sFilterConfig.SlaveStartFilterBank = STM32_CAN_CAN2_FILTER_OFFSET;
  if (_can.handle.Instance == CAN2) {
    sFilterConfig.FilterBank += STM32_CAN_CAN2_FILTER_OFFSET;
    if (sFilterConfig.FilterBank >= STM32_CAN_DUAL_CAN_FILTER_COUNT) {
      return false;
    }
  } else
#endif
      if (sFilterConfig.FilterBank >= STM32_CAN_SINGLE_CAN_FILTER_COUNT) {
    return false;
  }
  // Enable filter
  return (HAL_CAN_ConfigFilter(&_can.handle, &sFilterConfig) == HAL_OK);
}

#elif defined(HAL_FDCAN_MODULE_ENABLED)

uint8_t STM32_CAN::getFilterBankCount(IDE std_ext) {
  if (_can.handle.Instance == nullptr) {
    return 0;
  }
  if (std_ext == STD) {
    return _can.handle.Init.StdFiltersNbr - (ts.role == TS_CLIENT ? 1 : 0);  // last bank is used by a time sync client
  } else if (std_ext == EXT) {
    return _can.handle.Init.ExtFiltersNbr;
  } else {
    return 0;
  }
}

bool STM32_CAN::setFilter(uint8_t bank_num, bool enabled, FILTER_ACTION action, IDE std_ext) {
  uint32_t *pFilter;
  uint32_t config = FDCAN_FILTER_DISABLE;
  if (!_can.handle.Instance) {
    return false;
  }
  if (enabled) {
    switch (action) {
    case STORE_FIFO0:
      config = FDCAN_FILTER_TO_RXFIFO0;
      break;
    case STORE_FIFO1:
      config = FDCAN_FILTER_TO_RXFIFO1;
      break;
    case REJECT:
      config = FDCAN_FILTER_REJECT;
      break;
    case HIGH_PRIORITY:
      config = FDCAN_FILTER_HP;
      break;
    case STORE_FIFO0_HIGH_PRIORITY:
      config = FDCAN_FILTER_TO_RXFIFO0_HP;
      break;
    case STORE_FIFO1_HIGH_PRIORITY:
      config = FDCAN_FILTER_TO_RXFIFO1_HP;
      break;
#ifdef FDCAN_FILTER_TO_RXBUFFER
    case STORE_RX_BUFFER:
      config = FDCAN_FILTER_TO_RXBUFFER;
      break;
#endif
    default:
      config = FDCAN_FILTER_DISABLE;
      break;
    }
  }

  switch (std_ext) {
  case STD:
    if (bank_num >= _can.handle.Init.StdFiltersNbr) {
      return false;
    }
    if (timeSyncReservedBank(bank_num, STD)) {
      return false;
    }
    pFilter = (uint32_t *) (_can.handle.msgRam.StandardFilterSA + (bank_num * STM32_FDCAN_SF_Size));
    pFilter[0] = (pFilter[0] & ~(STM32_FDCAN_SF_EC_Msk)) | ((config << (STM32_FDCAN_SF_EC_Pos)) & STM32_FDCAN_SF_EC_Msk);
    break;
  case EXT:
    if (bank_num >= _can.handle.Init.ExtFiltersNbr) {
      return false;
    }
    pFilter = (uint32_t *) (_can.handle.msgRam.ExtendedFilterSA + (bank_num * STM32_FDCAN_EF_Size));
    pFilter[0] = (pFilter[0] & ~(STM32_FDCAN_EF_W0_EC_Msk)) | ((config << (STM32_FDCAN_EF_W0_EC_Pos)) & STM32_FDCAN_EF_W0_EC_Msk);
    break;
  default:
    return false;
  }
  return true;
}

bool STM32_CAN::setFilterSingleMask(uint8_t bank_num, uint32_t id, uint32_t mask, IDE std_ext, FILTER_ACTION action, bool enabled) {
  return setFilterRaw(bank_num, id, mask, std_ext, FDCAN_FILTER_MASK, action, enabled);
}

/** NOTE: FDCAN does not support dual filter with different id types. std_ext1 has to be equal to std_ext2 */
bool STM32_CAN::setFilterDualID(uint8_t bank_num, uint32_t id1, uint32_t id2, IDE std_ext1, IDE std_ext2, FILTER_ACTION action, bool enabled) {
  bool std1 = (std_ext1 == STD || (std_ext1 == AUTO && id1 <= 0x7FFUL));
  bool std2 = (std_ext2 == STD || (std_ext2 == AUTO && id2 <= 0x7FFUL));
  if (std1 != std2) {
    core_debug("ERROR: Dual ID Filter have to use same ID type!\n");
  }
  return setFilterRaw(bank_num, id1, id2, std_ext1, FDCAN_FILTER_DUAL, action, enabled);
}

bool STM32_CAN::setFilterRange(uint8_t bank_num, uint32_t id1, uint32_t id2, IDE std_ext, FILTER_ACTION action, bool enabled, bool nEIDM) {
  bool std = (std_ext == STD || (std_ext == AUTO && id1 <= 0x7FFUL && id2 <= 0x7FFUL));
  if (std && nEIDM) {
    core_debug("ERROR: Can not apply extended ID and mask register with standard ids!\n");
    nEIDM = false;
  }
  return setFilterRaw(bank_num, id1, id2, std_ext, nEIDM ? FDCAN_FILTER_RANGE_NO_EIDM : FDCAN_FILTER_RANGE, action, enabled);
}

#ifdef FDCAN_FILTER_TO_RXBUFFER
bool STM32_CAN::setFilterSingleRxBuf(uint8_t bank_num, uint32_t id, IDE std_ext, uint8_t buf_index, bool cal_msg, bool enabled) {
  /** special filter type, re-using some non-used args for other purposes
   * mask -> buf_index
   * cal_msg -> filter_mode (using FDCAN_FILTER_RANGE to encode normal messages)
   */
  return setFilterRaw(bank_num, id, buf_index, std_ext, cal_msg ? FDCAN_FILTER_DUAL : FDCAN_FILTER_RANGE, STORE_RX_BUFFER, enabled);
}
#endif

bool STM32_CAN::setFilterRaw(uint8_t bank_num, uint32_t id, uint32_t mask, IDE std_ext, uint32_t filter_type, FILTER_ACTION action, bool enabled) {
  FDCAN_FilterTypeDef sFilterConfig;
  if (!_can.handle.Instance) {
    return false;
  }

  sFilterConfig.FilterIndex = bank_num;
  sFilterConfig.FilterType = filter_type;

  sFilterConfig.FilterConfig = FDCAN_FILTER_DISABLE;
  if (enabled) {
    switch (action) {
    case STORE_FIFO0:
      sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
      break;
    case STORE_FIFO1:
      sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO1;
      break;
    case REJECT:
      sFilterConfig.FilterConfig = FDCAN_FILTER_REJECT;
      break;
    case HIGH_PRIORITY:
      sFilterConfig.FilterConfig = FDCAN_FILTER_HP;
      break;
    case STORE_FIFO0_HIGH_PRIORITY:
      sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0_HP;
      break;
    case STORE_FIFO1_HIGH_PRIORITY:
      sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO1_HP;
      break;
#ifdef FDCAN_FILTER_TO_RXBUFFER
    case STORE_RX_BUFFER:
      sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXBUFFER;
      /** Special filter type, use mask input as buffer index,
         * using filter type to specify cal message arg
         * FilterID2 and FilterType are ignored by HAL in this case
         */
      sFilterConfig.RxBufferIndex = mask;
      sFilterConfig.IsCalibrationMsg = (filter_type == FDCAN_FILTER_RANGE) ? 0UL : 1UL;
      if (sFilterConfig.RxBufferIndex >= _can.handle.Init.RxBuffersNbr) {
        return false;
      }
      break;
#endif
    }
  }

  if (std_ext == STD || (std_ext == AUTO && id <= 0x7FFUL)) {
    if (bank_num >= _can.handle.Init.StdFiltersNbr) {
      return false;
    }
    if (timeSyncReservedBank(bank_num, STD)) {
      return false;
    }
    /** Unapplicable filter type for standard filters, set to normal range */
    if (sFilterConfig.FilterType == FDCAN_FILTER_RANGE_NO_EIDM) {
      sFilterConfig.FilterType = FDCAN_FILTER_RANGE;
    }
    sFilterConfig.IdType = FDCAN_STANDARD_ID;
    /** Mask relevant bits in case user supplies wider mask than allowed (HAL does not mask) */
    sFilterConfig.FilterID1 = id & 0x7FFUL;
    sFilterConfig.FilterID2 = mask & 0x7FFUL;
  } else {
    if (bank_num >= _can.handle.Init.ExtFiltersNbr) {
      return false;
    }
    sFilterConfig.IdType = FDCAN_EXTENDED_ID;
    /** Mask relevant bits in case user supplies wider mask than allowed (HAL does not mask) */
    sFilterConfig.FilterID1 = id & 0x1FFFFFFFUL;
    sFilterConfig.FilterID2 = mask & 0x1FFFFFFFUL;
  }

  return (HAL_FDCAN_ConfigFilter(&_can.handle, &sFilterConfig) == HAL_OK);
}

#endif /* elif defined(HAL_FDCAN_MODULE_ENABLED) */

/**-------------------------------------------------------------
 *     Teensy FlexCAN compatibility functions
 * -------------------------------------------------------------
 */

void STM32_CAN::setMBFilter(CAN_BANK bank_num, CAN_FLTEN input) {
  setFilter(bank_num, (input == ACCEPT_ALL));
}

void STM32_CAN::setMBFilter(CAN_FLTEN input) {
#if defined(HAL_CAN_MODULE_ENABLED)
  for (uint8_t bank_num = 0; bank_num < STM32_CAN_SINGLE_CAN_FILTER_COUNT; bank_num++) {
    setFilter(bank_num, (input == ACCEPT_ALL));
  }
#elif defined(HAL_FDCAN_MODULE_ENABLED)
  /** NOTE: this does overwrite the filter action with default, but this lagecy API
   *  does not allow setting FIFO target, so default would be uses anyway*/
  for (uint8_t bank_num = 0; bank_num < _can.handle.Init.StdFiltersNbr; bank_num++) {
    setFilter(bank_num, (input == ACCEPT_ALL));
  }
  for (uint8_t bank_num = 0; bank_num < _can.handle.Init.ExtFiltersNbr; bank_num++) {
    setFilter(bank_num, (input == ACCEPT_ALL), CAN_FILTER_DEFAULT_ACTION, EXT);
  }
#endif
}

bool STM32_CAN::setMBFilterProcessing(CAN_BANK bank_num, uint32_t filter_id, uint32_t mask, IDE std_ext) {
  // just convert the MB number enum to bank number.
  return !setFilterSingleMask(uint8_t(bank_num), filter_id, mask, std_ext);
}

bool STM32_CAN::setMBFilter(CAN_BANK bank_num, uint32_t id1, IDE std_ext) {
  // by setting the mask to 0x1FFFFFFF we only filter the ID set as Filter ID.
  return !setFilterSingleMask(uint8_t(bank_num), id1, 0x1FFFFFFF, std_ext);
}

bool STM32_CAN::setMBFilter(CAN_BANK bank_num, uint32_t id1, uint32_t id2, IDE std_ext) {
  return !setFilterDualID(uint8_t(bank_num), id1, id2, std_ext, std_ext);
}

void STM32_CAN::initializeFilters() {
  if (filtersInitialized) {
    return;
  }
  filtersInitialized = true;

#if defined(HAL_CAN_MODULE_ENABLED)

  /** Let everything in by default */
  setFilterRaw(0, 0UL, 0UL, CAN_FILTERMODE_IDMASK, CAN_FILTERSCALE_32BIT,
               FILTER_ACTION::CAN_FILTER_DEFAULT_ACTION, true);

  /** turn off all other filters that might sill be setup from before */
  for (uint8_t bank_num = 1; bank_num < STM32_CAN_SINGLE_CAN_FILTER_COUNT; bank_num++) {
    setFilter(bank_num, false);
  }

#elif defined(HAL_FDCAN_MODULE_ENABLED)
  /** Let everything in by default */
  setFilterSingleMask(0, 0UL, 0UL, STD);
  setFilterSingleMask(0, 0UL, 0UL, EXT);

  /** turn off all other filters that might sill be setup from before */
  for (uint8_t bank_num = 1; bank_num < _can.handle.Init.StdFiltersNbr; bank_num++) {
    setFilter(bank_num, false);
  }
  for (uint8_t bank_num = 1; bank_num < _can.handle.Init.ExtFiltersNbr; bank_num++) {
    setFilter(bank_num, false, CAN_FILTER_DEFAULT_ACTION, EXT);
  }
#endif
}

void STM32_CAN::initializeBuffers() {
  if (isInitialized()) {
    return;
  }

  // set up the transmit and receive ring buffers
  if (tx_buffer == 0) {
    tx_buffer = new CAN_message_t[sizeTxBuffer];
  }
  initRingBuffer(txRing, tx_buffer, sizeTxBuffer);

  if (rx_buffer == 0) {
    rx_buffer = new CAN_message_t[sizeRxBuffer];
  }
  initRingBuffer(rxRing, rx_buffer, sizeRxBuffer);
}

void STM32_CAN::freeBuffers() {
  txRing.head = 0;
  txRing.tail = 0;
  txRing.buffer = nullptr;
  delete[] tx_buffer;
  tx_buffer = nullptr;

  rxRing.head = 0;
  rxRing.tail = 0;
  rxRing.buffer = nullptr;
  delete[] rx_buffer;
  rx_buffer = nullptr;
}

void STM32_CAN::initRingBuffer(RingbufferTypeDef &ring, volatile CAN_message_t *buffer, uint32_t size) {
  ring.buffer = buffer;
  ring.size = size;
  ring.head = 0;
  ring.tail = 0;
}

bool STM32_CAN::addToRingBuffer(RingbufferTypeDef &ring, const CAN_message_t &msg) {
  uint16_t nextEntry;
  nextEntry = (ring.head + 1) % ring.size;

  // check if the ring buffer is full
  if (nextEntry == ring.tail) {
    return (false);
  }

  // add the element to the ring */
  memcpy((void *) &ring.buffer[ring.head], (void *) &msg, sizeof(CAN_message_t));

  // bump the head to point to the next free entry
  ring.head = nextEntry;

  return (true);
}

bool STM32_CAN::removeFromRingBuffer(RingbufferTypeDef &ring, CAN_message_t &msg) {
  // check if the ring buffer has data available
  if (isRingBufferEmpty(ring) == true) {
    return (false);
  }

  // copy the message
  memcpy((void *) &msg, (void *) &ring.buffer[ring.tail], sizeof(CAN_message_t));

  // bump the tail pointer
  ring.tail = (ring.tail + 1) % ring.size;
  return (true);
}

bool STM32_CAN::isRingBufferEmpty(RingbufferTypeDef &ring) {
  if (ring.head == ring.tail) {
    return (true);
  }

  return (false);
}

uint32_t STM32_CAN::ringBufferCount(RingbufferTypeDef &ring) {
  int32_t entries;
  entries = ring.head - ring.tail;

  if (entries < 0) {
    entries += ring.size;
  }
  return ((uint32_t) entries);
}

#if defined(HAL_CAN_MODULE_ENABLED)
void STM32_CAN::setBaudRateValues(uint16_t prescaler, uint16_t timeseg1,
                                  uint8_t timeseg2, uint8_t sjw, bool data_phase) {
  uint32_t _SyncJumpWidth = 0;
  uint32_t _TimeSeg1 = 0;
  uint32_t _TimeSeg2 = 0;
  uint32_t _Prescaler = 0;
  (void) data_phase;

  /* the CAN specification (v2.0) states that SJW shall be programmable between
   * 1 and min(4, timeseg1)... the bxCAN documentation doesn't mention this
   */
  if (sjw > 4) {
    sjw = 4;
  }
  if (sjw > timeseg1) {
    sjw = timeseg1;
  }

  switch (sjw) {
  case 0:
  case 1:
    _SyncJumpWidth = CAN_SJW_1TQ;
    break;
  case 2:
    _SyncJumpWidth = CAN_SJW_2TQ;
    break;
  case 3:
    _SyncJumpWidth = CAN_SJW_3TQ;
    break;
  case 4:
  default: /* limit to 4 */
    _SyncJumpWidth = CAN_SJW_4TQ;
    break;
  }

  switch (timeseg1) {
  case 1:
    _TimeSeg1 = CAN_BS1_1TQ;
    break;
  case 2:
    _TimeSeg1 = CAN_BS1_2TQ;
    break;
  case 3:
    _TimeSeg1 = CAN_BS1_3TQ;
    break;
  case 4:
    _TimeSeg1 = CAN_BS1_4TQ;
    break;
  case 5:
    _TimeSeg1 = CAN_BS1_5TQ;
    break;
  case 6:
    _TimeSeg1 = CAN_BS1_6TQ;
    break;
  case 7:
    _TimeSeg1 = CAN_BS1_7TQ;
    break;
  case 8:
    _TimeSeg1 = CAN_BS1_8TQ;
    break;
  case 9:
    _TimeSeg1 = CAN_BS1_9TQ;
    break;
  case 10:
    _TimeSeg1 = CAN_BS1_10TQ;
    break;
  case 11:
    _TimeSeg1 = CAN_BS1_11TQ;
    break;
  case 12:
    _TimeSeg1 = CAN_BS1_12TQ;
    break;
  case 13:
    _TimeSeg1 = CAN_BS1_13TQ;
    break;
  case 14:
    _TimeSeg1 = CAN_BS1_14TQ;
    break;
  case 15:
    _TimeSeg1 = CAN_BS1_15TQ;
    break;
  case 16:
    _TimeSeg1 = CAN_BS1_16TQ;
    break;
  default:
    // should not happen
    _TimeSeg1 = CAN_BS1_1TQ;
    break;
  }

  switch (timeseg2) {
  case 1:
    _TimeSeg2 = CAN_BS2_1TQ;
    break;
  case 2:
    _TimeSeg2 = CAN_BS2_2TQ;
    break;
  case 3:
    _TimeSeg2 = CAN_BS2_3TQ;
    break;
  case 4:
    _TimeSeg2 = CAN_BS2_4TQ;
    break;
  case 5:
    _TimeSeg2 = CAN_BS2_5TQ;
    break;
  case 6:
    _TimeSeg2 = CAN_BS2_6TQ;
    break;
  case 7:
    _TimeSeg2 = CAN_BS2_7TQ;
    break;
  case 8:
    _TimeSeg2 = CAN_BS2_8TQ;
    break;
  default:
    // should not happen
    _TimeSeg2 = CAN_BS2_1TQ;
    break;
  }
  _Prescaler = prescaler;

  _can.handle.Init.SyncJumpWidth = _SyncJumpWidth;
  _can.handle.Init.TimeSeg1 = _TimeSeg1;
  _can.handle.Init.TimeSeg2 = _TimeSeg2;
  _can.handle.Init.Prescaler = _Prescaler;
}

#elif defined(HAL_FDCAN_MODULE_ENABLED)
void STM32_CAN::setBaudRateValues(uint16_t prescaler, uint16_t timeseg1, uint8_t timeseg2, uint8_t sjw, bool data_phase) {
  if (!data_phase) {
    _can.handle.Init.NominalPrescaler = prescaler;
    _can.handle.Init.NominalSyncJumpWidth = sjw;
    _can.handle.Init.NominalTimeSeg1 = timeseg1;
    _can.handle.Init.NominalTimeSeg2 = timeseg2;
  } else {
    _can.handle.Init.DataPrescaler = prescaler;
    _can.handle.Init.DataSyncJumpWidth = sjw;
    _can.handle.Init.DataTimeSeg1 = timeseg1;
    _can.handle.Init.DataTimeSeg2 = timeseg2;
  }
}
#endif

template <typename T, size_t N>
bool STM32_CAN::lookupBaudrate(int baud, const T (&table)[N]) {
  for (size_t i = 0; i < N; i++) {
    if (baud != (int) table[i].baudrate) {
      continue;
    }

    /* for the best chance at interoperability, use the widest SJW possible */
    setBaudRateValues(table[i].prescaler, table[i].timeseg1, table[i].timeseg2, 4);
    return true;
  }

  return false;
}

bool STM32_CAN::calculateBaudrate(uint32_t baudrate, uint32_t baudrate_data) {
  bool baud_set = false;
  bool baud_sw_set = false;
  uint8_t sjw;
  uint16_t bs1;
  uint8_t bs2;
  uint16_t prescaler;
#if defined(HAL_CAN_MODULE_ENABLED)
  (void) baudrate_data;
#endif

  const uint32_t frequency = getCanPeripheralClock();
  if (frequency == 0) {
    return false;
  }

  if (frequency == 48000000) {
    if (lookupBaudrate(baudrate, BAUD_RATE_TABLE_48M)) {
      baud_set = true;
    }
  } else if (frequency == 45000000) {
    if (lookupBaudrate(baudrate, BAUD_RATE_TABLE_45M)) {
      baud_set = true;
    }
  }

#if defined(HAL_CAN_MODULE_ENABLED)
  if (!baud_set && calculateBaudrateParameters(frequency, baudrate, prescaler, bs1, bs2, sjw, 1024, 16, 5)) /** bs2 max 8, sjw max 4 */
#elif defined(HAL_FDCAN_MODULE_ENABLED)
  if (!baud_set && calculateBaudrateParameters(frequency, baudrate, prescaler, bs1, bs2, sjw, 512, 256, 85)) /** bs2 max 128, sjw max 128 */
#endif
  {
    baud_set = true;
    setBaudRateValues(prescaler, bs1, bs2, sjw);
  }

#if defined(HAL_FDCAN_MODULE_ENABLED)
  /** if no bitrate switching is configured data bitrate registers will be ignored
   *  skip setting up bitraterate  */
  if (_can.handle.Init.FrameFormat != FDCAN_FRAME_FD_BRS) {
    baud_sw_set = true;
  }
  /** data bitrate has to be faster than normal */
  else if (baudrate_data <= baudrate) {
    return false;
  }

  if (!baud_sw_set && calculateBaudrateParameters(frequency, baudrate_data, prescaler, bs1, bs2, sjw, 32, 32, 10)) /** bs2 max 16, sjw max 16 */
  {
    baud_sw_set = true;
    setBaudRateValues(prescaler, bs1, bs2, sjw, true);
  }
  return baud_set && baud_sw_set;
#endif
  return baud_set;
}

bool STM32_CAN::calculateBaudrateParameters(uint32_t frequency, uint32_t baudrate, uint16_t &prescaler, uint16_t &bs1, uint8_t &bs2, uint8_t &sjw, uint16_t prescaler_max, uint16_t bs1_max, uint8_t bs2_max) {
  for (prescaler = 1; prescaler <= prescaler_max; prescaler += 1) {
    if (frequency % prescaler != 0) {
      continue;
    }
    const uint32_t can_freq = frequency / prescaler;
    if (can_freq % baudrate != 0) {
      continue;
    }
    const uint32_t tq = can_freq / baudrate;
    if (tq < 8 || tq > 25) {
      continue;
    }

    // Target ~87.5% sample point (standard CiA / USB-CAN adapter timing)
    bs2 = (tq + 4) / 8;
    if (bs2 < 1) {
      bs2 = 1;
    }
    bs1 = tq - 1 - bs2;

    if (bs1 <= bs1_max && bs2 <= bs2_max) {
      sjw = (bs2 > 4) ? 4 : bs2;
      return true;
    }
  }
  return false;
}

#if defined(HAL_FDCAN_MODULE_ENABLED)
void STM32_CAN::configureFdcanClockSource(void) {
#if defined(STM32G4xx) || defined(STM32C0xx)
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {};
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_FDCAN;
  PeriphClkInit.FdcanClockSelection = RCC_FDCANCLKSOURCE_PCLK1;
  HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit);
#endif
}
#endif

uint32_t STM32_CAN::getCanPeripheralClock() {
#if defined(HAL_CAN_MODULE_ENABLED)
  //All bxCAN get clocked by APB1 / PCLK1
  return HAL_RCC_GetPCLK1Freq();
#elif defined(HAL_FDCAN_MODULE_ENABLED)
#ifdef STM32_FDCAN_HAS_CLOCK_CALIBRATION_UNIT
  uint32_t div = (FDCAN_CCU->CCFG & FDCANCCU_CCFG_CDIV) >> FDCANCCU_CCFG_CDIV_Pos;
#else
  uint32_t div = (FDCAN_CONFIG->CKDIV & FDCAN_CKDIV_PDIV_Msk) >> FDCAN_CKDIV_PDIV_Pos;
#endif
  //decode register value to devider
  if (!div) {
    div = 1;
  } else {
    div <<= 1;
  }

  return HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_FDCAN) / div;
#endif
}

#if defined(HAL_CAN_MODULE_ENABLED)

void STM32_CAN::enableMBInterrupts() {
  if (_can.handle.Instance == CAN1) {
#ifdef CAN1_IRQn_AIO
    HAL_NVIC_EnableIRQ(CAN1_IRQn_AIO);
#else
#if defined(STM32_CAN1_TX_RX0_BLOCKED_BY_USB) && defined(STM32_CAN_USB_WORKAROUND_POLLING)
    HAL_NVIC_EnableIRQ(CAN1_RX1_IRQn);
#else
    HAL_NVIC_EnableIRQ(CAN1_TX_IRQn);
    HAL_NVIC_EnableIRQ(CAN1_RX0_IRQn);
#endif
#endif /** else defined(CAN1_IRQn_AIO) */
  }
#ifdef CAN2
  else if (_can.handle.Instance == CAN2) {
    HAL_NVIC_EnableIRQ(CAN2_TX_IRQn);
    HAL_NVIC_EnableIRQ(CAN2_RX0_IRQn);
  }
#endif
#ifdef CAN3
  else if (_can.handle.Instance == CAN3) {
    HAL_NVIC_EnableIRQ(CAN3_TX_IRQn);
    HAL_NVIC_EnableIRQ(CAN3_RX0_IRQn);
  }
#endif
}

void STM32_CAN::disableMBInterrupts() {
  if (_can.handle.Instance == CAN1) {
#ifdef CAN1_IRQn_AIO
#if defined(HAL_CEC_MODULE_ENABLED) && defined(STM32_CAN1_SHARED_WITH_CEC)
    //only disable if cec instance is not set/used
    if (!phcec)
#endif
    {
      HAL_NVIC_DisableIRQ(CAN1_IRQn_AIO);
    }
#else
#if defined(STM32_CAN1_TX_RX0_BLOCKED_BY_USB) && defined(STM32_CAN_USB_WORKAROUND_POLLING)
    HAL_NVIC_DisableIRQ(CAN1_RX1_IRQn);
#else
    HAL_NVIC_DisableIRQ(CAN1_TX_IRQn);
    HAL_NVIC_DisableIRQ(CAN1_RX0_IRQn);
#endif
#endif /** else defined(CAN1_IRQn_AIO) */
  }
#ifdef CAN2
  else if (_can.handle.Instance == CAN2) {
    HAL_NVIC_DisableIRQ(CAN2_TX_IRQn);
    HAL_NVIC_DisableIRQ(CAN2_RX0_IRQn);
  }
#endif
#ifdef CAN3
  else if (_can.handle.Instance == CAN3) {
    HAL_NVIC_DisableIRQ(CAN3_TX_IRQn);
    HAL_NVIC_DisableIRQ(CAN3_RX0_IRQn);
  }
#endif
}

#elif defined(HAL_FDCAN_MODULE_ENABLED)

#if defined(STM32G0xx)
void STM32_CAN::enableMBInterrupts() {
  if (_can.handle.Instance == FDCAN1) {
    phfdcan1 = &_can.handle;
    HAL_NVIC_EnableIRQ(TIM16_FDCAN_IT0_IRQn);
  }
#ifdef FDCAN2
  else if (_can.handle.Instance == FDCAN2) {
    phfdcan2 = &_can.handle;
    HAL_NVIC_EnableIRQ(TIM16_FDCAN_IT0_IRQn);
  }
#endif
}

void STM32_CAN::disableMBInterrupts() {
  if (_can.handle.Instance == FDCAN1) {
    phfdcan1 = nullptr;
    /** NOTE: If timer is used and de-init with timerHandleDeinit() 
     * this IRQ is disabled even if phfdcan1 is still set, crippeling the FDCAN.
     * we try to be nice here and only disable IRQ if nothing else is using it anymore */
    if (!HardwareTimer_Handle[TIMER16_INDEX] && !phfdcan2) {
      HAL_NVIC_DisableIRQ(TIM16_FDCAN_IT0_IRQn);
    }
  }
#ifdef FDCAN2
  else if (_can.handle.Instance == FDCAN2) {
    phfdcan2 = nullptr;
    if (!HardwareTimer_Handle[TIMER16_INDEX] && !phfdcan1) {
      HAL_NVIC_DisableIRQ(TIM16_FDCAN_IT0_IRQn);
    }
  }
#endif
}

#else /* defined(STM32G0xx) */

void STM32_CAN::enableMBInterrupts() {
  if (_can.handle.Instance == FDCAN1) {
    HAL_NVIC_EnableIRQ(FDCAN1_IT0_IRQn);
  }
#ifdef FDCAN2
  else if (_can.handle.Instance == FDCAN2) {
    HAL_NVIC_EnableIRQ(FDCAN1_IT0_IRQn);
  }
#endif
#ifdef FDCAN3
  else if (_can.handle.Instance == FDCAN3) {
    HAL_NVIC_EnableIRQ(FDCAN3_IT0_IRQn);
  }
#endif
}

void STM32_CAN::disableMBInterrupts() {
  if (_can.handle.Instance == FDCAN1) {
    HAL_NVIC_DisableIRQ(FDCAN1_IT0_IRQn);
  }
#ifdef FDCAN2
  else if (_can.handle.Instance == FDCAN2) {
    HAL_NVIC_DisableIRQ(FDCAN1_IT0_IRQn);
  }
#endif
#ifdef FDCAN3
  else if (_can.handle.Instance == FDCAN3) {
    HAL_NVIC_DisableIRQ(FDCAN3_IT0_IRQn);
  }
#endif
}
#endif /* else defined(STM32G0xx) */
#endif /* defined(HAL_FDCAN_MODULE_ENABLED) */

void STM32_CAN::enableFIFO(bool status) {
  //Nothing to do here. The FIFO is on by default. This is just to work with code made for Teensy FlexCan.
  (void) status;
}

#if defined(HAL_FDCAN_MODULE_ENABLED)
/* Error handling
-----------------------------------------------------------------------------------------------------------------------------------------------------------------
 */
void STM32_CAN::setStartupCheck(bool enabled) {
  es.startupCheck = enabled;
}

void STM32_CAN::setAutoBusOffRecovery(bool enabled) {
  es.autoRecover = enabled;
}

void STM32_CAN::setNoAckAbort(uint8_t n) {
  es.noAckAbort = n;
}

const char *STM32_CAN::errorString(CAN_error_t e) {
  switch (e) {
  case CAN_ERR_NONE:
    return "no error";
  case CAN_ERR_NO_TRANSCEIVER:
    return "no transceiver detected (TX does not reach RX): check power, standby pin and wiring";
  case CAN_ERR_BUS_STUCK_DOMINANT:
    return "bus stuck dominant: CANH/CANL short or RX held low";
  case CAN_ERR_INVALID_PINS:
    return "rx/tx pins do not belong to a CAN peripheral";
  case CAN_ERR_PERIPHERAL_BUSY:
    return "CAN peripheral already in use";
  case CAN_ERR_BAUDRATE:
    return "baudrate can not be generated from the CAN clock";
  case CAN_ERR_INIT:
    return "CAN peripheral failed to initialize";
  case CAN_ERR_TX_NO_ACK:
    return "frame not acknowledged: no other node, wrong baudrate or broken bus";
  case CAN_ERR_TX_QUEUE_FULL:
    return "send queue full, frame not sent";
  case CAN_ERR_BUS_OFF:
    return "bus off: too many transmit errors";
  case CAN_ERR_RX_OVERFLOW:
    return "receive overflow: frames lost";
  case CAN_ERR_BIT:
    return "bit error";
  case CAN_ERR_STUFF:
    return "stuff error";
  case CAN_ERR_FORM:
    return "form error";
  case CAN_ERR_CRC:
    return "CRC error";
  case CAN_ERR_RAM_ACCESS:
    return "message RAM access failure";
  }
  return "unknown error";
}

/** Reading PSR clears the last error code in hardware, and the HAL calls the error status callback (which wants
 *  the bus off flag) before the error callback (which wants the error code). So every read goes through here
 *  and keeps the codes until the error callback has consumed them. */
void STM32_CAN::errSnapshotPsr(FDCAN_ProtocolStatusTypeDef &ps) {
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  HAL_FDCAN_GetProtocolStatus(&_can.handle, &ps);
  if (ps.LastErrorCode != FDCAN_PROTOCOL_ERROR_NONE && ps.LastErrorCode != FDCAN_PROTOCOL_ERROR_NO_CHANGE) {
    es.lec = (uint8_t) ps.LastErrorCode;
  }
  if (ps.DataLastErrorCode != FDCAN_PROTOCOL_ERROR_NONE && ps.DataLastErrorCode != FDCAN_PROTOCOL_ERROR_NO_CHANGE) {
    es.dlec = (uint8_t) ps.DataLastErrorCode;
  }
  __set_PRIMASK(primask);
}

void STM32_CAN::errCount(uint32_t code) {
  switch (code) {
  case FDCAN_PROTOCOL_ERROR_ACK:
    es.ack++;
    es.last = CAN_ERR_TX_NO_ACK;
    if (es.consecAck < 255) {
      es.consecAck++;
    }
    if (es.noAckAbort && es.consecAck >= es.noAckAbort) {
      abortPendingTx();
    }
    break;
  case FDCAN_PROTOCOL_ERROR_STUFF:
    es.stuff++;
    es.last = CAN_ERR_STUFF;
    break;
  case FDCAN_PROTOCOL_ERROR_FORM:
    es.form++;
    es.last = CAN_ERR_FORM;
    break;
  case FDCAN_PROTOCOL_ERROR_CRC:
    es.crc++;
    es.last = CAN_ERR_CRC;
    break;
  case FDCAN_PROTOCOL_ERROR_BIT0:
  case FDCAN_PROTOCOL_ERROR_BIT1:
    es.bit++;
    es.last = CAN_ERR_BIT;
    break;
  default:
    break;
  }
}

/** Interrupt: HAL_FDCAN_ErrorCallback() */
void STM32_CAN::onProtocolError(uint32_t e) {
  if (e & (HAL_FDCAN_ERROR_RAM_ACCESS | HAL_FDCAN_ERROR_RAM_WDG)) {
    es.last = CAN_ERR_RAM_ACCESS;
  }
  if (!(e & (HAL_FDCAN_ERROR_PROTOCOL_ARBT | HAL_FDCAN_ERROR_PROTOCOL_DATA))) {
    return;
  }

  FDCAN_ProtocolStatusTypeDef ps;
  errSnapshotPsr(ps);
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  const uint32_t lec = es.lec, dlec = es.dlec;
  es.lec = es.dlec = 0;
  __set_PRIMASK(primask);

  if (e & HAL_FDCAN_ERROR_PROTOCOL_ARBT) {
    errCount(lec);
  }
  if (e & HAL_FDCAN_ERROR_PROTOCOL_DATA) {
    errCount(dlec);
  }
}

/** Interrupt: HAL_FDCAN_ErrorStatusCallback() */
void STM32_CAN::onErrorStatus(uint32_t its) {
  if (its & FDCAN_IR_BO) {
    FDCAN_ProtocolStatusTypeDef ps;
    errSnapshotPsr(ps);
    if (ps.BusOff)  // the flag changes when entering and when leaving bus off
    {
      es.busOff++;
      es.last = CAN_ERR_BUS_OFF;
      /** Hardware sets INIT on bus off. Clearing it starts the recovery sequence (128 x 11 recessive bits). */
      if (es.autoRecover) {
        CLEAR_BIT(_can.handle.Instance->CCCR, FDCAN_CCCR_INIT);
      }
    }
  }
}

/** Discard everything waiting to be sent (hardware FIFO and software queue). */
void STM32_CAN::abortPendingTx(void) {
  uint32_t n = 0;
  const uint32_t free = HAL_FDCAN_GetTxFifoFreeLevel(&_can.handle);
  if (es.txCapacity > free) {
    n = es.txCapacity - free;
  }
  const uint32_t mask = (es.txCapacity >= 32) ? 0xFFFFFFFFUL : ((1UL << es.txCapacity) - 1UL);
  HAL_FDCAN_AbortTxRequest(&_can.handle, mask);
  CAN_message_t dropped;
  while (removeFromRingBuffer(txRing, dropped)) {
    n++;
  }
  es.txAborted += n;
  es.consecAck = 0;
}

CAN_stats_t STM32_CAN::getStats() {
  CAN_stats_t st = {};
  st.ackErrors = es.ack;
  st.bitErrors = es.bit;
  st.stuffErrors = es.stuff;
  st.formErrors = es.form;
  st.crcErrors = es.crc;
  st.busOffEvents = es.busOff;
  st.txAborted = es.txAborted;
  st.txQueueFull = es.txQFull;
  st.rxOverflow = es.rxOver;
  if (_canIsActive && _can.handle.Instance) {
    FDCAN_ErrorCountersTypeDef ec;
    if (HAL_FDCAN_GetErrorCounters(&_can.handle, &ec) == HAL_OK) {
      st.txErrorCount = (uint8_t) ec.TxErrorCnt;
      st.rxErrorCount = (uint8_t) ec.RxErrorCnt;
    }
    FDCAN_ProtocolStatusTypeDef ps;
    errSnapshotPsr(ps);
    st.errorPassive = ps.ErrorPassive != 0;
    st.busOff = ps.BusOff != 0;
  }
  return st;
}

void STM32_CAN::resetStats() {
  es.ack = es.bit = es.stuff = es.form = es.crc = es.busOff = es.txAborted = es.txQFull = es.rxOver = 0;
  es.consecAck = 0;
}

bool STM32_CAN::isBusOff() {
  if (!_canIsActive || !_can.handle.Instance) {
    return false;
  }
  FDCAN_ProtocolStatusTypeDef ps;
  errSnapshotPsr(ps);
  return ps.BusOff != 0;
}

/** Transceiver test. A CAN controller can't sense the transceiver directly, but it can drive its TX pin by
 *  hand (TEST register) and read back its RX pin. A working transceiver echoes what is on TX onto RX.
 *  Called while the peripheral is in init mode with configuration enabled, which is when CCCR.TEST can be set.
 *
 *  1) TX forced recessive: RX must be seen recessive at least once. A healthy bus is never dominant
 *     for long, so RX stuck low means a short (or RX held low).
 *  2) TX forced dominant for a few us: RX must go low. If it doesn't, the signal never reached the
 *     bus and back: no transceiver, no power, transceiver in standby, or broken TX/RX wire.
 *     (begin() enables the RX pull-up, so an absent transceiver reads as recessive and fails this step.) */
CAN_error_t STM32_CAN::checkTransceiver(void) {
  FDCAN_GlobalTypeDef *f = _can.handle.Instance;
  const uint32_t txRecessive = 3UL << FDCAN_TEST_TX_Pos;
  const uint32_t txDominant = 2UL << FDCAN_TEST_TX_Pos;

  SET_BIT(f->CCCR, FDCAN_CCCR_TEST);
  MODIFY_REG(f->TEST, FDCAN_TEST_TX, txRecessive);

  CAN_error_t result = CAN_ERR_NONE;
  bool sawRecessive = false;
  const uint32_t t0 = micros();
  while ((uint32_t) (micros() - t0) < 2000UL) {
    if (f->TEST & FDCAN_TEST_RX) {
      sawRecessive = true;
      break;
    }
  }

  if (!sawRecessive) {
    result = CAN_ERR_BUS_STUCK_DOMINANT;
  } else {
    bool echoed = false;
    for (uint8_t attempt = 0; attempt < 3 && !echoed; attempt++) {
      MODIFY_REG(f->TEST, FDCAN_TEST_TX, txDominant);
      delayMicroseconds(4);
      echoed = !(f->TEST & FDCAN_TEST_RX);
      MODIFY_REG(f->TEST, FDCAN_TEST_TX, txRecessive);
      delayMicroseconds(20);
    }
    if (!echoed) {
      result = CAN_ERR_NO_TRANSCEIVER;
    }
  }

  MODIFY_REG(f->TEST, FDCAN_TEST_TX, 0UL);  // TX pin back under control of the CAN core
  CLEAR_BIT(f->CCCR, FDCAN_CCCR_TEST);
  return result;
}
#endif /* defined(HAL_FDCAN_MODULE_ENABLED) */

#if defined(HAL_FDCAN_MODULE_ENABLED)
/* Time sync
-----------------------------------------------------------------------------------------------------------------------------------------------------------------
 * The server broadcasts a 1 byte sync frame (payload = sequence number). Every node's FDCAN latches its
 * timestamp counter at the start-of-frame of that same bus edge, so the server's TX timestamp and the
 * clients' RX timestamps refer to the same instant (skew well under 1 us).
 * A client's event frame carries {sync seq, ticks since that sync} in its first 3 data bytes. The client clock
 * offset cancels out, so the client never needs to know the server's time. The server turns its TX timestamp of
 * that sync into its own micros() timebase and adds the client's delta.
 * syncId is the only reserved ID. Frames are classic CAN 2.0 (sync: DLC 1, event: DLC 3..8).
 *
 * Event payload: [0]=sync seq  [1..2]=delta ticks (int16, LE)  [3..7]=up to 5 user bytes
 */
#define STM32_CAN_TS_TARGET_TICK_NS 8000UL /* aim for ~8us ticks: far below 100us, and +-262ms usable range */
#define STM32_CAN_TS_BARRIER() __asm volatile("" ::: "memory")

static inline int32_t tsTicksToUs(int32_t ticks, uint32_t tickNs) {
  int64_t ns = (int64_t) ticks * (int64_t) tickNs;
  return (int32_t) ((ns >= 0 ? ns + 500 : ns - 500) / 1000);
}

void STM32_CAN::timeSyncServer(uint16_t period_ms, uint16_t syncId) {
  if (_canIsActive) {
    return;
  }
  ts.role = TS_SERVER;
  ts.syncId = syncId & 0x7FF;
  ts.periodMs = period_ms ? period_ms : 1;
}

void STM32_CAN::timeSyncClient(uint16_t syncId) {
  if (_canIsActive) {
    return;
  }
  ts.role = TS_CLIENT;
  ts.syncId = syncId & 0x7FF;
}

/** The tick length only depends on the baudrate, so every node arrives at the same value. */
void STM32_CAN::timeSyncComputeTick(bool keepPrescaler) {
  const uint64_t baud = baudrate ? baudrate : 500000UL;
  if (!keepPrescaler || ts.prescaler == 0) {
    const uint64_t bitNs = 1000000000ULL / baud;
    uint64_t n = (STM32_CAN_TS_TARGET_TICK_NS + bitNs / 2) / (bitNs ? bitNs : 1);
    if (n < 1) {
      n = 1;
    }
    if (n > 16) {
      n = 16;
    }
    ts.prescaler = (uint8_t) n;
  }
  ts.tickNs = (uint32_t) (((uint64_t) ts.prescaler * 1000000000ULL + baud / 2) / baud);
}

void STM32_CAN::timeSyncConfigureCounters(void) {
  const bool active = (ts.role != TS_OFF);

  /** reset runtime state */
  ts.haveSync = false;
  ts.running = false;
  ts.seq = 0;
  ts.evHead = ts.evTail = 0;
  for (auto &e : ts.syncTab) {
    e.valid = false;
  }

  if (active) {
    timeSyncComputeTick(false);
  }

  /** Counter unit = prescaler x nominal bit time. Without time sync keep the HAL default of 1 bit time. */
  HAL_FDCAN_ConfigTimestampCounter(&_can.handle,
                                   active ? ((uint32_t) (ts.prescaler - 1U) << FDCAN_TSCC_TCP_Pos) : FDCAN_TIMESTAMP_PRESC_1);
  if (timestampCounterEnabled || active) {
    HAL_FDCAN_EnableTimestampCounter(&_can.handle, FDCAN_TIMESTAMP_INTERNAL);
  } else {
    HAL_FDCAN_DisableTimestampCounter(&_can.handle);
  }

  /** The timeout counter runs in the same unit as the timestamp counter. Continuous mode raises an
   *  interrupt every period, which is what drives the sync frames without any external timer. */
  if (ts.role == TS_SERVER) {
    uint64_t period = ((uint64_t) ts.periodMs * 1000000ULL) / ts.tickNs;
    if (period < 1) {
      period = 1;
    }
    if (period > 0xFFFF) {
      period = 0xFFFF;
    }
    HAL_FDCAN_ConfigTimeoutCounter(&_can.handle, FDCAN_TIMEOUT_CONTINUOUS, (uint32_t) period);
    HAL_FDCAN_EnableTimeoutCounter(&_can.handle);
  } else {
    HAL_FDCAN_DisableTimeoutCounter(&_can.handle);
  }
}

/** A client uses the highest standard filter bank to make sure it always receives the sync ID.
 *  The server needs nothing: the default filters let every frame in, and it consumes all event frames. */
void STM32_CAN::timeSyncConfigureFilter(void) {
  if (ts.role != TS_CLIENT) {
    return;
  }
  FDCAN_FilterTypeDef f = {};
  f.IdType = FDCAN_STANDARD_ID;
  f.FilterIndex = _can.handle.Init.StdFiltersNbr - 1;
  f.FilterType = FDCAN_FILTER_MASK;
  f.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  f.FilterID1 = ts.syncId;
  f.FilterID2 = 0x7FFUL;
  HAL_FDCAN_ConfigFilter(&_can.handle, &f);
}

bool STM32_CAN::timeSyncReservedBank(uint8_t bank_num, IDE std_ext) {
  return ts.role == TS_CLIENT && std_ext == STD && bank_num == (_can.handle.Init.StdFiltersNbr - 1);
}

uint16_t STM32_CAN::timestampNow() {
  if (!_can.handle.Instance) {
    return 0;
  }
  return HAL_FDCAN_GetTimestampCounter(&_can.handle);
}

bool STM32_CAN::timeSyncValid() {
  if (ts.role == TS_SERVER) {
    return ts.running;
  }
  if (ts.role != TS_CLIENT || !ts.haveSync) {
    return false;
  }
  return (uint16_t) (timestampNow() - ts.lastRxTs) < 0x8000U;
}

bool STM32_CAN::markEvent(uint32_t id, const uint8_t *data, uint8_t len, bool fd) {
  return markEventAt(timestampNow(), id, data, len, fd);
}

bool STM32_CAN::markEventAt(uint16_t timestamp, uint32_t id, const uint8_t *data, uint8_t len, bool fd) {
  if (ts.role != TS_CLIENT || !_can.handle.Instance) {
    return false;
  }
  if (fd && _can.handle.Init.FrameFormat == FRAME_FORMAT::CLASSIC) {
    return false;  // cannot send FD frames if peripheral was initialized in CLASSIC mode
  }
  const uint8_t maxLen = fd ? 61 : 5;
  if (len > maxLen) {
    return false;
  }
  const bool extended = id > 0x7FF;
  if (!extended && id == ts.syncId) {
    return false;  // the sync ID is reserved
  }
  if (len && !data) {
    return false;
  }

  /** snapshot of the latest sync, taken atomically against the Rx interrupt */
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  const bool have = ts.haveSync;
  const uint8_t seq = ts.lastSeq;
  const uint16_t rxTs = ts.lastRxTs;
  __set_PRIMASK(primask);

  int16_t delta;
  if (!have || (uint16_t) (timestampNow() - rxTs) >= 0x8000U) {
    ts.haveSync = false;
    delta = INT16_MIN;  // -32768 (0x8000) sentinel when unsynced
  } else {
    delta = (int16_t) (uint16_t) (timestamp - rxTs);
  }

  CAN_message_t m;
  m.id = id;
  m.len = 3 + len;
  m.flags.extended = extended;
  m.flags.remote = false;
  m.flags.fd_frame = fd;
  m.flags.fd_rateswitch = fd && (_can.handle.Init.FrameFormat == FRAME_FORMAT::FD_BRS);
  m.buf[0] = seq;
  m.buf[1] = (uint8_t) ((uint16_t) delta & 0xFF);
  m.buf[2] = (uint8_t) ((uint16_t) delta >> 8);
  for (uint8_t i = 0; i < len; i++) {
    m.buf[3 + i] = data[i];
  }
  return write(m);
}

bool STM32_CAN::markUnsyncedEvent(uint32_t id, const uint8_t *data, uint8_t len, bool fd) {
  if (!_can.handle.Instance) {
    return false;
  }
  if (fd && _can.handle.Init.FrameFormat == FRAME_FORMAT::CLASSIC) {
    return false;  // cannot send FD frames if peripheral was initialized in CLASSIC mode
  }
  const uint8_t maxLen = fd ? 61 : 5;
  if (len > maxLen) {
    return false;
  }
  const bool extended = id > 0x7FF;
  if (!extended && ts.role != TS_OFF && id == ts.syncId) {
    return false;  // the sync ID is reserved when time sync is active
  }
  if (len && !data) {
    return false;
  }

  const int16_t delta = INT16_MIN;  // -32768 (0x8000) unsynced sentinel

  CAN_message_t m;
  m.id = id;
  m.len = 3 + len;
  m.flags.extended = extended;
  m.flags.remote = false;
  m.flags.fd_frame = fd;
  m.flags.fd_rateswitch = fd && (_can.handle.Init.FrameFormat == FRAME_FORMAT::FD_BRS);
  m.buf[0] = 0;  // unused seq
  m.buf[1] = (uint8_t) ((uint16_t) delta & 0xFF);
  m.buf[2] = (uint8_t) ((uint16_t) delta >> 8);
  for (uint8_t i = 0; i < len; i++) {
    m.buf[3 + i] = data[i];
  }
  return write(m);
}

bool STM32_CAN::getTimeSyncEvent(TimeSyncEvent &ev) {
  if (ts.evHead == ts.evTail) {
    return false;
  }
  STM32_CAN_TS_BARRIER();
  ev = ts.evRing[ts.evTail & 15];
  STM32_CAN_TS_BARRIER();
  ts.evTail = (uint8_t) (ts.evTail + 1);
  return true;
}

/** Server tick (timeout interrupt): send the next sync frame. */
void STM32_CAN::timeSyncOnTick(void) {
  if (ts.role != TS_SERVER || !_can.handle.Instance) {
    return;
  }
  /** if the bus is blocked (nobody ACKs, FIFO full) don't pile up stale syncs */
  if (HAL_FDCAN_GetTxFifoFreeLevel(&_can.handle) == 0) {
    return;
  }

  CAN_message_t m;
  m.id = ts.syncId;
  m.len = 1;
  m.flags.extended = false;
  m.flags.remote = false;
  m.flags.fd_frame = false;
  m.flags.fd_rateswitch = false;
  m.flags.tx_event = true;  // we want the hardware TX timestamp of this frame
  m.marker = ts.seq;
  m.buf[0] = ts.seq;
  if (write(m)) {
    ts.seq++;
  }
}

/** Server: a sync frame has gone out. Convert its hardware SOF timestamp to micros(). */
void STM32_CAN::timeSyncOnTxEvents(void) {
  FDCAN_TxEventFifoTypeDef ev;
  while (HAL_FDCAN_GetTxEvent(&_can.handle, &ev) == HAL_OK) {
    if (ts.role != TS_SERVER || ev.IdType != FDCAN_STANDARD_ID || ev.Identifier != ts.syncId) {
      continue;
    }

    /** Sample both clocks back to back, AFTER fetching the event so it can't be newer than the sample.
     *  How late we are in the interrupt doesn't matter: only the age in ticks does. */
    const uint16_t nowTs = HAL_FDCAN_GetTimestampCounter(&_can.handle);
    const uint32_t nowUs = micros();
    const uint16_t age = (uint16_t) (nowTs - (uint16_t) ev.TxTimestamp);
    const uint32_t sofUs = nowUs - (uint32_t) tsTicksToUs(age, ts.tickNs);

    const uint8_t seq = (uint8_t) ev.MessageMarker;
    auto &slot = ts.syncTab[seq & 15];
    slot.valid = false;
    STM32_CAN_TS_BARRIER();
    slot.seq = seq;
    slot.us = sofUs;
    STM32_CAN_TS_BARRIER();
    slot.valid = true;
  }
}

/** Called from the Rx interrupt for every received frame. Returns true if the frame was a time sync frame
 *  (it is then not forwarded to the user's read() queue). */
bool STM32_CAN::timeSyncOnRx(const CAN_message_t &msg) {
  if (ts.role == TS_OFF || msg.flags.remote) {
    return false;
  }
  const bool isSync = !msg.flags.extended && msg.id == ts.syncId;

  if (ts.role == TS_CLIENT) {
    if (!isSync || msg.len != 1) {
      return false;
    }
    ts.lastSeq = msg.buf[0];
    ts.lastRxTs = msg.timestamp;  // hardware timestamp of the sync's start-of-frame
    STM32_CAN_TS_BARRIER();
    ts.haveSync = true;
    return true;
  }

  /** server: every frame except the sync ID, with room for the 3 sync bytes, is an event.
   *  (A frame shorter than that can't carry the sync info and is left for read().) */
  if (isSync || msg.len < 3) {
    return false;
  }

  const uint8_t seq = msg.buf[0];
  const auto &slot = ts.syncTab[seq & 15];
  if (!slot.valid || slot.seq != seq || (uint8_t) (ts.evHead - ts.evTail) >= 16) {
    ts.dropped++;
    return true;
  }

  const int16_t delta = (int16_t) ((uint16_t) msg.buf[1] | ((uint16_t) msg.buf[2] << 8));
  TimeSyncEvent &ev = ts.evRing[ts.evHead & 15];
  ev.id = msg.id;
  ev.extended = msg.flags.extended;
  ev.synced = (delta != INT16_MIN);
  ev.len = (msg.len - 3 > sizeof(ev.data)) ? sizeof(ev.data) : (msg.len - 3);
  for (uint8_t i = 0; i < ev.len; i++) {
    ev.data[i] = msg.buf[3 + i];
  }
  ev.time_us = ev.synced ? (slot.us + (uint32_t) tsTicksToUs(delta, ts.tickNs)) : 0;
  STM32_CAN_TS_BARRIER();
  ts.evHead = (uint8_t) (ts.evHead + 1);
  return true;
}
#endif /* defined(HAL_FDCAN_MODULE_ENABLED) */

/* Interrupt functions
-----------------------------------------------------------------------------------------------------------------------------------------------------------------
*/
#if defined(HAL_CAN_MODULE_ENABLED)
// There is 3 TX mailboxes. Each one has own transmit complete callback function, that we use to pull next message from TX ringbuffer to be sent out in TX mailbox.
extern "C" void HAL_CAN_TxMailbox0CompleteCallback(CAN_HandleTypeDef *CanHandle) {
  stm32_can_t *canObj = get_can_obj(CanHandle);
  STM32_CAN *_can = (STM32_CAN *) canObj->__this;
  CAN_message_t txmsg;

  if (_can->removeFromRingBuffer(_can->txRing, txmsg)) {
    _can->write(txmsg, true);
  }
}

extern "C" void HAL_CAN_TxMailbox1CompleteCallback(CAN_HandleTypeDef *CanHandle) {
  stm32_can_t *canObj = get_can_obj(CanHandle);
  STM32_CAN *_can = (STM32_CAN *) canObj->__this;
  CAN_message_t txmsg;

  if (_can->removeFromRingBuffer(_can->txRing, txmsg)) {
    _can->write(txmsg, true);
  }
}

extern "C" void HAL_CAN_TxMailbox2CompleteCallback(CAN_HandleTypeDef *CanHandle) {
  stm32_can_t *canObj = get_can_obj(CanHandle);
  STM32_CAN *_can = (STM32_CAN *) canObj->__this;
  CAN_message_t txmsg;

  if (_can->removeFromRingBuffer(_can->txRing, txmsg)) {
    _can->write(txmsg, true);
  }
}

// This is called by RX0_IRQHandler when there is message at RX FIFO0 buffer
#if defined(STM32_CAN1_TX_RX0_BLOCKED_BY_USB) && defined(STM32_CAN_USB_WORKAROUND_POLLING)
extern "C" void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *CanHandle)
#else
extern "C" void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *CanHandle)
#endif
{
  stm32_can_t *canObj = get_can_obj(CanHandle);
  STM32_CAN *_can = (STM32_CAN *) canObj->__this;
  CAN_message_t rxmsg;
  CAN_RxHeaderTypeDef RxHeader;
//bool state = Disable_Interrupts();

// move the message from RX FIFO0 to RX ringbuffer
#if defined(STM32_CAN1_TX_RX0_BLOCKED_BY_USB) && defined(STM32_CAN_USB_WORKAROUND_POLLING)
  const uint32_t fifo = CAN_RX_FIFO1;
#else
  const uint32_t fifo = CAN_RX_FIFO0;
#endif
  do {
    if (HAL_CAN_GetRxMessage(CanHandle, fifo, &RxHeader, rxmsg.buf) == HAL_OK) {
      if (RxHeader.IDE == CAN_ID_STD) {
        rxmsg.id = RxHeader.StdId;
        rxmsg.flags.extended = 0;
      } else {
        rxmsg.id = RxHeader.ExtId;
        rxmsg.flags.extended = 1;
      }

      rxmsg.flags.remote = RxHeader.RTR;
      rxmsg.mb = RxHeader.FilterMatchIndex;
      rxmsg.timestamp = RxHeader.Timestamp;
      rxmsg.len = RxHeader.DLC;

      rxmsg.bus = canObj->bus;
      _can->addToRingBuffer(_can->rxRing, rxmsg);
    }
  } while (HAL_CAN_GetRxFifoFillLevel(CanHandle, fifo));
  //Enable_Interrupts(state);
}

#elif defined(HAL_FDCAN_MODULE_ENABLED)

/** Move messages from the software TX ring into the hardware TX FIFO. */
static void fdcanDrainTxRing(FDCAN_HandleTypeDef *FDCanHandle) {
  stm32_can_t *canObj = get_can_obj(FDCanHandle);
  STM32_CAN *_can = (STM32_CAN *) canObj->__this;

  CAN_message_t txmsg;
  uint32_t free = HAL_FDCAN_GetTxFifoFreeLevel(FDCanHandle);
  while (free-- && _can->removeFromRingBuffer(_can->txRing, txmsg)) {
    _can->write(txmsg, true);
  }
}

void HAL_FDCAN_TxBufferCompleteCallback(FDCAN_HandleTypeDef *FDCanHandle, uint32_t BufferIndexes) {
  (void) BufferIndexes;
  fdcanDrainTxRing(FDCanHandle);
}

/** NOTE: begin() enables FDCAN_IT_TX_FIFO_EMPTY, and the HAL reports that one through this callback,
 *  not through TxBufferComplete. Without this the software TX ring would never be drained. */
void HAL_FDCAN_TxFifoEmptyCallback(FDCAN_HandleTypeDef *FDCanHandle) {
  /** everything queued has gone out (or was aborted): the bus is not silent */
  ((STM32_CAN *) get_can_obj(FDCanHandle)->__this)->errBusAlive();
  fdcanDrainTxRing(FDCanHandle);
}

/** Protocol errors (bit, stuff, form, CRC, ACK). NOTE: the HAL never clears its ErrorCode, so without
 *  clearing it here this callback would be called again on every later interrupt. */
void HAL_FDCAN_ErrorCallback(FDCAN_HandleTypeDef *FDCanHandle) {
  const uint32_t errors = FDCanHandle->ErrorCode;
  FDCanHandle->ErrorCode = HAL_FDCAN_ERROR_NONE;
  ((STM32_CAN *) get_can_obj(FDCanHandle)->__this)->onProtocolError(errors);
}

/** Error warning, error passive, bus off */
void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *FDCanHandle, uint32_t ErrorStatusITs) {
  ((STM32_CAN *) get_can_obj(FDCanHandle)->__this)->onErrorStatus(ErrorStatusITs);
}

void HAL_FDCAN_TxEventFifoCallback(FDCAN_HandleTypeDef *FDCanHandle, uint32_t TxEventFifoITs) {
  stm32_can_t *canObj = get_can_obj(FDCanHandle);
  STM32_CAN *_can = (STM32_CAN *) canObj->__this;
  if (TxEventFifoITs & FDCAN_IT_TX_EVT_FIFO_NEW_DATA) {
    _can->timeSyncOnTxEvents();
  }
}

void HAL_FDCAN_TimeoutOccurredCallback(FDCAN_HandleTypeDef *FDCanHandle) {
  stm32_can_t *canObj = get_can_obj(FDCanHandle);
  STM32_CAN *_can = (STM32_CAN *) canObj->__this;
  _can->timeSyncOnTick();
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *FDCanHandle, uint32_t RxFifo0ITs) {
  CAN_message_t rxmsg;
  FDCAN_RxHeaderTypeDef RxHeader;
  stm32_can_t *canObj = get_can_obj(FDCanHandle);
  STM32_CAN *_can = (STM32_CAN *) canObj->__this;
  rxmsg.bus = canObj->bus;

  if (RxFifo0ITs & FDCAN_IR_RF0L)  //Message lost, FIFO was full
  {
    _can->errRxFifoLost();
  }

  if (RxFifo0ITs & FDCAN_IR_RF0N)  //New message
  {
    _can->errBusAlive();  // somebody else is on the bus, so our frames get acknowledged

    do {
      if (HAL_FDCAN_GetRxMessage(FDCanHandle, FDCAN_RX_FIFO0, &RxHeader, rxmsg.buf) == HAL_OK) {
        if (RxHeader.IdType == FDCAN_STANDARD_ID) {
          rxmsg.id = RxHeader.Identifier;
          rxmsg.flags.extended = 0;
        } else {
          rxmsg.id = RxHeader.Identifier;
          rxmsg.flags.extended = 1;
        }

        rxmsg.flags.remote = RxHeader.RxFrameType == FDCAN_REMOTE_FRAME;
        rxmsg.flags.fd_rateswitch = RxHeader.BitRateSwitch == FDCAN_BRS_ON;
        rxmsg.flags.fd_frame = RxHeader.FDFormat == FDCAN_FD_CAN;
        rxmsg.mb = RxHeader.FilterIndex;
        rxmsg.timestamp = RxHeader.RxTimestamp;
        /** NOTE: DataLength contains DLC code not length in bytes */
        rxmsg.len = DLCtoLength[RxHeader.DataLength];

        /** time sync frames are consumed here, they never show up in read() */
        if (!_can->timeSyncOnRx(rxmsg)) {
          if (!_can->addToRingBuffer(_can->rxRing, rxmsg)) {
            _can->errRxFifoLost();  // read() queue overflowed
          }
        }
      }
    } while (HAL_FDCAN_GetRxFifoFillLevel(FDCanHandle, FDCAN_RX_FIFO0));
  }
}

#endif /* defined(HAL_FDCAN_MODULE_ENABLED) */

#if defined(HAL_CAN_MODULE_ENABLED)

#ifdef CAN1_IRQHandler_AIO
extern "C" void CAN1_IRQHandler_AIO(void) {
  if (canObj[CAN1_INDEX]) {
    HAL_CAN_IRQHandler(&canObj[CAN1_INDEX]->handle);
  }
#if defined(HAL_CEC_MODULE_ENABLED) && defined(STM32_CAN1_SHARED_WITH_CEC)
  if (phcec) {
    HAL_CEC_IRQHandler(phcec);
  }
#endif
}

#else

// RX IRQ handlers
#if defined(STM32_CAN1_TX_RX0_BLOCKED_BY_USB) && defined(STM32_CAN_USB_WORKAROUND_POLLING)
/** If USB blocks TX and RX0 IRQs, will use RX1 by default*/
extern "C" void CAN1_RX1_IRQHandler(void)
#else
extern "C" void CAN1_RX0_IRQHandler(void)
#endif
{
  if (canObj[CAN1_INDEX]) {
    HAL_CAN_IRQHandler(&canObj[CAN1_INDEX]->handle);
  }
}

#ifdef CAN2
extern "C" void CAN2_RX0_IRQHandler(void) {
  if (canObj[CAN2_INDEX]) {
    HAL_CAN_IRQHandler(&canObj[CAN2_INDEX]->handle);
  }
}
#endif
#ifdef CAN3
extern "C" void CAN3_RX0_IRQHandler(void) {
  if (canObj[CAN3_INDEX]) {
    HAL_CAN_IRQHandler(&canObj[CAN3_INDEX]->handle);
  }
}
#endif

// TX IRQ handlers
#if defined(STM32_CAN1_TX_RX0_BLOCKED_BY_USB) && defined(STM32_CAN_USB_WORKAROUND_POLLING)
/** If USB blocks TX and RX0 IRQs, need to poll for Tx events*/
extern "C" void STM32_CAN_Poll_IRQ_Handler(void)
#else
extern "C" void CAN1_TX_IRQHandler(void)
#endif
{
  if (canObj[CAN1_INDEX]) {
    HAL_CAN_IRQHandler(&canObj[CAN1_INDEX]->handle);
  }
}

#ifdef CAN2
extern "C" void CAN2_TX_IRQHandler(void) {
  if (canObj[CAN2_INDEX]) {
    HAL_CAN_IRQHandler(&canObj[CAN2_INDEX]->handle);
  }
}
#endif
#ifdef CAN3
extern "C" void CAN3_TX_IRQHandler(void) {
  if (canObj[CAN3_INDEX]) {
    HAL_CAN_IRQHandler(&canObj[CAN3_INDEX]->handle);
  }
}
#endif

#endif /* CAN1_IRQHandler_AIO */

#elif defined(HAL_FDCAN_MODULE_ENABLED)

#if defined(STM32G0xx)
/** NOTE: no irq handlers defined here. They are defined already in
     * HardwareTimer.cpp of STM32 Arduino core
     * since they are shared with 2 Timer peripherals.
     * Those already take care of calling the HAL handlers.
     */

#else /* defined(STM32G0xx) */

extern "C" void FDCAN1_IT0_IRQHandler(void) {
  if (canObj[CAN1_INDEX]) {
    HAL_FDCAN_IRQHandler(&canObj[CAN1_INDEX]->handle);
  }
}

extern "C" void FDCAN1_IT1_IRQHandler(void) {
  if (canObj[CAN1_INDEX]) {
    HAL_FDCAN_IRQHandler(&canObj[CAN1_INDEX]->handle);
  }
}
#ifdef FDCAN2
extern "C" void FDCAN2_IT0_IRQHandler(void) {
  if (canObj[CAN2_INDEX]) {
    HAL_FDCAN_IRQHandler(&canObj[CAN2_INDEX]->handle);
  }
}

extern "C" void FDCAN2_IT1_IRQHandler(void) {
  if (canObj[CAN2_INDEX]) {
    HAL_FDCAN_IRQHandler(&canObj[CAN2_INDEX]->handle);
  }
}
#endif
#ifdef FDCAN3
extern "C" void FDCAN3_IT0_IRQHandler(void) {
  if (canObj[CAN3_INDEX]) {
    HAL_FDCAN_IRQHandler(&canObj[CAN3_INDEX]->handle);
  }
}

extern "C" void FDCAN3_IT1_IRQHandler(void) {
  if (canObj[CAN3_INDEX]) {
    HAL_FDCAN_IRQHandler(&canObj[CAN3_INDEX]->handle);
  }
}
#endif

#endif /* else defined(STM32G0xx) */

#endif /* defined(HAL_FDCAN_MODULE_ENABLED) */
