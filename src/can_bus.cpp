// =============================================================================
//  can_bus.cpp  --  bxCAN / FDCAN implementation (STM32duino + HAL)
// =============================================================================
#include <Arduino.h>
#include "can_bus.h"

static const char* g_err = "none";
static uint32_t    g_tx_dropped = 0;

const char* can_last_error() { return g_err; }
uint32_t    can_tx_dropped() { return g_tx_dropped; }

// Pick prescaler / segment lengths for 'bitrate' from the peripheral clock,
// aiming for ~87.5 % sample point (CANopen / RobStride friendly).
static bool find_timing(uint32_t clk, uint32_t bitrate,
                        uint32_t presc_max, uint32_t bs1_max, uint32_t bs2_max,
                        uint32_t& presc, uint32_t& bs1, uint32_t& bs2) {
  for (uint32_t tq = 25; tq >= 8; --tq) {
    if (clk % (bitrate * tq)) continue;
    uint32_t p = clk / (bitrate * tq);
    if (p < 1 || p > presc_max) continue;
    uint32_t b2 = (tq * 125 + 500) / 1000;  // ~12.5 % of the bit after the sample point
    if (b2 < 1) b2 = 1;
    uint32_t b1 = tq - 1 - b2;
    if (b1 < 1 || b1 > bs1_max || b2 > bs2_max) continue;
    presc = p; bs1 = b1; bs2 = b2;
    return true;
  }
  return false;
}

// ============================================================================
#if defined(FDCAN1)   // ------------------------------------------ FDCAN (G4)
// ============================================================================
#if !defined(HAL_FDCAN_MODULE_ENABLED)
#error "Define HAL_FDCAN_MODULE_ENABLED (see hal_conf_extra.h / platformio.ini)"
#endif

static FDCAN_HandleTypeDef hfdcan;

static const uint32_t kDlc[9] = {
  FDCAN_DLC_BYTES_0, FDCAN_DLC_BYTES_1, FDCAN_DLC_BYTES_2, FDCAN_DLC_BYTES_3,
  FDCAN_DLC_BYTES_4, FDCAN_DLC_BYTES_5, FDCAN_DLC_BYTES_6, FDCAN_DLC_BYTES_7,
  FDCAN_DLC_BYTES_8 };

bool can_begin(uint32_t bitrate) {
  __HAL_RCC_FDCAN_CONFIG(RCC_FDCANCLKSOURCE_PCLK1);  // known clock source
  __HAL_RCC_FDCAN_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  GPIO_InitTypeDef g = {};
  g.Pin = GPIO_PIN_11 | GPIO_PIN_12;
  g.Mode = GPIO_MODE_AF_PP;
  g.Pull = GPIO_NOPULL;
  g.Speed = GPIO_SPEED_FREQ_HIGH;
  g.Alternate = GPIO_AF9_FDCAN1;
  HAL_GPIO_Init(GPIOA, &g);

  uint32_t presc, bs1, bs2;
  if (!find_timing(HAL_RCC_GetPCLK1Freq(), bitrate, 512, 256, 128, presc, bs1, bs2)) {
    g_err = "no bit timing for this clock"; return false;
  }

  hfdcan.Instance = FDCAN1;
  hfdcan.Init.ClockDivider = FDCAN_CLOCK_DIV1;
  hfdcan.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
  hfdcan.Init.Mode = FDCAN_MODE_NORMAL;
  hfdcan.Init.AutoRetransmission = ENABLE;
  hfdcan.Init.TransmitPause = DISABLE;
  hfdcan.Init.ProtocolException = DISABLE;
  hfdcan.Init.NominalPrescaler = presc;
  hfdcan.Init.NominalSyncJumpWidth = bs2;
  hfdcan.Init.NominalTimeSeg1 = bs1;
  hfdcan.Init.NominalTimeSeg2 = bs2;
  hfdcan.Init.DataPrescaler = 1;
  hfdcan.Init.DataSyncJumpWidth = 1;
  hfdcan.Init.DataTimeSeg1 = 1;
  hfdcan.Init.DataTimeSeg2 = 1;
  hfdcan.Init.StdFiltersNbr = 0;
  hfdcan.Init.ExtFiltersNbr = 0;
  hfdcan.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
  if (HAL_FDCAN_Init(&hfdcan) != HAL_OK) { g_err = "HAL_FDCAN_Init"; return false; }

  // Accept every frame (std + ext) into RX FIFO0, reject remote frames.
  if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_ACCEPT_IN_RX_FIFO0,
                                   FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK) {
    g_err = "HAL_FDCAN_ConfigGlobalFilter"; return false;
  }
  if (HAL_FDCAN_Start(&hfdcan) != HAL_OK) { g_err = "HAL_FDCAN_Start"; return false; }
  return true;
}

bool can_send(const CanFrame& f) {
  uint32_t t0 = HAL_GetTick();
  while (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan) == 0 && HAL_GetTick() - t0 < 2) {}
  if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan) == 0) {
    // Nobody is ACKing (motor off / not wired): abort instead of hanging.
    HAL_FDCAN_AbortTxRequest(&hfdcan, FDCAN_TX_BUFFER0 | FDCAN_TX_BUFFER1 | FDCAN_TX_BUFFER2);
    ++g_tx_dropped;
    return false;
  }
  FDCAN_TxHeaderTypeDef h = {};
  h.Identifier = f.id;
  h.IdType = f.extended ? FDCAN_EXTENDED_ID : FDCAN_STANDARD_ID;
  h.TxFrameType = FDCAN_DATA_FRAME;
  h.DataLength = kDlc[f.len > 8 ? 8 : f.len];
  h.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  h.BitRateSwitch = FDCAN_BRS_OFF;
  h.FDFormat = FDCAN_CLASSIC_CAN;
  h.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
  h.MessageMarker = 0;
  if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan, &h, (uint8_t*)f.data) != HAL_OK) {
    ++g_tx_dropped; return false;
  }
  return true;
}

bool can_receive(CanFrame& f) {
  if (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan, FDCAN_RX_FIFO0) == 0) return false;
  FDCAN_RxHeaderTypeDef h;
  if (HAL_FDCAN_GetRxMessage(&hfdcan, FDCAN_RX_FIFO0, &h, f.data) != HAL_OK) return false;
  uint32_t dlc = h.DataLength;
  if (dlc > 0xF) dlc >>= 16;          // older HAL versions store DLC << 16
  f.len = dlc > 8 ? 8 : (uint8_t)dlc;
  f.extended = (h.IdType == FDCAN_EXTENDED_ID);
  f.id = h.Identifier;
  return true;
}

void can_service() {
  // After bus-off the FDCAN sets CCCR.INIT; clearing it restarts recovery.
  if (hfdcan.Instance->PSR & FDCAN_PSR_BO) {
    CLEAR_BIT(hfdcan.Instance->CCCR, FDCAN_CCCR_INIT);
  }
}

// ============================================================================
#elif defined(CAN) || defined(CAN1)   // --------------------------- bxCAN
// ============================================================================
#if !defined(HAL_CAN_MODULE_ENABLED)
#error "Define HAL_CAN_MODULE_ENABLED (see hal_conf_extra.h / platformio.ini)"
#endif

#if defined(CAN1)
#define RS_CAN_INSTANCE CAN1
#else
#define RS_CAN_INSTANCE CAN
#endif

#if defined(GPIO_AF9_CAN1)
#define RS_CAN_AF GPIO_AF9_CAN1
#elif defined(GPIO_AF9_CAN)
#define RS_CAN_AF GPIO_AF9_CAN
#elif defined(GPIO_AF4_CAN)
#define RS_CAN_AF GPIO_AF4_CAN       // STM32F0
#else
#error "Unknown CAN alternate function for PA11/PA12 on this MCU"
#endif

static CAN_HandleTypeDef hcan;

bool can_begin(uint32_t bitrate) {
#if defined(__HAL_RCC_CAN1_CLK_ENABLE)
  __HAL_RCC_CAN1_CLK_ENABLE();
#else
  __HAL_RCC_CAN_CLK_ENABLE();
#endif
  __HAL_RCC_GPIOA_CLK_ENABLE();

  GPIO_InitTypeDef g = {};
  g.Pin = GPIO_PIN_11 | GPIO_PIN_12;
  g.Mode = GPIO_MODE_AF_PP;
  g.Pull = GPIO_NOPULL;
  g.Speed = GPIO_SPEED_FREQ_HIGH;
  g.Alternate = RS_CAN_AF;
  HAL_GPIO_Init(GPIOA, &g);

  uint32_t presc, bs1, bs2;
  if (!find_timing(HAL_RCC_GetPCLK1Freq(), bitrate, 1024, 16, 8, presc, bs1, bs2)) {
    g_err = "no bit timing for this clock"; return false;
  }

  hcan.Instance = RS_CAN_INSTANCE;
  hcan.Init.Prescaler = presc;
  hcan.Init.Mode = CAN_MODE_NORMAL;
  hcan.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan.Init.TimeSeg1 = (bs1 - 1) << CAN_BTR_TS1_Pos;
  hcan.Init.TimeSeg2 = (bs2 - 1) << CAN_BTR_TS2_Pos;
  hcan.Init.TimeTriggeredMode = DISABLE;
  hcan.Init.AutoBusOff = ENABLE;          // automatic bus-off recovery
  hcan.Init.AutoWakeUp = DISABLE;
  hcan.Init.AutoRetransmission = ENABLE;
  hcan.Init.ReceiveFifoLocked = DISABLE;  // overwrite oldest if we fall behind
  hcan.Init.TransmitFifoPriority = ENABLE; // send in request order
  if (HAL_CAN_Init(&hcan) != HAL_OK) { g_err = "HAL_CAN_Init"; return false; }

  // Accept everything into FIFO0.
  CAN_FilterTypeDef flt = {};
  flt.FilterBank = 0;
  flt.FilterMode = CAN_FILTERMODE_IDMASK;
  flt.FilterScale = CAN_FILTERSCALE_32BIT;
  flt.FilterIdHigh = 0; flt.FilterIdLow = 0;
  flt.FilterMaskIdHigh = 0; flt.FilterMaskIdLow = 0;
  flt.FilterFIFOAssignment = CAN_RX_FIFO0;
  flt.FilterActivation = ENABLE;
  flt.SlaveStartFilterBank = 14;
  if (HAL_CAN_ConfigFilter(&hcan, &flt) != HAL_OK) { g_err = "HAL_CAN_ConfigFilter"; return false; }

  if (HAL_CAN_Start(&hcan) != HAL_OK) { g_err = "HAL_CAN_Start"; return false; }
  return true;
}

bool can_send(const CanFrame& f) {
  // Bursts (e.g. enable = 4 frames) can briefly fill the 3 mailboxes. On a
  // healthy 1 Mbit/s bus a frame leaves in ~0.13 ms, so wait up to 2 ms for a
  // free mailbox before deciding the bus is dead.
  uint32_t t0 = HAL_GetTick();
  while (HAL_CAN_GetTxMailboxesFreeLevel(&hcan) == 0 && HAL_GetTick() - t0 < 2) {}
  if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan) == 0) {
    // All 3 mailboxes still stuck = nobody ACKs (motor off / not wired).
    // Abort them so the next call can go out; never block for long.
    HAL_CAN_AbortTxRequest(&hcan, CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);
    ++g_tx_dropped;
    return false;
  }
  CAN_TxHeaderTypeDef h = {};
  if (f.extended) { h.ExtId = f.id; h.IDE = CAN_ID_EXT; }
  else            { h.StdId = f.id; h.IDE = CAN_ID_STD; }
  h.RTR = CAN_RTR_DATA;
  h.DLC = f.len > 8 ? 8 : f.len;
  h.TransmitGlobalTime = DISABLE;
  uint32_t mailbox;
  if (HAL_CAN_AddTxMessage(&hcan, &h, (uint8_t*)f.data, &mailbox) != HAL_OK) {
    ++g_tx_dropped; return false;
  }
  return true;
}

bool can_receive(CanFrame& f) {
  if (HAL_CAN_GetRxFifoFillLevel(&hcan, CAN_RX_FIFO0) == 0) return false;
  CAN_RxHeaderTypeDef h;
  if (HAL_CAN_GetRxMessage(&hcan, CAN_RX_FIFO0, &h, f.data) != HAL_OK) return false;
  f.extended = (h.IDE == CAN_ID_EXT);
  f.id = f.extended ? h.ExtId : h.StdId;
  f.len = h.DLC > 8 ? 8 : (uint8_t)h.DLC;
  return true;
}

void can_service() { /* AutoBusOff handles recovery on bxCAN */ }

#else
#error "This MCU has no CAN peripheral. Use a Nucleo-F303K8 / L432KC / G431KB."
#endif
