// =============================================================================
//  can_bus.h  --  tiny non-blocking CAN wrapper for STM32 Nucleo-32 boards
// =============================================================================
//  Supported (STM32duino core, HAL):
//    * bxCAN  : Nucleo-F303K8, Nucleo-L432KC, Nucleo-F042K6, ... (CAN on PA11/PA12)
//    * FDCAN  : Nucleo-G431KB (FDCAN1 on PA11/PA12, used in classic CAN mode)
//
//  Wiring: PA11 = CAN_RX (Nucleo-32 pin D10), PA12 = CAN_TX (pin D2)
//          -> 3.3 V CAN transceiver (e.g. SN65HVD230 / TJA1051T/3) -> CANH/CANL.
//          The Nucleo has NO on-board transceiver. Terminate the bus with
//          120 ohm at both ends.
//
//  Neither can_send() nor can_receive() ever blocks. If nobody ACKs our frames
//  (no motor powered), pending TX mailboxes are aborted instead of hanging.
// =============================================================================
#pragma once
#include <stdint.h>
#include "robstride_protocol.h"   // for CanFrame

bool        can_begin(uint32_t bitrate);   // returns false on init failure
bool        can_send(const CanFrame& f);   // false = dropped (TX full / error)
bool        can_receive(CanFrame& f);      // false = nothing pending
void        can_service();                 // call often: bus-off recovery etc.
const char* can_last_error();
uint32_t    can_tx_dropped();              // count of frames we had to drop/abort
