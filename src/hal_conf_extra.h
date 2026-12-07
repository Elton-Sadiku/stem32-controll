// Picked up automatically by the STM32duino core (sketch folder / include path).
// The CAN HAL modules are not enabled by default in STM32duino.
#pragma once
#if defined(STM32G4xx) || defined(STM32H7xx) || defined(STM32U5xx)
  #ifndef HAL_FDCAN_MODULE_ENABLED
  #define HAL_FDCAN_MODULE_ENABLED
  #endif
#else
  #ifndef HAL_CAN_MODULE_ENABLED
  #define HAL_CAN_MODULE_ENABLED
  #endif
#endif
