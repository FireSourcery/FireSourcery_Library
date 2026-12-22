#pragma once

/*
    Host test double for the Pin HAL. Shaped like the KE0x GPIO port: a test sets PDIR to drive an input,
    and reads PDOR for an output. One HAL_Pin_T is one port; pinId is the pin's mask.
*/
#include <stdint.h>
#include <stdbool.h>

typedef struct HAL_Pin
{
    uint32_t PDOR;  /* output data */
    uint32_t PDIR;  /* input data, set by the test */
    uint32_t PDDR;  /* direction, 1 is output */
}
HAL_Pin_T;

static inline void HAL_Pin_WriteOutputOn(HAL_Pin_T * p_hal, uint32_t pinId) { p_hal->PDOR |= pinId; }
static inline void HAL_Pin_WriteOutputOff(HAL_Pin_T * p_hal, uint32_t pinId) { p_hal->PDOR &= ~pinId; }
static inline void HAL_Pin_WriteOutput(HAL_Pin_T * p_hal, uint32_t pinId, bool isOn) { isOn ? HAL_Pin_WriteOutputOn(p_hal, pinId) : HAL_Pin_WriteOutputOff(p_hal, pinId); }
static inline void HAL_Pin_WriteModuleOutput(HAL_Pin_T * p_hal, uint32_t pinId, uint32_t pinsOn) { p_hal->PDOR = (p_hal->PDOR & ~pinId) | (pinsOn & pinId); }
static inline void HAL_Pin_ToggleOutput(HAL_Pin_T * p_hal, uint32_t pinId) { p_hal->PDOR ^= pinId; }
static inline bool HAL_Pin_ReadOutput(HAL_Pin_T * p_hal, uint32_t pinId) { return ((p_hal->PDOR & pinId) == pinId); }
static inline bool HAL_Pin_ReadInput(const HAL_Pin_T * p_hal, uint32_t pinId) { return ((p_hal->PDIR & pinId) == pinId); }
static inline void HAL_Pin_InitInput(HAL_Pin_T * p_hal, uint32_t pinId) { p_hal->PDDR &= ~pinId; }
static inline void HAL_Pin_InitOutput(HAL_Pin_T * p_hal, uint32_t pinId) { p_hal->PDDR |= pinId; }
static inline void HAL_Pin_Deinit(HAL_Pin_T * p_hal, uint32_t pinId) { p_hal->PDDR &= ~pinId; }
