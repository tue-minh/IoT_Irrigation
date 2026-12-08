/**
  ******************************************************************************
  * @file    console_cli.h
  * @brief   Interactive Command Line Interface (CLI) over USB CDC Virtual COM.
  *          Supports dynamic switching between Sensor Debug Mode, Normal 4G MQTT
  *          Mode, and jumping to STM32 ROM USB DFU Bootloader.
  ******************************************************************************
  */

#ifndef __CONSOLE_CLI_H__
#define __CONSOLE_CLI_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

#define DFU_BOOT_MAGIC_WORD     0xDEADBEEF
#define DFU_RAM_FLAG_ADDR       0x2000FFF0
#define DFU_RAM_FLAG            (*((volatile uint32_t *)DFU_RAM_FLAG_ADDR))

typedef enum {
    SYS_MODE_DEBUG = 0,    /* Test mode: EC600N 4G modem paused, USB sensor log active */
    SYS_MODE_NORMAL = 1    /* Normal mode: EC600N 4G LTE + EMQX MQTT active */
} system_mode_t;

extern volatile system_mode_t g_current_mode;

/**
 * @brief  Initialize console CLI with default boot mode.
 * @param  default_mode Initial system mode
 */
void console_cli_init(system_mode_t default_mode);

/**
 * @brief  Called from USB CDC Receive callback (CDC_Receive_FS) with incoming bytes.
 * @param  data Pointer to received buffer
 * @param  len  Number of bytes received
 */
void console_process_rx(const uint8_t *data, uint32_t len);

/**
 * @brief  Must be called periodically in main() while(1) loop to process commands.
 */
void console_cli_process(void);

/**
 * @brief  Reboot microcontroller into internal STM32 USB DFU ROM Bootloader.
 */
void system_jump_to_dfu(void);

/**
 * @brief  Get string name of current system mode.
 */
const char* console_get_mode_name(system_mode_t mode);

#ifdef __cplusplus
}
#endif

#endif /* __CONSOLE_CLI_H__ */
