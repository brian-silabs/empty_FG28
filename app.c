/***************************************************************************//**
 * @file
 * @brief Top level application functions
 *******************************************************************************
 * # License
 * <b>Copyright 2020 Silicon Laboratories Inc. www.silabs.com</b>
 *******************************************************************************
 *
 * The licensor of this software is Silicon Laboratories Inc. Your use of this
 * software is governed by the terms of Silicon Labs Master Software License
 * Agreement (MSLA) available at
 * www.silabs.com/about-us/legal/master-software-license-agreement. This
 * software is distributed to you in Source Code format and is governed by the
 * sections of the MSLA applicable to Source Code.
 *
 ******************************************************************************/

#include "stdio.h"
#include "em_gpio.h"

#include "dali_config.h"
#include "dali_define.h"
#include "dali_macro.h"


#if (IDLE_LEVEL == 0)           // Get idle level
  uint8_t idleLevel = 0;
#else
  uint8_t idleLevel = 1;
#endif
  int8_t c;
  uint8_t fwdAddr = 0;          // Forward frame address
  uint8_t fwdData = 0;          // Forward frame data
  uint8_t bwdData = 0;          // Backward frame data
  DaliStatus_t state;           // DALI status

  uint32_t uglyWait = (3 * 39000);


/***************************************************************************//**
 * Initialize application.
 ******************************************************************************/
void app_init(void)
{
  GPIO_PinModeSet(gpioPortA,12,gpioModePushPull,0);
  GPIO_PinModeSet(gpioPortA,13,gpioModePushPull,0);

  // Initialize DALI interface
  initDali();

  // Press 1 to start
#if !defined(DALI_SECONDARY)
  fwdAddr = 0xff;       // Broadcast address
  fwdData = 0x90;       // Query status command
  printf("\nPress 1: DALI Main (Idle Level %d) - Forward Frame TX\n",
         idleLevel);
#else
  bwdData = 0x64;       // Return status
  printf("\nPress 1: DALI Secondary (Idle Level %d) - Forward Frame RX\n",
         idleLevel);
#endif
}

/***************************************************************************//**
 * App ticking function.
 ******************************************************************************/
void app_process_action(void)
{
  state = getDaliStatus();

#if !defined(DALI_SECONDARY)
  // Handle different status of DALI main
  if (state == DALI_IDLE) {
    c = getchar();
    if (c == '1') {
      c = 0;
      printf("Sending DALI Main Forward Frame\n");
      startDaliTxDma(fwdAddr, fwdData);
    }
  } else {
    switch (state) {
      case DALI_FORWARD_TX:
#if 0
        // Wait for a few ms and abort
        while(uglyWait > 0){
            uglyWait--;
        }
        GPIO_PinOutSet(gpioPortA, 12);
        printf("AbortTx\n");
        /* Make sure disabled first, before resetting other registers */
        USART0->CMD = USART_CMD_TXDIS;
        setDaliStatus(DALI_ABORTED_TX);
#endif
        break;

      case DALI_ABORTED_TX:
        printf("Restoring Tx ability\n");
        USART0->CMD = USART_CMD_CLEARTX ;
        while (!(USART0->STATUS & USART_STATUS_TXBL)) {
        }
        USART0->CMD = USART_CMD_TXEN ;
        setDaliStatus(DALI_IDLE);
        break;

      case DALI_DATA_RX_TIMEOUT:
        printf("Data RX Timeout\n");
        setDaliStatus(DALI_IDLE);
        printf("\nPress 1: DALI Main (Idle Level %d) - "
               "Forward Frame TX\n", idleLevel);
        break;

      case DALI_BACKWARD_RX_TIMEOUT:
        printf("Backward RX Timeout\n");
        setDaliStatus(DALI_IDLE);
        printf("\nPress 1: DALI Main (Idle Level %d) - "
               "Forward Frame TX\n", idleLevel);
        break;

      case DALI_BACKWARD_RX:
        bwdData = 0;
        if (decodeDaliRx(0, &bwdData)) {
          printf("FWD TX - Address: %3d Data: %3d\n", fwdAddr, fwdData);
          printf("BWD RX - Data: %3d\n", bwdData);
          printf("\nPress 1: DALI Main (Idle Level %d) - "
                 "Forward Frame TX\n", idleLevel);
        } else {
          printf("Backward RX Framing Error\n");
          printf("\nPress 1: DALI Main (Idle Level %d) - "
                 "Forward Frame TX\n", idleLevel);
        }
        break;

      default:
        break;
    }
  }
#else
  // Handle different status of DALI secondary
  if (state == DALI_IDLE) {
    c = getchar();
    if (c == '1') {
      c = 0;
      printf("Waiting DALI Main Forward Frame\n");
      startDaliRxDma();
    }
  } else {
    switch (state) {
      case DALI_DATA_RX_TIMEOUT:
        printf("Data RX Timeout\n");
        setDaliStatus(DALI_IDLE);
        printf(
          "\nPress 1: DALI Secondary (Idle Level %d) - Forward Frame RX\n",
          idleLevel);
        break;

      case DALI_FORWARD_RX:
        fwdAddr = 0;
        fwdData = 0;
        if (!decodeDaliRx(&fwdAddr, &fwdData)) {
          printf("Forward RX Framing Error\n");
          printf("\nPress 1: DALI Secondary (Idle Level %d) - "
                 "Forward Frame RX\n", idleLevel);
        }
        break;

      case DALI_BACKWARD_TX_READY:
        startDaliTxDma(0, bwdData);
        break;

      case DALI_BACKWARD_TX_DONE:
        setDaliStatus(DALI_IDLE);
        printf("FWD RX - Address: %3d Data: %3d\n", fwdAddr, fwdData);
        printf("BWD TX - Data: %3d\n", bwdData);
        printf(
          "\nPress 1: DALI Secondary (Idle Level %d) - Forward Frame RX\n",
          idleLevel);
        break;

      default:
        break;
    }
  }
#endif
}
