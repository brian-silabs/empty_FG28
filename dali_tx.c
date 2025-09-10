/***************************************************************************//**
 * @file dali_tx.c
 * @brief DALI encoding and transmission.
 * @version 0.01
 *******************************************************************************
 * # License
 * <b>Copyright 2019 Silicon Laboratories Inc. www.silabs.com</b>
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

#include "em_cmu.h"
#include "em_gpio.h"
#include "em_ldma.h"
#include "em_prs.h"
#include "em_timer.h"
#include "em_usart.h"
#include "dali_config.h"
#include "dali_define.h"
#include "dali_macro.h"
#if defined(DALI_USE_DMADRV)
#include "dmadrv.h"

#include <stdio.h>

// DMA channel for DALI TX
static unsigned int daliTxCh;
#endif

// Globally declared link descriptor
LDMA_Descriptor_t descLink;
const uint32_t usartTxDisableValue = USART_CMD_TXDIS;

uint32_t pin_prs_ch = 0;
uint32_t tx_prs_ch = 1;
uint32_t timer_prs_ch = 2;

// DALI status
SL_ALIGN(4) DaliStatus_t daliStatus;

// TX buffer and descriptor linked list
static uint8_t txData[TX_BUFFER_SIZE];
SL_ALIGN(4) static LDMA_Descriptor_t descTx[TX_DESC_SIZE];

// Constant structures for DMA transfer
static const LDMA_TransferCfg_t xferTx =
  LDMA_TRANSFER_CFG_PERIPHERAL(SPI_DMA_TXREQ);

static const LDMA_Descriptor_t m2pFwdBwdTx =
  LDMA_DESCRIPTOR_SINGLE_M2P_BYTE(txData, &SPI_USART->TXDATA, TX_BUFFER_SIZE);


static void initCollisionDetectionTimer(uint32_t collision_det_pulse_length_ms, uint8_t input_prs_channel);
static void initCollisionDetectionLdma(void);

static bool collisionDetectionCallback(unsigned int channel,
                                       unsigned int sequenceNo,
                                       void *userParam);

/*
   USART_TX_GPIO_PRS (A)
              |
              |
              |\
              | \
              |  )--\
              | /     )----[ XOR ]---->  A ⊕ B ---> TIMER0.CC0 Reload & start / stop ---> CC0.OF PRS
              |/    _/
              |   _/
              |  /
              | /
   USART_TX_PRS (B)
*/
static void initTransmitCollisionDetection(void)
{
  CMU_ClockEnable(cmuClock_GPIO, true);
  CMU_ClockEnable(cmuClock_PRS, true);

  uint32_t usartTxGpioPrs = PRS_GetFreeChannel(prsTypeAsync);
  // USART0_TX_GPIO --------- PRS CHx --------> XOR
  PRS_SourceAsyncSignalSet(usartTxGpioPrs,
                           PRS_ASYNC_CH_CTRL_SOURCESEL_GPIO,
                           PRS_ASYNC_CH_CTRL_SIGSEL_GPIOPIN4);

  GPIO_ExtIntConfig(SPI_MOSI_PORT, SPI_MOSI_PIN, SPI_MOSI_PIN, false, false, false);

  uint32_t usartTxCollisionPrs = PRS_GetFreeChannel(prsTypeAsync);
  // USART0_TX --------- PRS CHx --------> XOR
  PRS_SourceAsyncSignalSet(usartTxCollisionPrs,
                           PRS_ASYNC_CH_CTRL_SOURCESEL_USART0,
                           PRS_ASYNC_CH_CTRL_SIGSEL_USART0TX);

  uint32_t usartTxBeforeXor = PRS_GetFreeChannel(prsTypeAsync);
  // USART0_TX --------- PRS CHx --------> XOR
  PRS_SourceAsyncSignalSet(usartTxBeforeXor,
                           PRS_ASYNC_CH_CTRL_SOURCESEL_USART0,
                           PRS_ASYNC_CH_CTRL_SIGSEL_USART0TX);

  if((usartTxGpioPrs > 5) || (usartTxCollisionPrs > 5) )
  {
    while(1);//wont work on port A B
  }

  // Configure PRS logic
  PRS_Combine(usartTxCollisionPrs, usartTxGpioPrs, prsLogic_A_XOR_B);

  initCollisionDetectionTimer(20, usartTxCollisionPrs); // Activate collision detection edge measurement
  initCollisionDetectionLdma();

// Debug outputs
#if 1
  printf("usartTxCollision PRS CH : %d\n", usartTxCollisionPrs);
  printf("usartTxGpio PRS CH : %d\n", usartTxGpioPrs);
  printf("usartTxBeforeXor PRS CH : %d\n", usartTxBeforeXor);

  // Route output to LED1
  GPIO_PinModeSet(gpioPortA, 13, gpioModePushPull, 1);
  PRS_PinOutput(usartTxCollisionPrs, prsTypeAsync, gpioPortA , 13);

  GPIO_PinModeSet(gpioPortD, 10, gpioModePushPull, 1);
  PRS_PinOutput(usartTxBeforeXor, prsTypeAsync, gpioPortD , 10);

  GPIO_PinModeSet(gpioPortA, 12, gpioModePushPull, 1);
  PRS_PinOutput(usartTxGpioPrs, prsTypeAsync, gpioPortA , 12);
#endif
}


static void initCollisionDetectionTimer(uint32_t collision_det_pulse_length_us, uint8_t input_prs_channel)
{
  // Enable the GPIO and TIMER0 bus clocks
  CMU_ClockEnable(cmuClock_GPIO, true);
  CMU_ClockEnable(cmuClock_TIMER0, true);

  // Initialize the timer
  TIMER_Init_TypeDef timerInit = TIMER_INIT_DEFAULT;

  // Configure TIMER0 for input capture mode
  TIMER_InitCC_TypeDef timerCCInit = TIMER_INITCC_DEFAULT;

  // Don't start counter on initialization
  timerInit.enable = false;

  // Configure capture/compare channel for output compare
  timerCCInit.mode = timerCCModeCapture;

  timerCCInit.prsInputType = timerPrsInputAsyncLevel;
  timerCCInit.prsInput = true;
  timerCCInit.prsSel = input_prs_channel;

  // Configure Channel 0 controls
  timerInit.riseAction = timerInputActionReloadStart;
  timerInit.fallAction = timerInputActionStop;
  timerInit.oneShot = true;

  TIMER_InitCC(TIMER0, 0, &timerCCInit);
  TIMER_Init(TIMER0, &timerInit);

  //Compute TIMER0 Top value based on max pulse length
  uint32_t timerClockFreq = CMU_ClockFreqGet(cmuClock_TIMER0);
  uint32_t topValue = (collision_det_pulse_length_us * (timerClockFreq / 1000000));
  TIMER_TopSet(TIMER0, topValue);

  //Allow TIMER0 OF PRS output
  uint32_t timerOutputPrsChannel = PRS_GetFreeChannel(prsTypeAsync);

  // TIMER0 --------- PRS CHx --------> Pulse to LDMA based TX_DIS
  PRS_SourceAsyncSignalSet(timerOutputPrsChannel,
                           PRS_ASYNC_CH_CTRL_SOURCESEL_TIMER0,
                           PRS_ASYNC_CH_CTRL_SIGSEL_TIMER0OF);

#if 1
  printf("TIMER0 OF PRS CH :  %d \n", timerOutputPrsChannel);
  GPIO_PinModeSet(gpioPortB, 5, gpioModePushPull, 0);
  PRS_PinOutput(timerOutputPrsChannel, prsTypeAsync, gpioPortB , 5);
#endif
}

/**************************************************************************//**
 * @brief Configure and start DMA
 *****************************************************************************/
static void initCollisionDetectionLdma(void)
{
  // Initialize DMA driver
  DMADRV_Init();

  // Request transfers on CC0 peripheral requests
  LDMA_TransferCfg_t periTransferTx =
          LDMA_TRANSFER_CFG_PERIPHERAL(ldmaPeripheralSignal_TIMER0_UFOF);

  // Get default descriptor for transfer from TIM0_CC0 to the buffer
  LDMA_Descriptor_t xfer =
    LDMA_DESCRIPTOR_SINGLE_M2P_BYTE(&usartTxDisableValue,   // Memory source address
                                    &USART0->CMD,           // USART0 Command register
                                    1);                     // Just 1 transfer

  // Store descriptor globally
  descLink = xfer;

  // Transfer one word per unit
  descLink.xfer.size = ldmaCtrlSizeWord;

  // Do not ignore single requests
  // IE: When Timer OF event occurs, transfer 1 unit then wait for next compare
  descLink.xfer.ignoreSrec = 0;

  uint32_t txStopDmaChannel = 0;
  DMADRV_AllocateChannel(&txStopDmaChannel, NULL);
  DMADRV_LdmaStartTransfer(txStopDmaChannel, (void*)&periTransferTx, (void*)&descLink, collisionDetectionCallback, NULL);

}

static bool collisionDetectionCallback(unsigned int channel,
                                       unsigned int sequenceNo,
                                       void *userParam)
{

  setDaliStatus(DALI_ABORTED_TX);
  return false;//When doing ping-pong transfers, return true to continue or false to stop transfers.
}

/***************************************************************************//**
 * @brief
 *   Initialize LDMA.
 ******************************************************************************/
static void initDaliLdma(void)
{
  // Initialize DMA driver
  DMADRV_Init();
  // Enable PRS inputs to set respective bits of LDMA SYNC register
  LDMA->SYNCHWEN |= ((SYNC_RXPIN + SYNC_TXC) << _LDMA_SYNCHWEN_SYNCSETEN_SHIFT);
}

/***************************************************************************//**
 * @brief
 *   Initialize USART for DALI TX.
 ******************************************************************************/
static void initDaliTx(void)
{
  USART_InitSync_TypeDef usartInit = USART_INITSYNC_DEFAULT;
  LDMA_Descriptor_t *desc = &descTx[0];

  // Initialize USART for SPI TX only
  usartInit.enable = usartEnableTx;
  usartInit.baudrate = SPI_BAUDRATE * 2;
  usartInit.msbf = true;
  USART_InitSync(SPI_USART, &usartInit);

  // Configure GPIO pin for SPI TX (MOSI)
  GPIO_PinModeSet(SPI_MOSI_PORT, SPI_MOSI_PIN, gpioModeWiredAndPullUp, 1);

  // Send dummy data to set TX pin idle level
  USART_SpiTransfer(SPI_USART, TX_IDLE_OUTPUT);

  // Enable routing for SPI TX pin (USART to GPIO), USART TXC as PRS source
  GPIO->USARTROUTE[SPI_USART_NUM].ROUTEEN =
    GPIO_USART_ROUTEEN_TXPEN;
  GPIO->USARTROUTE[SPI_USART_NUM].TXROUTE =
    (SPI_MOSI_PORT << _GPIO_USART_TXROUTE_PORT_SHIFT)
    | (SPI_MOSI_PIN << _GPIO_USART_TXROUTE_PIN_SHIFT);

  tx_prs_ch = PRS_GetFreeChannel(prsTypeAsync);
  PRS_SourceAsyncSignalSet(tx_prs_ch, TX_PRS_SRC, TX_PRS_SIG);

  // Request a DMA channel without callback function if using DMADRV
  DMADRV_AllocateChannel(&daliTxCh, NULL);

  // Setup LMDA descriptor(s) for DALI TX
  *desc = m2pFwdBwdTx;
  desc->xfer.doneIfs = 0;
}

/***************************************************************************//**
 * @brief
 *   Initialize DALI interface.
 ******************************************************************************/
void initDali(void)
{
  // Configure HFXO as TIMER clock source (EM01GRPACLK) for EFR32 S2
  CMU_ClockSelectSet(cmuClock_EM01GRPACLK, cmuSelect_HFXO);

  // Enable peripheral clocks
  CMU_ClockEnable(cmuClock_GPIO, true);
  CMU_ClockEnable(cmuClock_PRS, true);
  CMU_ClockEnable(DALI_TIMER_CLK, true);
  CMU_ClockEnable(TO_TIMER_CLK, true);
  CMU_ClockEnable(SPI_USART_CLK, true);

  // Initialize LDMA
  initDaliLdma();

  // Initialize USART for DALI TX
  initDaliTx();

  // Initialize collision detection PRS signaling
  initTransmitCollisionDetection();

  // Initialize TIMER and PRS for DALI RX
  initDaliRxTimer();
  initDaliRxPrs();
}

/***************************************************************************//**
 * @brief
 *   Encode and transmit the DALI forward frame or backward frame.
 *
 * @param[in] addr
 *   The address byte of DALI forward frame.
 *
 * @param[in] data
 *   The data byte of DALI forward frame or backward frame.
 ******************************************************************************/
void startDaliTxDma(uint8_t addr, uint8_t data)
{

  uint16_t addrCode;
  uint16_t dataCode;

  // Set forward TX in progress
  setDaliStatus(DALI_FORWARD_TX);

  // Get the encoded data and address from table
  dataCode = manchesterEncodeTable[data];
  addrCode = manchesterEncodeTable[addr];

  // Pack the address and data with start and stop bit for forward frame
  txData[0] = TX_IDLE_OUTPUT;
  txData[1] = TX_IDLE_OUTPUT;
  txData[2] = TX_IDLE_OUTPUT;
  txData[3] = (uint8_t)(START_NIBBLE | (addrCode >> RIGHT_SHIFT0));
  txData[4] = (uint8_t)(addrCode >> RIGHT_SHIFT1);
  txData[5] = (uint8_t)((addrCode << LEFT_SHIFT0)
                        | (dataCode >> RIGHT_SHIFT0));
  txData[6] = (uint8_t)(dataCode >> RIGHT_SHIFT1);
  txData[7] = (uint8_t)((dataCode << LEFT_SHIFT0) | STOP_NIBBLE);

  // Activate forward or backward frame DMA TX
  LDMA_StartTransfer(daliTxCh, (void *)&xferTx, (void *)&descTx);

  // No interrupt for TX
  LDMA_IntDisable(1 << daliTxCh);

  // Setup DMA to receive backward frame
  startDaliRxDma();
}
