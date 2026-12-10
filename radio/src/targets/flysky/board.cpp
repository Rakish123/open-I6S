/*
 * Copyright (C) OpenTX
 *
 * Based on code named
 *   th9x - http://code.google.com/p/th9x
 *   er9x - http://code.google.com/p/er9x
 *   gruvin9x - http://code.google.com/p/gruvin9x
 *
 * License GPLv2: http://www.gnu.org/licenses/gpl-2.0.html
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 */

#include "opentx.h"
#include "board.h"

#if defined(__cplusplus) && !defined(SIMU)
extern "C"
{
#endif
#include "usb_dcd_int.h"
#include "usb_bsp.h"
#if defined(__cplusplus) && !defined(SIMU)
}
#endif

#if defined(STM32F0) && defined(BOOT)
volatile uint32_t __attribute__((section(".ram_vector,\"aw\",%nobits @"))) ram_vector[VECTOR_TABLE_SIZE];
extern volatile uint32_t g_pfnVectors[VECTOR_TABLE_SIZE];
#endif

#define __HAL_SYSCFG_REMAPMEMORY_SYSTEMFLASH()  do {SYSCFG->CFGR1 &= ~(SYSCFG_CFGR1_MEM_MODE); \
                                             SYSCFG->CFGR1 |= SYSCFG_CFGR1_MEM_MODE_0;  \
                                            }while(0)

void SystemBootloaderJump() {
    typedef void (*pFunction)(void);
    pFunction JumpToApplication;

    RCC_DeInit();

    SysTick->CTRL = 0;
    SysTick->LOAD = 0;
    SysTick->VAL = 0;

    __disable_irq();

    __DSB();
    __HAL_SYSCFG_REMAPMEMORY_SYSTEMFLASH();
    __DSB();
    __ISB();

    JumpToApplication = (void (*)(void)) (*((uint32_t *) ((0x1FFFC800 + 4))));

    __set_MSP(*(__IO uint32_t*) 0x1FFFC800);

    __enable_irq();

    JumpToApplication();
}

void watchdogInit(unsigned int duration)
{
  IWDG->KR = IWDG_WriteAccess_Enable;
  IWDG->PR = IWDG_Prescaler_32;         // Divide by 32 => 1kHz clock
  IWDG->KR = IWDG_WriteAccess_Enable;
  IWDG->RLR = duration; // 1.5 seconds nominal
  IWDG->KR = 0xAAAA;    // reload
  IWDG->KR = 0xCCCC;    // start
}

#if defined(PCBI6S)
void i6sStage(int n)
{
  RCC->AHBENR |= RCC_AHBENR_GPIOFEN;
  GPIOF->MODER = (GPIOF->MODER & ~(3u<<6)) | (1u<<6);
  for (volatile uint32_t k = 0; k < 3000000; k++) {}
  for (int i = 0; i < n; i++) {
    GPIOF->BRR = (1u<<3);
    for (volatile uint32_t k = 0; k < 1500000; k++) {}
    GPIOF->BSRR = (1u<<3);
    for (volatile uint32_t k = 0; k < 1500000; k++) {}
  }
  for (volatile uint32_t k = 0; k < 3000000; k++) {}
}
#define STAGE(n) ((void)0)
extern "C" __attribute__((used,noinline)) void i6sStageC(int n) { i6sStage(n); }
#else
#define STAGE(n)
#endif

#if defined(PCBI6S)
extern "C" __attribute__((used,noinline)) void i6sShow(uint32_t * v, int n)
{
  static char b[24];
  lcdClear();
  for (int i = 0; i < n; i++) {
    int col = (i & 1) ? 9 : 0;
    for (int k = 0; k < 8; k++) b[col + k] = "0123456789ABCDEF"[(v[i] >> (28 - 4 * k)) & 15];
    if (i & 1) { b[17] = 0; lcdDrawText(0, 8 * (i >> 1), b, 0); }
    else { b[8] = ' '; b[9] = 0; if (i == n - 1) lcdDrawText(0, 8 * (i >> 1), b, 0); }
  }
  lcdRefresh();
}
static uint32_t i6sProbe(I2C_TypeDef * bus, uint8_t addr)
{
  uint32_t t;
  bus->ICR = I2C_ICR_NACKCF | I2C_ICR_STOPCF;
  bus->CR2 = ((uint32_t)addr << 1) | (1u << 16) | I2C_CR2_START;
  for (t = 0; t < 20000; t++) { if (bus->ISR & (I2C_ISR_TXIS | I2C_ISR_NACKF)) break; }
  uint32_t ack = (t < 20000) && (bus->ISR & I2C_ISR_TXIS);
  bus->CR2 |= I2C_CR2_STOP;
  for (t = 0; t < 20000; t++) { if (bus->ISR & I2C_ISR_STOPF) break; }
  bus->ICR = I2C_ICR_NACKCF | I2C_ICR_STOPCF;
  if (bus->ISR & I2C_ISR_TXIS) bus->TXDR = 0;
  return ack;
}

extern "C" void i6sI2cScan()
{
  __disable_irq();
  RCC->AHBENR |= RCC_AHBENR_GPIOBEN | RCC_AHBENR_GPIOAEN;
  RCC->APB1ENR |= (1u << 21) | (1u << 22);
  GPIOB->MODER = (GPIOB->MODER & ~(0xFFu << 16)) | (0xAAu << 16);
  GPIOB->OTYPER |= (0xFu << 8);
  GPIOB->PUPDR = (GPIOB->PUPDR & ~(0xFFu << 16)) | (0x55u << 16);
  GPIOB->AFR[1] = (GPIOB->AFR[1] & ~0xFFFFu) | 0x1111u;
  I2C2->CR1 = 0; I2C2->TIMINGR = 0x00401B5A; I2C2->CR1 = I2C_CR1_PE;
  lcdClear();
  static char s[24];
  int n = 0;
  for (uint8_t a = 0x08; a < 0x78 && n < 8; a++) {
    if (i6sProbe(I2C2, a)) { s[n * 3] = "0123456789ABCDEF"[a >> 4]; s[n * 3 + 1] = "0123456789ABCDEF"[a & 15]; s[n * 3 + 2] = ' '; n++; }
  }
  s[n * 3] = 0;
  lcdDrawText(0, 0, n ? s : "none", 0);
  static const uint32_t addrs[4] = { 0x0000, 0x0100, 0x2000, 0x3FF0 };
  i2cInit();
  for (int k = 0; k < 4; k++) {
    uint8_t d[8];
    eepromReadBlock(d, addrs[k], 8);
    char t[24];
    for (int i = 0; i < 8; i++) { t[i * 2] = "0123456789ABCDEF"[d[i] >> 4]; t[i * 2 + 1] = "0123456789ABCDEF"[d[i] & 15]; }
    t[16] = 0;
    lcdDrawText(0, 12 + 10 * k, t, 0);
  }
  lcdRefresh();
  while (1) {}
}

extern "C" __attribute__((used,noinline)) void hfShow(uint32_t * sp)
{
  static char b[24];
  const char * names[4] = {"PC ", "LR ", "R0 ", "SP "};
  uint32_t vals[4] = { sp[6], sp[5], sp[0], (uint32_t)sp };
  lcdClear();
  lcdDrawText(0, 0, "HARDFAULT", 0);
  for (int i = 0; i < 4; i++) {
    for (int k = 0; k < 3; k++) b[k] = names[i][k];
    for (int k = 0; k < 8; k++) b[3 + k] = "0123456789ABCDEF"[(vals[i] >> (28 - 4 * k)) & 15];
    b[11] = 0;
    lcdDrawText(0, 12 + 10 * i, b, 0);
  }
  lcdRefresh();
  while (1) {}
}
extern "C" __attribute__((naked)) void HardFault_Handler(void)
{
  __asm volatile(
    " mov  r0, lr        \n"
    " movs r1, #4        \n"
    " tst  r0, r1        \n"
    " beq  1f            \n"
    " mrs  r0, psp       \n"
    " b    2f            \n"
    "1:                  \n"
    " mrs  r0, msp       \n"
    "2:                  \n"
    " ldr  r1, =hfShow   \n"
    " bx   r1            \n"
  );
}
#endif

void boardInit()
{
#if defined(BOOT)
  // Move vect table to beginning of RAM
  RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;
  for (uint32_t i = 0; i < VECTOR_TABLE_SIZE; i++) {
    ram_vector[i] = g_pfnVectors[i];
  }
  SYSCFG->CFGR1 = (SYSCFG->CFGR1 & ~SYSCFG_CFGR1_MEM_MODE) | (SYSCFG_CFGR1_MEM_MODE__SRAM * SYSCFG_CFGR1_MEM_MODE_0);  // remap 0x0000000 to RAM
#endif

#if !defined(SIMU)
  RCC_AHBPeriphClockCmd(RCC_AHB1_LIST, ENABLE);
  RCC_APB1PeriphClockCmd(RCC_APB1_LIST, ENABLE);
  RCC_APB2PeriphClockCmd(RCC_APB2_LIST, ENABLE);

  STAGE(2);
  pwrInit();
  keysInit();
  STAGE(3);

  if (readTrims() == BOOTLOADER_KEYS) {
    SystemBootloaderJump();
  }

#if defined(DEBUG) && defined(AUX_SERIAL_GPIO)
  auxSerialInit(UART_MODE_DEBUG, 0); // default serial mode (None if DEBUG not defined)
  // TRACE("\ni6X board started :)");
  // TRACE("RCC->CSR = %08x", RCC->CSR);
#endif

  adcInit();
  STAGE(4);
  lcdInit();
  STAGE(5); // delaysInit() must be called before
  init2MhzTimer();
  init5msTimer();
  __enable_irq();
#if defined(FLYSKY_GIMBAL)
  flysky_gimbal_init();
#endif
  STAGE(6);
  buzzerInit();
  i2cInit();
  STAGE(7);
  usbInit();
  STAGE(8);

#if defined(DEBUG)
  DBGMCU_APB1PeriphConfig(DBGMCU_IWDG_STOP | DBGMCU_TIM1_STOP | DBGMCU_TIM2_STOP | DBGMCU_TIM3_STOP | DBGMCU_TIM6_STOP | DBGMCU_TIM14_STOP, ENABLE);
#endif

  backlightInit();

#if defined(PCBI6S)
  {
    // power-button LEDs: PD10/PD11 switch the LEDs (transistor T1); the stock firmware drives both high at start-up
    GPIO_InitTypeDef gi;
    RCC->AHBENR |= RCC_AHBENR_GPIODEN;
    GPIO_StructInit(&gi);
    gi.GPIO_Pin = GPIO_Pin_10 | GPIO_Pin_11;
    gi.GPIO_Mode = GPIO_Mode_OUT;
    gi.GPIO_OType = GPIO_OType_PP;
    gi.GPIO_Speed = GPIO_Speed_2MHz;
    gi.GPIO_PuPd = GPIO_PuPd_NOPULL;
    GPIOD->BSRR = GPIO_Pin_10 | GPIO_Pin_11;
    GPIO_Init(GPIOD, &gi);
  }
#endif

#if defined(DFPLAYER)
  dfplayerInit();
#endif

#endif // !defined(SIMU)
}

void boardOff()
{
#if defined(PWR_BUTTON_PRESS) || defined(PWR_BUTTON_EMULATED)

  BACKLIGHT_DISABLE();

  while (pwrPressed()) {
    WDG_RESET();
  }

  lcdOff();
  SysTick->CTRL = 0; // turn off systick
  pwrOff();

  // disable interrupts
  __disable_irq();
#endif // PWR_BUTTON_PRESS
  // this function must not return!
}

uint16_t getBatteryVoltage()
{
  int32_t instant_vbat = anaIn(TX_VOLTAGE);
  instant_vbat = (instant_vbat * 100 * (128 + g_eeGeneral.txVoltageCalibration)) / (421 * 64);
  instant_vbat += 20; // add 0.2V because of the diode
  return (uint16_t)instant_vbat;
}
