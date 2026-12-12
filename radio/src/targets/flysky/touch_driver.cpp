/*
 * FS-i6S touch panel (FT6236 on I2C1: SCL=PB8, SDA=PB9, RST=PA15, INT=PC12).
 *
 * The i6S has no key matrix, so menu navigation is derived from touch gestures:
 *   tap top strip    -> KEY_UP        swipe up    -> KEY_UP
 *   tap bottom strip -> KEY_DOWN      swipe down  -> KEY_DOWN
 *   tap left strip   -> KEY_EXIT      swipe left  -> KEY_EXIT
 *   tap right strip  -> KEY_RIGHT     swipe right -> KEY_RIGHT
 *   tap centre       -> KEY_ENTER     two fingers -> KEY_EXIT
 *
 * touchPoll() is called every 10 ms from readKeysAndTrims(); all I2C waits are
 * bounded and a dead panel is backed off so it can never stall the system.
 */
#include "opentx.h"

#if defined(PCBI6S)

#define TP_I2C            I2C1
#define TP_ADDR           (0x38 << 1)
#define TP_WAIT_LOOPS     3000
#define TP_WARMUP_TICKS   40      // FT6236 needs ~300 ms after reset
#define TP_KEY_HOLD_TICKS 8       // virtual key stays down for 80 ms
#define TP_LONG_TICKS 25       // hold ~0.25 s = start key repeat / long press
#define TP_SWIPE_X        50
#define TP_SWIPE_Y        36


static volatile uint32_t touchKeyBits = 0;
static volatile uint16_t touchKeyUntil = 0;

static void tpPressKey(uint8_t key)
{
  touchKeyBits = (1u << key);
  touchKeyUntil = (uint16_t)get_tmr10ms() + TP_KEY_HOLD_TICKS;
}

uint32_t touchKeys()
{
  uint32_t b = touchKeyBits;
  if (!b) return 0;
  if ((int16_t)((uint16_t)get_tmr10ms() - touchKeyUntil) < 0) return b;
  touchKeyBits = 0;                      // expired: clear, or the 16-bit compare re-fires after ~5.5 min
  return 0;
}

// ---- touch trims, on-screen keyboard, beep, burst scrolling ----
volatile uint16_t i6sMainTick;    // refreshed by the main view while it is on screen
volatile uint16_t i6sKbdTick;     // refreshed by editName() while a name is being edited
volatile uint8_t i6sKbdEvt;      // key tapped on the keyboard (see i6sKbdDraw)
volatile uint8_t i6sKbdPage;
volatile uint8_t i6sTouchBeep;
static volatile uint32_t touchTrimBits = 0;
static volatile uint16_t touchTrimUntil = 0;
static uint8_t burstKey, burstLeft, burstPh;

uint32_t touchTrims()
{
  uint32_t b = touchTrimBits;
  if (!b) return 0;
  if ((int16_t)((uint16_t)get_tmr10ms() - touchTrimUntil) < 0) return b;
  touchTrimBits = 0;                     // expired: clear (see touchKeys)
  return 0;
}

static bool tpFresh(volatile uint16_t &t, uint8_t win) { uint16_t v = t; if (!(v & 0x100)) return false; if ((uint8_t)((uint8_t)get_tmr10ms() - (uint8_t)v) < win) return true; t = 0; return false; }
static inline bool tpMain() { return tpFresh(i6sMainTick, 30); }
static inline bool tpKbd()  { return tpFresh(i6sKbdTick, 20); }

// select-then-adjust: a first tap on a trim bar only selects it (shown blinking); for 3 s after the
// last touch, taps on that bar's area change the trim. Any other touch, or 3 s of nothing, deselects.
#define TP_TRIMSEL_TICKS 300     // selected trim stays editable for 3 s after the last touch
#define TP_DTAP_TICKS    40      // two taps within 0.4 s on the centre of the main screen open the pop-up
#define TP_TRIMARM_TICKS 200     // hold a trim bar ~2 s to select it
static volatile int8_t i6sTrimSel = -1;
static bool dtapPending = false;
static uint16_t dtapTime;
static volatile uint16_t trimSelUntil;

bool i6sTrimSelActive(uint8_t p)
{
  if (i6sTrimSel != (int8_t)p) return false;
  if ((int16_t)((uint16_t)get_tmr10ms() - trimSelUntil) < 0) return true;
  i6sTrimSel = -1;
  return false;
}

static void tpTrimSelect(int8_t p)
{
  i6sTrimSel = p;
  trimSelUntil = (uint16_t)get_tmr10ms() + TP_TRIMSEL_TICKS;
}

static void tpTrim(int8_t k)
{
  touchTrimBits = (1u << k);
  touchTrimUntil = (uint16_t)get_tmr10ms() + TP_KEY_HOLD_TICKS;
}

// trim bars on the main view: LV (left edge), RV (right edge), LH / RH (bottom row)
static int8_t tpTrimKey(int16_t col, int16_t row)
{
  if (!g_eeGeneral.i6sTrims || !g_eeGeneral.i6sTrimUnlock || !tpMain()) return -1;
  if (row >= 10 && row <= 52) {
    if (col <= 14)  return TRM_LV_DWN + (row < 31);
    if (col >= 113) return TRM_RV_DWN + (row < 31);
  }
  else if (row >= 53) {
    if (col >= 2 && col <= 48)   return TRM_LH_DWN + (col >= 25);
    if (col >= 79 && col <= 125) return TRM_RH_DWN + (col >= 102);
  }
  // a selected bar gets a much larger touch area, so it is easy to hit
  if (i6sTrimSelActive(1) && col <= 32 && row >= 8 && row <= 55)    return TRM_LV_DWN + (row < 31);
  if (i6sTrimSelActive(2) && col >= 95 && row >= 8 && row <= 55)    return TRM_RV_DWN + (row < 31);
  if (i6sTrimSelActive(0) && row >= 44 && col <= 63)                return TRM_LH_DWN + (col >= 25);
  if (i6sTrimSelActive(3) && row >= 44 && col >= 64)                return TRM_RH_DWN + (col >= 102);
  return -1;
}

// keyboard overlay, rows 20..63: control strip (20..29) + 3 rows x 9 columns of keys
static void tpKbdTap(int16_t col, int16_t row)
{
  i6sTouchBeep = 1;
  if (row < 30) {
    uint8_t c = col >> 5;
    if (c == 0) i6sKbdPage = (i6sKbdPage + 1) % 3;
    else i6sKbdEvt = 100 + c;                        // 101 cursor left, 102 right, 103 done
  }
  else {
    uint8_t r = (row - 30) / 11; if (r > 2) r = 2;
    uint8_t c = col / 14; if (c > 8) c = 8;
    i6sKbdEvt = 1 + r * 9 + c + (i6sKbdPage << 5);
  }
}

static void tpBurst()
{
  if (!burstLeft) return;
  if (burstPh == 0) tpPressKey(burstKey);
  if (++burstPh >= 18) { burstPh = 0; burstLeft--; }
}

int8_t i6sKbdVal(uint8_t page, uint8_t i)
{
  if (page == 0) return i < 26 ? i + 1 : 0;                 // A-Z, space
  if (page == 1) return i < 26 ? -(int8_t)(i + 1) : 38;     // a-z, '-'
  return i < 14 ? 27 + i : 0;                               // 0-9 _ - . ,
}

void i6sKbdDraw()
{
  if (!tpKbd()) return;
  lcdDrawFilledRect(0, 20, LCD_W, 44, SOLID, ERASE);
  lcdDrawRect(0, 20, LCD_W, 44);
  lcdDrawSolidHorizontalLine(0, 30, LCD_W);
  static const char ctl[] = "ABC abc 123";
  lcdDrawSizedText(6, 22, &ctl[i6sKbdPage * 4], 3, 0);
  lcdDrawText(44, 22, "<");
  lcdDrawText(76, 22, ">");
  lcdDrawText(106, 22, "OK");
  for (uint8_t i = 0; i < 27; i++) {
    int8_t v = i6sKbdVal(i6sKbdPage, i);
    lcdDrawChar((i % 9) * 14 + 4, 33 + (i / 9) * 11, zchar2char(v));
  }
}

static bool tpFail()
{
  TP_I2C->CR1 &= ~I2C_CR1_PE;   // peripheral reset clears a stuck state
  TP_I2C->CR1 |= I2C_CR1_PE;
  return false;
}

static bool tpWait(uint32_t flag)
{
  uint32_t t = TP_WAIT_LOOPS;
  while (!(TP_I2C->ISR & flag)) {
    if (t-- == 0) return false;
  }
  return true;
}

static bool tpRead(uint8_t reg, uint8_t * buf, uint8_t n)
{
  TP_I2C->ICR = I2C_ICR_NACKCF | I2C_ICR_STOPCF;
  TP_I2C->CR2 = TP_ADDR | (1u << 16) | I2C_CR2_START;

  uint32_t t = TP_WAIT_LOOPS;
  uint32_t f;
  while (!((f = TP_I2C->ISR) & (I2C_ISR_TXIS | I2C_ISR_NACKF))) {
    if (t-- == 0) return tpFail();
  }
  if (f & I2C_ISR_NACKF) {
    TP_I2C->CR2 |= I2C_CR2_STOP;
    tpWait(I2C_ISR_STOPF);
    TP_I2C->ICR = I2C_ICR_NACKCF | I2C_ICR_STOPCF;
    return false;
  }
  TP_I2C->TXDR = reg;
  if (!tpWait(I2C_ISR_TC)) return tpFail();

  TP_I2C->CR2 = TP_ADDR | I2C_CR2_RD_WRN | ((uint32_t)n << 16) | I2C_CR2_START | I2C_CR2_AUTOEND;
  for (uint8_t i = 0; i < n; i++) {
    if (!tpWait(I2C_ISR_RXNE)) return tpFail();
    buf[i] = (uint8_t)TP_I2C->RXDR;
  }
  if (!tpWait(I2C_ISR_STOPF)) return tpFail();
  TP_I2C->ICR = I2C_ICR_STOPCF;
  return true;
}

void touchInit()
{
  RCC->AHBENR |= RCC_AHBENR_GPIOAEN | RCC_AHBENR_GPIOBEN;
  RCC->APB1ENR |= RCC_APB1ENR_I2C1EN;
  RCC->CR |= RCC_CR_HSION;            // I2C1 kernel clock = HSI 8 MHz
  RCC->CFGR3 &= ~RCC_CFGR3_I2C1SW;

  GPIO_InitTypeDef gpio;
  GPIO_StructInit(&gpio);

  // reset line PA15: low pulse, then high
  gpio.GPIO_Pin = GPIO_Pin_15;
  gpio.GPIO_Mode = GPIO_Mode_OUT;
  gpio.GPIO_OType = GPIO_OType_PP;
  gpio.GPIO_Speed = GPIO_Speed_2MHz;
  gpio.GPIO_PuPd = GPIO_PuPd_NOPULL;
  GPIO_Init(GPIOA, &gpio);
  GPIO_ResetBits(GPIOA, GPIO_Pin_15);
  for (volatile uint32_t i = 0; i < 60000; i++) { }
  GPIO_SetBits(GPIOA, GPIO_Pin_15);

  // INT line PC12: plain input
  RCC->AHBENR |= RCC_AHBENR_GPIOCEN;
  gpio.GPIO_Pin = GPIO_Pin_12;
  gpio.GPIO_Mode = GPIO_Mode_IN;
  gpio.GPIO_PuPd = GPIO_PuPd_UP;
  GPIO_Init(GPIOC, &gpio);

  // I2C1 pins PB8 (SCL) / PB9 (SDA), AF1, open drain
  GPIO_PinAFConfig(GPIOB, GPIO_PinSource8, GPIO_AF_1);
  GPIO_PinAFConfig(GPIOB, GPIO_PinSource9, GPIO_AF_1);
  gpio.GPIO_Pin = GPIO_Pin_8 | GPIO_Pin_9;
  gpio.GPIO_Mode = GPIO_Mode_AF;
  gpio.GPIO_OType = GPIO_OType_OD;
  gpio.GPIO_Speed = GPIO_Speed_10MHz;
  gpio.GPIO_PuPd = GPIO_PuPd_UP;
  GPIO_Init(GPIOB, &gpio);

  TP_I2C->CR1 = 0;
  TP_I2C->TIMINGR = 0x00310309;       // 400 kHz @ 8 MHz
  TP_I2C->CR1 = I2C_CR1_PE;
}

void touchPoll()
{
  static uint8_t warmup = 0;
  static uint8_t backoff = 0;
  static uint8_t fails = 0;
  static bool active = false;
  static uint8_t releaseCount = 0;
  static uint8_t maxFingers = 0;
  static int16_t x0, y0, xl, yl;
  static uint8_t heldTicks = 0;
  static bool longFired = false;
  static bool trimArmed = false;

  tpBurst();
  if (warmup < TP_WARMUP_TICKS) { warmup++; return; }
  if (backoff) { backoff--; return; }

  uint8_t b[5];
  if (!tpRead(0x02, b, 5)) {
    if (++fails >= 3) { fails = 0; backoff = 100; }
    return;
  }
  fails = 0;

  uint8_t n = b[0] & 0x0F;
  if (n > 2) n = 0;                    // junk read (0xFF) right after reset
  int16_t x = ((b[1] & 0x0F) << 8) | b[2];
  int16_t y = ((b[3] & 0x0F) << 8) | b[4];

  if (n > 0) {
    releaseCount = 0;
    if (!active) {
      active = true;
      maxFingers = 0;
      heldTicks = 0;
      longFired = false;
      trimArmed = false;
      x0 = x;
      y0 = y;
    }
    if (n > maxFingers) maxFingers = n;
    xl = x;
    yl = y;
    // press-and-hold: keep the zone key down so OpenTX sees a long press
    // (hold centre = model menu, hold right = radio settings, hold up/down = statistics/telemetry)
    if (heldTicks < 255) heldTicks++;
    if (heldTicks >= TP_LONG_TICKS && maxFingers == 1) {
      int16_t ddx = y0 - yl, ddy = xl - x0;
      if (ddx < 0) ddx = -ddx;
      if (ddy < 0) ddy = -ddy;
      if (ddx < TP_SWIPE_X / 2 && ddy < TP_SWIPE_Y / 2) {
        int16_t col = (255 - y0) >> 1;
        int16_t row = x0 >> 1;
        int8_t tk = tpTrimKey(col, row);
        if (tpKbd() && row >= 20) {
          // keyboard: a slow tap is still a tap (handled on release)
        }
        else if (tk < 0 && (row < 16 || row >= 48) && (col < 50 || col > 77) && tpMain()) {
          // main view: statistics / telemetry long-press only in the centre strip
          longFired = true;
        }
        else {
          if (tk >= 0) {
            if (i6sTrimSelActive((tk - TRM_LH_DWN) >> 1)) {
              if (!trimArmed) {
                tpTrim(tk);                            // hold on the selected trim bar = auto-repeat trim
                trimSelUntil = (uint16_t)get_tmr10ms() + TP_TRIMSEL_TICKS;
              }
            }
            else {
              if (heldTicks < TP_TRIMARM_TICKS) return;  // keep holding to select
              tpTrimSelect((tk - TRM_LH_DWN) >> 1);      // held long enough: select, then edit for 3 s
              i6sTouchBeep = 1;
              trimArmed = true;
            }
          }
          else {
            uint8_t k = (row < 16) ? KEY_UP : (row >= 48) ? KEY_DOWN : (col < 40) ? KEY_EXIT : (col >= 88) ? KEY_RIGHT : KEY_ENTER;
            touchKeyBits = (1u << k);
            touchKeyUntil = (uint16_t)get_tmr10ms() + TP_KEY_HOLD_TICKS;
          }
          longFired = true;
        }
      }
    }
    return;
  }

  if (!active) return;
  if (++releaseCount < 2) return;     // finger must be gone for 2 polls
  active = false;
  releaseCount = 0;
  if (longFired) { longFired = false; return; }

  // Panel geometry measured on the i6S (2 counts per LCD pixel):
  //   raw X = vertical position, 0 (top)  .. ~125 (bottom)
  //   raw Y = horizontal position, ~253 (left) .. ~3 (right)  => reversed
  int16_t dx = y0 - yl;            // + = finger moved right
  int16_t dy = xl - x0;            // + = finger moved down
  int16_t ax = dx < 0 ? -dx : dx;
  int16_t ay = dy < 0 ? -dy : dy;

  if (maxFingers >= 2) {
    i6sTrimSel = -1;
    tpPressKey(KEY_EXIT);
  }
  else if (ax >= TP_SWIPE_X && ax >= ay) {
    i6sTrimSel = -1;
    tpPressKey(dx > 0 ? KEY_RIGHT : KEY_EXIT);
  }
  else if (ay >= TP_SWIPE_Y) {
    i6sTrimSel = -1;
    tpPressKey(dy > 0 ? KEY_DOWN : KEY_UP);
  }
  else {
    // tap: zones on the LCD (col 0..127, row 0..63)
    int16_t col = (255 - y0) >> 1;
    int16_t row = x0 >> 1;
    int8_t tk = tpTrimKey(col, row);
    if (tk < 0) i6sTrimSel = -1;
    if (!(tk < 0 && row >= 16 && row < 48 && col >= 40 && col < 88)) dtapPending = false;
    if (tpKbd() && row >= 20)  tpKbdTap(col, row);
    else if (tk >= 0) {
      if (i6sTrimSelActive((tk - TRM_LH_DWN) >> 1)) {
        tpTrim(tk);
        trimSelUntil = (uint16_t)get_tmr10ms() + TP_TRIMSEL_TICKS;
      }
      // else: a short tap on an unselected trim bar does nothing (hold it to select)
    }
    else if (row < 16)   tpPressKey(KEY_UP);
    else if (row >= 48)  tpPressKey(KEY_DOWN);
    else if (col < 40)   tpPressKey(KEY_EXIT);
    else if (col >= 88)  tpPressKey(KEY_RIGHT);
    else if (tpMain()) {
      // main screen: the centre needs a double tap (a single tap does nothing)
      uint16_t now = (uint16_t)get_tmr10ms();
      if (dtapPending && (uint16_t)(now - dtapTime) <= TP_DTAP_TICKS) {
        dtapPending = false;
        tpPressKey(KEY_ENTER);
        i6sTouchBeep = 1;
      }
      else {
        dtapPending = true;
        dtapTime = now;
      }
    }
    else { tpPressKey(KEY_ENTER); i6sTouchBeep = 1; }
  }
}

#endif // PCBI6S
