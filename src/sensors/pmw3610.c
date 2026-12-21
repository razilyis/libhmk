/*
 * This program is free software: you can redistribute it and/or modify it under
 * the terms of the GNU General Public License as published by the Free Software
 * Foundation, either version 3 of the License, or (at your option) any later
 * version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT
 * ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS
 * FOR A PARTICULAR PURPOSE. See the GNU General Public License for more
 * details.
 *
 * You should have received a copy of the GNU General Public License along with
 * this program. If not, see <https://www.gnu.org/licenses/>.
 */

#include "sensors/pmw3610.h"

#if defined(POINTING_DEVICE_ENABLED)

#include "hardware/hardware.h"
#include "hardware/spi_api.h"
#include "hardware/timer_api.h"

//--------------------------------------------------------------------+
// Configuration
//--------------------------------------------------------------------+

#if !defined(PMW3610_SPI_FREQUENCY)
// Target SPI frequency for the PMW3610 (max 2 MHz)
#define PMW3610_SPI_FREQUENCY 2000000
#endif

#if !defined(PMW3610_CLOCK_ON_DELAY_US)
// Delay required after enabling the sensor SPI clock
#define PMW3610_CLOCK_ON_DELAY_US 300
#endif

// SPI timing constants for the PMW3610 (values in microseconds).
// Sub-microsecond delays from the datasheet are rounded up to 1 us because
// this firmware uses a busy-wait loop with microsecond granularity.
#define T_NCS_SCLK_US 1    // 120 ns, NCS low to first SCLK
#define T_SCLK_NCS_WR_US 10 // 10 us, last SCLK to NCS high for writes
// tSRAD: the 3-wire bus shifts the data by a bit when the first data byte
// follows the address too quickly, producing garbage deltas (cursor jumps).
// 35 us matches the hardened ZMK pmw3610 driver.
#define T_SRAD_US 35       // address write to data read
#define T_SRAD_MOTBR_US 35 // burst address to data read
#define T_SRX_US 1         // 250 ns, last SCLK to NCS high for reads
#define T_SWX_US 30        // 30 us, NCS high to next NCS low for writes
#define T_BEXIT_US 1       // 250 ns, last SCLK to NCS high for burst reads

#if !defined(PMW3610_PERFORMANCE_VALUE)
// PERFORMANCE register: 0x0D selects the 4 ms run-mode report rate with the
// normal downshift into the REST modes. OR-ing in 0xF0 forces the sensor
// awake, but on split60he that makes a resting ball report a slow, steady
// drift, so it stays opt-in.
#define PMW3610_PERFORMANCE_VALUE 0x0D
#endif

// Downshift timing (formulas from the PMW3610 datasheet, as used by the ZMK
// pmw3610 driver):
//   RUN   -> REST1 after RUN_DOWNSHIFT   * 32 ms
//   REST1 -> REST2 after REST1_DOWNSHIFT * 16 * REST1 period
//   REST2 -> REST3 after REST2_DOWNSHIFT * 128 * REST2 period
// REST periods are value * 10 ms. The keyboard is USB-powered, so power
// saving is not needed: slow REST2/REST3 sampling (100 ms / 1 s) only made
// the first motion after a pause lag and arrive as one jump. Every REST stage
// samples at 40 ms instead. Force-awake (staying in RUN) is not used because
// it made a resting ball drift.
#if !defined(PMW3610_RUN_DOWNSHIFT_VALUE)
#define PMW3610_RUN_DOWNSHIFT_VALUE 0x20 // 32 * 32 ms = ~1 s
#endif
#if !defined(PMW3610_REST1_RATE_VALUE)
#define PMW3610_REST1_RATE_VALUE 0x04 // 40 ms
#endif
#if !defined(PMW3610_REST1_DOWNSHIFT_VALUE)
#define PMW3610_REST1_DOWNSHIFT_VALUE 0xFF // 255 * 16 * 40 ms = ~163 s
#endif
#if !defined(PMW3610_REST2_RATE_VALUE)
#define PMW3610_REST2_RATE_VALUE 0x04 // 40 ms, same as REST1
#endif
#if !defined(PMW3610_REST2_DOWNSHIFT_VALUE)
#define PMW3610_REST2_DOWNSHIFT_VALUE 0xFF // 255 * 128 * 40 ms
#endif
#if !defined(PMW3610_REST3_RATE_VALUE)
#define PMW3610_REST3_RATE_VALUE 0x04 // 40 ms, same as REST1
#endif

#if !defined(PMW3610_MAX_DELTA)
// Largest believable per-frame delta (counts per 4 ms frame). 64 counts at
// 800 CPI is ~0.5 m/s of ball surface; larger values are treated as a
// corrupted read and dropped so a bad frame cannot fling the cursor.
#define PMW3610_MAX_DELTA 64
#endif

#if !defined(PMW3610_MOTION_THRESHOLD)
// Drift filter (same as the ZMK pmw3610 driver's motion-threshold): small
// samples (both axes <= threshold) are held per axis and released with their
// full distance once their net sum exceeds the threshold, so slow deliberate
// motion is not lost or delayed noticeably. Reversals cancel against what is
// held, and held counts are dropped after PMW3610_MOTION_THRESHOLD_TIMEOUT_MS
// without motion, which removes jitter and isolated noise. 0 disables it.
#define PMW3610_MOTION_THRESHOLD 1
#endif

#if !defined(PMW3610_MOTION_THRESHOLD_TIMEOUT_MS)
#define PMW3610_MOTION_THRESHOLD_TIMEOUT_MS 500
#endif

//--------------------------------------------------------------------+
// Pin Macros
//--------------------------------------------------------------------+

#define CS_LOW() gpio_write(PMW3610_CS_PORT, PMW3610_CS_PIN, false)
#define CS_HIGH() gpio_write(PMW3610_CS_PORT, PMW3610_CS_PIN, true)

//--------------------------------------------------------------------+
// State
//--------------------------------------------------------------------+

static bool init_ok = false;
// Drift filter state
static int16_t drift_x_pending;
static int16_t drift_y_pending;
static uint32_t drift_last_motion;

static int16_t pmw3610_drift_axis(int16_t value, int16_t *pending,
                                  bool small) {
  if (value == 0)
    return 0;
  // Held counts are netted, not wiped, on a reversal: +1/-1 jitter cancels
  // out and never escapes, while slow real motion on a noisy axis (e.g.
  // +1, +1, -1, +1) still nets forward. Wiping on every reversal made slow
  // motion on a jittery axis never move at all.
  if (!small) {
    const int16_t out = (int16_t)(value + *pending);
    *pending = 0;
    return out;
  }
  *pending = (int16_t)(*pending + value);
  if ((*pending < 0 ? -*pending : *pending) <= PMW3610_MOTION_THRESHOLD)
    return 0;
  const int16_t out = *pending;
  *pending = 0;
  return out;
}

//--------------------------------------------------------------------+
// Helpers
//--------------------------------------------------------------------+

static void pmw3610_delay_us(uint32_t us) {
  const uint32_t system_clock = board_clock_frequency();
  const uint32_t cycles = (system_clock / 1000000) * us;
  const uint32_t start = board_cycle_count();
  while ((board_cycle_count() - start) < cycles)
    ;
}

static void pmw3610_write_byte(uint8_t byte) {
  spi_soft_transfer_byte(byte);
}

static uint8_t pmw3610_read_byte(void) {
  return spi_soft_transfer_byte(0x00);
}

static void pmw3610_write_reg_internal(uint8_t reg, uint8_t value) {
  CS_LOW();
  pmw3610_delay_us(T_NCS_SCLK_US);
  spi_soft_set_sdio_input(false);
  pmw3610_write_byte(reg | PMW3610_SPI_WRITE_BIT);
  pmw3610_write_byte(value);
  pmw3610_delay_us(T_SCLK_NCS_WR_US);
  CS_HIGH();
  pmw3610_delay_us(T_SWX_US);
}

static uint8_t pmw3610_read_reg_internal(uint8_t reg) {
  CS_LOW();
  pmw3610_delay_us(T_NCS_SCLK_US);
  // In 3-wire mode the bidirectional SDIO pin must be driven while sending
  // the address and switched to input before receiving data.
  spi_soft_set_sdio_input(false);
  pmw3610_write_byte(reg);
  spi_soft_set_sdio_input(true);
  pmw3610_delay_us(T_SRAD_US);
  const uint8_t value = pmw3610_read_byte();
  pmw3610_delay_us(T_SRX_US);
  CS_HIGH();
  return value;
}

static void pmw3610_spi_clock_on(void) {
  pmw3610_write_reg_internal(PMW3610_REG_SPI_CLK_ON_REQ,
                             PMW3610_SPI_CLOCK_CMD_ENABLE);
  pmw3610_delay_us(PMW3610_CLOCK_ON_DELAY_US);
}

static void pmw3610_spi_clock_off(void) {
  pmw3610_write_reg_internal(PMW3610_REG_SPI_CLK_ON_REQ,
                             PMW3610_SPI_CLOCK_CMD_DISABLE);
}

static void pmw3610_write_reg(uint8_t reg, uint8_t value) {
  pmw3610_spi_clock_on();
  pmw3610_write_reg_internal(reg, value);
  pmw3610_spi_clock_off();
}

// Reads request the SPI clock too: reading with the clock gated was the
// lighter path, but it left room for corrupted samples (cursor jumps).
static uint8_t pmw3610_read_reg(uint8_t reg) {
  pmw3610_spi_clock_on();
  const uint8_t value = pmw3610_read_reg_internal(reg);
  pmw3610_spi_clock_off();
  return value;
}

void pmw3610_set_cpi(uint16_t cpi) {
  if (cpi < PMW3610_MIN_CPI)
    cpi = PMW3610_MIN_CPI;
  else if (cpi > PMW3610_MAX_CPI)
    cpi = PMW3610_MAX_CPI;

  // RES_STEP carries only the CPI resolution. Axis orientation
  // (SWAP_XY/INVERT_X/INVERT_Y) is applied in software when reading motion;
  // setting those bits here makes some sensor units stop tracking.
  uint8_t value = (uint8_t)(cpi / 200);

  pmw3610_spi_clock_on();
  pmw3610_write_reg_internal(PMW3610_REG_SPI_PAGE0, 0xFF);
  pmw3610_write_reg_internal(PMW3610_REG_RES_STEP, value);
  pmw3610_write_reg_internal(PMW3610_REG_SPI_PAGE0, 0x00);
  pmw3610_spi_clock_off();
}

void pmw3610_set_enabled(bool enabled) {
  if (!init_ok)
    return;

  if (enabled) {
    pmw3610_write_reg(PMW3610_REG_POWER_UP_RESET, PMW3610_POWERUP_CMD_WAKEUP);
    timer_delay(10);
    // Restore the awake performance setting after wakeup.
    pmw3610_write_reg(PMW3610_REG_PERFORMANCE, PMW3610_PERFORMANCE_VALUE);
  } else {
    pmw3610_write_reg(PMW3610_REG_SHUTDOWN, PMW3610_SHUTDOWN_ENABLE);
  }
}

static void pmw3610_read_burst(uint8_t reg, uint8_t *buf, uint8_t len) {
  pmw3610_spi_clock_on();
  CS_LOW();
  pmw3610_delay_us(T_NCS_SCLK_US);
  // In 3-wire mode the bidirectional SDIO pin must be driven while sending
  // the burst address and switched to input before receiving data.
  spi_soft_set_sdio_input(false);
  pmw3610_write_byte(reg);
  spi_soft_set_sdio_input(true);
  pmw3610_delay_us(T_SRAD_MOTBR_US);
  for (uint8_t i = 0; i < len; i++)
    buf[i] = pmw3610_read_byte();
  pmw3610_delay_us(T_BEXIT_US);
  CS_HIGH();
  pmw3610_spi_clock_off();
}

//--------------------------------------------------------------------+
// Initialization
//--------------------------------------------------------------------+

bool pmw3610_init(void) {
  // Initialize chip-select high
  gpio_set_output(PMW3610_CS_PORT, PMW3610_CS_PIN);
  CS_HIGH();

  // Initialize soft SPI in mode 3 (CPOL=1, CPHA=1), MSB first
  spi_soft_init(PMW3610_SCK_PORT, PMW3610_SCK_PIN, PMW3610_MOSI_PORT,
                PMW3610_MOSI_PIN, PMW3610_MISO_PORT, PMW3610_MISO_PIN);
  spi_soft_set_mode(1, 1);
  spi_soft_set_frequency(PMW3610_SPI_FREQUENCY);

#if defined(PMW3610_IRQ_PIN)
  // The PMW3610 MOTION pin is active-low; enable the internal pull-up so the
  // line sits high when no motion is detected.
  gpio_set_input_pullup(PMW3610_IRQ_PORT, PMW3610_IRQ_PIN_NUM);
#endif

  // Reset the SPI port and wait for at least one frame, as required by the
  // power-up sequence in the PMW3610 datasheet.
  CS_LOW();
  pmw3610_delay_us(1);
  CS_HIGH();
  pmw3610_delay_us(150);

  // Power-up reset. The sensor requires the SPI clock to be enabled before
  // any register access, including the power-up reset command.
  pmw3610_spi_clock_on();
  pmw3610_write_reg_internal(PMW3610_REG_POWER_UP_RESET,
                             PMW3610_POWERUP_CMD_RESET);
  pmw3610_spi_clock_off();
  timer_delay(10);

  // Clear observation register
  pmw3610_write_reg(PMW3610_REG_OBSERVATION, 0x00);
  timer_delay(200);

  // Verify observation register and product ID
  const uint8_t observation = pmw3610_read_reg(PMW3610_REG_OBSERVATION);
  if ((observation & 0x0F) != 0x0F) {
    init_ok = false;
    return false;
  }

  const uint8_t product_id = pmw3610_read_reg(PMW3610_REG_PRODUCT_ID);
  if (product_id != PMW3610_PRODUCT_ID) {
    init_ok = false;
    return false;
  }

  timer_delay(50);

  // Clear motion registers
  for (uint8_t reg = PMW3610_REG_MOTION; reg <= PMW3610_REG_DELTA_XY_H; reg++)
    (void)pmw3610_read_reg(reg);

  // Configure performance: 4 ms run-mode reporting
  pmw3610_write_reg(PMW3610_REG_PERFORMANCE, PMW3610_PERFORMANCE_VALUE);

  // Configure CPI (axis orientation is applied in software on read)
  pmw3610_set_cpi(PMW3610_CPI);

  // Configure downshift and sample rates
  pmw3610_write_reg(PMW3610_REG_RUN_DOWNSHIFT, PMW3610_RUN_DOWNSHIFT_VALUE);
  pmw3610_write_reg(PMW3610_REG_REST1_RATE, PMW3610_REST1_RATE_VALUE);
  pmw3610_write_reg(PMW3610_REG_REST1_DOWNSHIFT, PMW3610_REST1_DOWNSHIFT_VALUE);
  pmw3610_write_reg(PMW3610_REG_REST2_RATE, PMW3610_REST2_RATE_VALUE);
  pmw3610_write_reg(PMW3610_REG_REST2_DOWNSHIFT, PMW3610_REST2_DOWNSHIFT_VALUE);
  pmw3610_write_reg(PMW3610_REG_REST3_RATE, PMW3610_REST3_RATE_VALUE);

  init_ok = true;
  return true;
}

//--------------------------------------------------------------------+
// Motion Reading
//--------------------------------------------------------------------+

bool pmw3610_read_motion(int16_t *dx, int16_t *dy) {
#if defined(PMW3610_IRQ_PIN)
  // MOTION is active-low. If the pin is high there is no new motion data.
  if (gpio_read(PMW3610_IRQ_PORT, PMW3610_IRQ_PIN_NUM))
    return false;
#endif

  uint8_t buf[PMW3610_BURST_SIZE];
  pmw3610_read_burst(PMW3610_REG_MOTION_BURST, buf, PMW3610_BURST_SIZE);

  if ((buf[0] & 0x80) == 0)
    return false;
  // FAULT (bit 6): the frame's deltas are not trustworthy.
  if (buf[0] & 0x40)
    return false;

  uint16_t x_raw = (uint16_t)(buf[PMW3610_BURST_X_L_POS] |
                              ((buf[PMW3610_BURST_XY_H_POS] & 0xF0) << 4));
  uint16_t y_raw = (uint16_t)(buf[PMW3610_BURST_Y_L_POS] |
                              ((buf[PMW3610_BURST_XY_H_POS] & 0x0F) << 8));

  int16_t x = (int16_t)x_raw;
  int16_t y = (int16_t)y_raw;

  if (x & 0x0800)
    x |= 0xF000;
  if (y & 0x0800)
    y |= 0xF000;

  // Axis orientation (swap/invert/rotation) is applied at runtime in
  // pointing_device.c from the persisted pointing configuration; the sensor
  // driver reports raw counts. make.py seeds the persisted defaults from the
  // keyboard.json angle/swap_xy/invert_x/invert_y values.

  const int16_t ax = x < 0 ? -x : x;
  const int16_t ay = y < 0 ? -y : y;

  // Drop implausible jumps (corrupted burst data).
  if (ax >= PMW3610_MAX_DELTA || ay >= PMW3610_MAX_DELTA)
    return false;

#if PMW3610_MOTION_THRESHOLD > 0
  if (timer_elapsed(drift_last_motion) > PMW3610_MOTION_THRESHOLD_TIMEOUT_MS) {
    drift_x_pending = 0;
    drift_y_pending = 0;
  }
  drift_last_motion = timer_read();
  const bool small =
      ax <= PMW3610_MOTION_THRESHOLD && ay <= PMW3610_MOTION_THRESHOLD;
  x = pmw3610_drift_axis(x, &drift_x_pending, small);
  y = pmw3610_drift_axis(y, &drift_y_pending, small);
  if (x == 0 && y == 0)
    return false;
#endif

  *dx = x;
  *dy = y;

  // The burst read itself clears the motion and delta registers, so no extra
  // MOTION write is needed before the next read.
  return true;
}

void pmw3610_get_info(pmw3610_info_t *info) {
  info->product_id = pmw3610_read_reg(PMW3610_REG_PRODUCT_ID);
  info->observation = pmw3610_read_reg(PMW3610_REG_OBSERVATION);
  info->motion = pmw3610_read_reg(PMW3610_REG_MOTION);
#if defined(PMW3610_IRQ_PIN)
  info->irq_low = !gpio_read(PMW3610_IRQ_PORT, PMW3610_IRQ_PIN_NUM);
#else
  info->irq_low = false;
#endif
  info->init_ok = init_ok;
}

#endif // defined(POINTING_DEVICE_ENABLED)
