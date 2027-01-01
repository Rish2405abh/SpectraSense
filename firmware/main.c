/*
 * ============================================================================
 * SpectraSense Lab — Interactive OLED Multi-Domain Spectrometer Firmware
 * Target: STM32F103RET6 (EWsim & Physical Blue Pill / Nucleo-F103RB)
 * Zero-libm build (no -lm linker flag required) — Fast-Timing Edition
 * ============================================================================
 * Pinout:
 *   I2C1   : PB6 = SCL, PB7 = SDA (MCP4725, ADS1115, SSD1306 @ 0x3C)
 *   USART1 : PA9 = TX, PA10 = RX  (115200 8N1 -> Serial Terminal / Dashboard)
 *   SPI BB : PA4 = CS, PA5 = CLK, PA7 = SDI (MCP41010 feedback across A-W)
 *   ADC1   : PA0 = Optical Photodiode, PA1 = Turbidity Pot, PA2 = 100k NTC
 *   RGB    : PB0 = Red, PB1 = Green, PB10 = Blue (Common Cathode)
 *   LEDs   : PC4 = Green, PC5 = Yellow, PB11 = Red
 *   Button : PB12 = Optional Page Button (Input Pull-Up to GND; idle if unwired)
 *
 * Interactive Serial Commands (send in Serial Terminal at 115200 baud):
 *   1 / 2 / 3 : Lock OLED on Page 1 (Verdict+Nyquist), 2 (Randles+EIS), 3 (Optics)
 *   A         : Auto-Cycle through all 3 OLED pages
 *   N         : Jump to Next OLED page
 *   P         : Pause / Resume continuous scanning
 *   S         : Trigger an immediate Single scan
 *   C         : Calibrate current sample as the new Authentic baseline
 *   R         : Reset calibration baseline back to default (12.2 kOhm)
 *   H         : Print command menu
 * ============================================================================
 */

#include "stm32f1xx_hal.h"
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

/* ===================== Hardware & Calibration Constants ==================== */
#define PI_F                 3.14159265358979323846f
#define I2C_CLOCK_HZ         400000U

/* Timing: 60 ms for fast EWsim response; raise to 2000U on physical STM32 */
#define PAGE_DWELL_MS        60U

/* Default 7-bit I2C addresses (auto-probed on boot) */
#define MCP4725_ADDR_DEF     0x62U
#define ADS1115_ADDR_DEF     0x48U
#define SSD1306_ADDR_DEF     0x3CU

/* DAC & Analog Front-End constants */
#define DAC_MID_CODE         2048U     /* ~1.65 V virtual ground */
#define DAC_SWEEP_AMP        400U      /* ~0.32 V peak excitation */
#define POT_MAX_OHM          10000.0f  /* MCP41010 end-to-end resistance */
#define ADS_LSB_2V048        0.0000625f/* 2.048 V / 32768 */
#define MCU_VREF             3.30f

/* Optical & Thermal calibration */
#define OPT_FULL_SPAN_V      2.50f
#define NTC_PULLUP_OHM       100000.0f
#define NTC_R25_OHM          100000.0f
#define NTC_BETA_K           3950.0f
#define TEMP_COEFF_EIS       0.02f

/* Classification thresholds */
#define Z_SHORT_OHM          100.0f
#define Z_OPEN_OHM           180000.0f
#define Z_AUTH_DEFAULT_OHM   12200.0f
#define TURB_TOXIC_PCT       60.0f
#define TURB_DILUTED_PCT     15.0f
#define RGB_TOXIC_PCT        20.0f
#define RGB_DILUTED_PCT      75.0f

/* GPIO Pin Mapping */
#define POT_CS_PORT          GPIOA
#define POT_CS_PIN           GPIO_PIN_4
#define POT_CLK_PORT         GPIOA
#define POT_CLK_PIN          GPIO_PIN_5
#define POT_SDI_PORT         GPIOA
#define POT_SDI_PIN          GPIO_PIN_7

#define RGB_R_PORT           GPIOB
#define RGB_R_PIN            GPIO_PIN_0
#define RGB_G_PORT           GPIOB
#define RGB_G_PIN            GPIO_PIN_1
#define RGB_B_PORT           GPIOB
#define RGB_B_PIN            GPIO_PIN_10

#define LED_GRN_PORT         GPIOC
#define LED_GRN_PIN          GPIO_PIN_4
#define LED_YEL_PORT         GPIOC
#define LED_YEL_PIN          GPIO_PIN_5
#define LED_RED_PORT         GPIOB
#define LED_RED_PIN          GPIO_PIN_11

#define BTN_PORT             GPIOB
#define BTN_PIN              GPIO_PIN_12

/* EIS Sweep Plan */
#define NUM_FREQS            4
static const uint16_t SWEEP_FREQ_HZ[NUM_FREQS] = { 30,   60,   100,  150  };
static const uint8_t  SWEEP_STEPS[NUM_FREQS]   = { 16,   12,   8,    6    };
static const uint16_t SWEEP_DT_US[NUM_FREQS]   = { 2083, 1389, 1250, 1111 };

/* ==================== Self-Contained Math (No libm) ======================== */
static inline float my_fabsf(float x)
{
    return (x < 0.0f) ? -x : x;
}

static inline bool my_isfinite(float x)
{
    return (x == x) && (x < 1e30f) && (x > -1e30f);
}

static float my_sqrtf(float x)
{
    if (x <= 0.0f) return 0.0f;
    float t = x;
    float scale = 1.0f;
    while (t > 4.0f)  { t *= 0.25f; scale *= 2.0f; }
    while (t < 0.25f) { t *= 4.0f;  scale *= 0.5f; }
    float g = 0.5f * (1.0f + t);
    for (int i = 0; i < 6; i++) {
        g = 0.5f * (g + t / g);
    }
    return g * scale;
}

static float my_sinf(float x)
{
    while (x >  PI_F) x -= 2.0f * PI_F;
    while (x < -PI_F) x += 2.0f * PI_F;
    if (x >  0.5f * PI_F) x =  PI_F - x;
    if (x < -0.5f * PI_F) x = -PI_F - x;
    float x2 = x * x;
    return x * (1.0f - x2 * (0.16666667f - x2 * (0.0083333338f -
                x2 * (0.00019841270f - x2 * 0.0000027557319f))));
}

static float my_cosf(float x)
{
    return my_sinf(x + 0.5f * PI_F);
}

static float my_atan_small(float t)
{
    float t2 = t * t;
    return t * (1.0f - t2 * (0.33333333f - t2 * (0.20000000f -
                t2 * (0.14285714f - t2 * 0.11111111f))));
}

static float my_atanf(float z)
{
    bool neg = (z < 0.0f);
    if (neg) z = -z;
    bool inv = (z > 1.0f);
    if (inv) z = 1.0f / z;

    float res;
    if (z > 0.41421356f) {
        res = 0.25f * PI_F + my_atan_small((z - 1.0f) / (z + 1.0f));
    } else {
        res = my_atan_small(z);
    }
    if (inv) res = 0.5f * PI_F - res;
    return neg ? -res : res;
}

static float my_atan2f(float y, float x)
{
    if (x > 0.0f) return my_atanf(y / x);
    if (x < 0.0f) return (y >= 0.0f) ? (my_atanf(y / x) + PI_F) : (my_atanf(y / x) - PI_F);
    if (y > 0.0f) return  0.5f * PI_F;
    if (y < 0.0f) return -0.5f * PI_F;
    return 0.0f;
}

static float my_logf(float x)
{
    if (x <= 0.0f) return -80.0f;
    int k = 0;
    while (x > 1.41421356f) { x *= 0.5f; k++; }
    while (x < 0.70710678f) { x *= 2.0f; k--; }
    float y  = (x - 1.0f) / (x + 1.0f);
    float y2 = y * y;
    float ln_m = 2.0f * y * (1.0f + y2 * (0.33333333f + y2 * (0.20000000f +
                              y2 * (0.14285714f + y2 * 0.11111111f))));
    return ln_m + (float)k * 0.69314718f;
}

static float my_log10f(float x)
{
    return my_logf(x) * 0.43429448f;
}

/* ========================== Peripheral Handles ============================= */
static UART_HandleTypeDef huart1;
static I2C_HandleTypeDef  hi2c1;
static ADC_HandleTypeDef  hadc1;
static TIM_HandleTypeDef  htim2;

static uint8_t g_dac_addr  = 0;
static uint8_t g_ads_addr  = 0;
static uint8_t g_oled_addr = 0;

/* ============================ Data Structures ============================== */
typedef enum {
    CLS_AUTH = 0,
    CLS_DILUTED,
    CLS_TOXIC,
    CLS_OPEN,
    CLS_SHORT
} DomainClass_t;

typedef struct {
    float z_mag;
    float phase_deg;
    float z_real;
    float z_imag_neg;
} EisPoint_t;

typedef struct {
    float temp_c;
    float turb_pct;
    float dark_v;
    float trans_r, trans_g, trans_b;
    float abs_r,   abs_g,   abs_b;

    uint8_t wiper;
    float   rf_ohm;
    EisPoint_t pts[NUM_FREQS];

    float rs_ohm;
    float rct_ohm;
    float cdl_nf;
    float z30_25c;
    float phase30;

    DomainClass_t eis_cls;
    DomainClass_t opt_cls;
    const char   *verdict_long;
    const char   *verdict_short;
    const char   *verdict_csv;
    int           score;
    bool          valid;
} ScanResult_t;

/* Interactive UI & Calibration State */
static uint8_t  g_ui_page        = 0;
static bool     g_ui_auto        = true;
static bool     g_scan_paused    = false;
static bool     g_trigger_scan   = false;
static bool     g_ui_dirty       = true;
static uint8_t  g_spin_idx       = 0;
static uint32_t g_scan_count     = 0;
static uint8_t  g_btn_prev       = 1;

static float    g_z_auth_nominal = Z_AUTH_DEFAULT_OHM;
static float    g_z_toxic_max    = 4000.0f;
static float    g_z_auth_max     = 25000.0f;

/* ===================== String & Fixed-Point Formatting ===================== */
static void uart_puts(const char *s)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)s, (uint16_t)strlen(s), 100);
}

static void uart_put_int(int32_t v)
{
    char buf[16];
    int i = 0;
    if (v < 0) {
        uart_puts("-");
        v = -v;
    }
    if (v == 0) {
        uart_puts("0");
        return;
    }
    while (v > 0 && i < 15) {
        buf[i++] = (char)('0' + (v % 10));
        v /= 10;
    }
    while (i > 0) {
        uint8_t c = (uint8_t)buf[--i];
        HAL_UART_Transmit(&huart1, &c, 1, 20);
    }
}

static void fmt_fixed(char *out, float val, uint8_t decimals)
{
    if (!my_isfinite(val)) val = 0.0f;
    if (val >  9999999.0f) val =  9999999.0f;
    if (val < -9999999.0f) val = -9999999.0f;

    int32_t mult = (decimals == 2) ? 100 : ((decimals == 1) ? 10 : 1);
    float scaled_f = val * (float)mult;
    int32_t scaled = (int32_t)((scaled_f >= 0.0f) ? (scaled_f + 0.5f) : (scaled_f - 0.5f));

    char *p = out;
    if (scaled < 0) {
        *p++ = '-';
        scaled = -scaled;
    }
    int32_t whole = scaled / mult;
    int32_t frac  = scaled % mult;

    char rev[12];
    int n = 0;
    if (whole == 0) {
        rev[n++] = '0';
    } else {
        while (whole > 0 && n < 11) {
            rev[n++] = (char)('0' + (whole % 10));
            whole /= 10;
        }
    }
    while (n > 0) *p++ = rev[--n];

    if (decimals > 0) {
        *p++ = '.';
        if (decimals == 2) {
            *p++ = (char)('0' + (frac / 10));
            *p++ = (char)('0' + (frac % 10));
        } else {
            *p++ = (char)('0' + frac);
        }
    }
    *p = '\0';
}

static void fmt_ohm_short(char *out, float ohm)
{
    if (ohm >= Z_OPEN_OHM) {
        strcpy(out, "OPEN");
    } else if (ohm >= 100000.0f) {
        fmt_fixed(out, ohm / 1000.0f, 0);
        strcat(out, "K");
    } else if (ohm >= 1000.0f) {
        fmt_fixed(out, ohm / 1000.0f, 1);
        strcat(out, "K");
    } else {
        fmt_fixed(out, ohm, 0);
    }
}

static void uart_put_fixed(float val, uint8_t decimals)
{
    char buf[20];
    fmt_fixed(buf, val, decimals);
    uart_puts(buf);
}

static void uart_put_hex8(uint8_t b)
{
    static const char hex[] = "0123456789ABCDEF";
    char s[5] = { '0', 'x', hex[(b >> 4) & 0x0F], hex[b & 0x0F], '\0' };
    uart_puts(s);
}

static void uart_put_pad(const char *s, int width)
{
    int len = (int)strlen(s);
    uart_puts(s);
    for (int i = len; i < width; i++) uart_puts(" ");
}

static const char *cls_name(DomainClass_t c)
{
    switch (c) {
        case CLS_AUTH:    return "AUTH";
        case CLS_DILUTED: return "DILUTED";
        case CLS_TOXIC:   return "TOXIC";
        case CLS_OPEN:    return "OPEN";
        case CLS_SHORT:   return "SHORT";
        default:          return "ERR";
    }
}

static const char *cls_tag2(DomainClass_t c)
{
    switch (c) {
        case CLS_AUTH:    return "AU";
        case CLS_DILUTED: return "DL";
        case CLS_TOXIC:   return "TX";
        case CLS_OPEN:    return "OP";
        case CLS_SHORT:   return "SH";
        default:          return "--";
    }
}

/* ========================= Microsecond Timer =============================== */
static inline uint16_t micros16(void)
{
    return (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
}

static void delay_us(uint16_t us)
{
    uint16_t start = micros16();
    while ((uint16_t)(micros16() - start) < us) {
        __NOP();
    }
}

/* ====================== Clock & Peripheral Init ============================ */
static void SystemClock_Config(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};
    RCC_PeriphCLKInitTypeDef pclk = {0};

    osc.OscillatorType      = RCC_OSCILLATORTYPE_HSI;
    osc.HSIState            = RCC_HSI_ON;
    osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    osc.PLL.PLLState        = RCC_PLL_ON;
    osc.PLL.PLLSource       = RCC_PLLSOURCE_HSI_DIV2;
    osc.PLL.PLLMUL          = RCC_PLL_MUL16;
    HAL_RCC_OscConfig(&osc);

    clk.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                         RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV2;
    clk.APB2CLKDivider = RCC_HCLK_DIV1;
    HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_2);

    pclk.PeriphClockSelection = RCC_PERIPHCLK_ADC;
    pclk.AdcClockSelection    = RCC_ADCPCLK2_DIV6;
    HAL_RCCEx_PeriphCLKConfig(&pclk);
}

static void GPIO_Init_All(void)
{
    __HAL_RCC_AFIO_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    GPIO_InitTypeDef g = {0};

    /* ADC inputs: PA0, PA1, PA2 */
    g.Pin  = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2;
    g.Mode = GPIO_MODE_ANALOG;
    HAL_GPIO_Init(GPIOA, &g);

    /* MCP41010 Bit-banged SPI: PA4 (CS), PA5 (CLK), PA7 (SDI) */
    HAL_GPIO_WritePin(POT_CS_PORT, POT_CS_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(POT_CLK_PORT, POT_CLK_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(POT_SDI_PORT, POT_SDI_PIN, GPIO_PIN_RESET);
    g.Pin   = POT_CS_PIN | POT_CLK_PIN | POT_SDI_PIN;
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Speed = GPIO_SPEED_FREQ_MEDIUM;
    HAL_GPIO_Init(GPIOA, &g);

    /* USART1: PA9 TX, PA10 RX */
    g.Pin   = GPIO_PIN_9;
    g.Mode  = GPIO_MODE_AF_PP;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &g);

    g.Pin   = GPIO_PIN_10;
    g.Mode  = GPIO_MODE_INPUT;
    g.Pull  = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &g);

    /* RGB LED (PB0, PB1, PB10) + Red Verdict LED (PB11) */
    HAL_GPIO_WritePin(GPIOB, RGB_R_PIN | RGB_G_PIN | RGB_B_PIN | LED_RED_PIN, GPIO_PIN_RESET);
    g.Pin   = RGB_R_PIN | RGB_G_PIN | RGB_B_PIN | LED_RED_PIN;
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &g);

    /* Optional Page Button on PB12 (Internal Pull-Up) */
    g.Pin   = BTN_PIN;
    g.Mode  = GPIO_MODE_INPUT;
    g.Pull  = GPIO_PULLUP;
    HAL_GPIO_Init(BTN_PORT, &g);

    /* Green (PC4) & Yellow (PC5) Verdict LEDs */
    HAL_GPIO_WritePin(GPIOC, LED_GRN_PIN | LED_YEL_PIN, GPIO_PIN_RESET);
    g.Pin   = LED_GRN_PIN | LED_YEL_PIN;
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &g);

    /* I2C1: PB6 (SCL), PB7 (SDA) Open-Drain AF */
    g.Pin   = GPIO_PIN_6 | GPIO_PIN_7;
    g.Mode  = GPIO_MODE_AF_OD;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &g);
}

static void TIM2_Init(void)
{
    __HAL_RCC_TIM2_CLK_ENABLE();
    htim2.Instance               = TIM2;
    htim2.Init.Prescaler         = 63;     /* 1 us/tick */
    htim2.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim2.Init.Period            = 0xFFFF;
    htim2.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    HAL_TIM_Base_Init(&htim2);
    HAL_TIM_Base_Start(&htim2);
}

static void USART1_Init(void)
{
    __HAL_RCC_USART1_CLK_ENABLE();
    huart1.Instance          = USART1;
    huart1.Init.BaudRate     = 115200;
    huart1.Init.WordLength   = UART_WORDLENGTH_8B;
    huart1.Init.StopBits     = UART_STOPBITS_1;
    huart1.Init.Parity       = UART_PARITY_NONE;
    huart1.Init.Mode         = UART_MODE_TX_RX;
    huart1.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    huart1.Init.OverSampling = UART_OVERSAMPLING_16;
    HAL_UART_Init(&huart1);
}

static void I2C1_Init(void)
{
    __HAL_RCC_I2C1_CLK_ENABLE();
    __HAL_RCC_I2C1_FORCE_RESET();
    HAL_Delay(1);
    __HAL_RCC_I2C1_RELEASE_RESET();

    hi2c1.Instance             = I2C1;
    hi2c1.Init.ClockSpeed      = I2C_CLOCK_HZ;
    hi2c1.Init.DutyCycle       = I2C_DUTYCYCLE_2;
    hi2c1.Init.OwnAddress1     = 0;
    hi2c1.Init.AddressingMode  = I2C_ADDRESSINGMODE_7BIT;
    hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c1.Init.OwnAddress2     = 0;
    hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c1.Init.NoStretchMode   = I2C_NOSTRETCH_DISABLE;
    HAL_I2C_Init(&hi2c1);
}

static void ADC1_Init(void)
{
    __HAL_RCC_ADC1_CLK_ENABLE();
    hadc1.Instance                   = ADC1;
    hadc1.Init.ScanConvMode          = ADC_SCAN_DISABLE;
    hadc1.Init.ContinuousConvMode    = DISABLE;
    hadc1.Init.DiscontinuousConvMode = DISABLE;
    hadc1.Init.ExternalTrigConv      = ADC_SOFTWARE_START;
    hadc1.Init.DataAlign             = ADC_DATAALIGN_RIGHT;
    hadc1.Init.NbrOfConversion       = 1;
    HAL_ADC_Init(&hadc1);
    HAL_ADCEx_Calibration_Start(&hadc1);
}

static uint16_t adc_read_avg(uint32_t channel, uint8_t samples)
{
    ADC_ChannelConfTypeDef cfg = {0};
    cfg.Channel      = channel;
    cfg.Rank         = ADC_REGULAR_RANK_1;
    cfg.SamplingTime = ADC_SAMPLETIME_71CYCLES_5;
    HAL_ADC_ConfigChannel(&hadc1, &cfg);

    uint32_t sum = 0;
    for (uint8_t i = 0; i < samples; i++) {
        HAL_ADC_Start(&hadc1);
        if (HAL_ADC_PollForConversion(&hadc1, 10) == HAL_OK) {
            sum += HAL_ADC_GetValue(&hadc1);
        }
        HAL_ADC_Stop(&hadc1);
    }
    return (uint16_t)(sum / samples);
}

/* ========================= MCP41010 Driver ================================= */
static void mcp41010_set_wiper(uint8_t wiper)
{
    uint16_t frame = (0x11U << 8) | wiper;
    HAL_GPIO_WritePin(POT_CS_PORT, POT_CS_PIN, GPIO_PIN_RESET);
    delay_us(1);
    for (int bit = 15; bit >= 0; bit--) {
        HAL_GPIO_WritePin(POT_SDI_PORT, POT_SDI_PIN,
                          ((frame >> bit) & 1U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
        delay_us(1);
        HAL_GPIO_WritePin(POT_CLK_PORT, POT_CLK_PIN, GPIO_PIN_SET);
        delay_us(1);
        HAL_GPIO_WritePin(POT_CLK_PORT, POT_CLK_PIN, GPIO_PIN_RESET);
        delay_us(1);
    }
    HAL_GPIO_WritePin(POT_CS_PORT, POT_CS_PIN, GPIO_PIN_SET);
}

static float mcp41010_rf_ohm(uint8_t wiper)
{
    return ((255.0f - (float)wiper) / 255.0f) * POT_MAX_OHM;
}

/* ========================== MCP4725 Driver ================================= */
static void mcp4725_write_fast(uint16_t code)
{
    if (!g_dac_addr) return;
    if (code > 4095U) code = 4095U;
    uint8_t tx[2] = { (uint8_t)((code >> 8) & 0x0FU), (uint8_t)(code & 0xFFU) };
    HAL_I2C_Master_Transmit(&hi2c1, (uint16_t)(g_dac_addr << 1), tx, 2, 10);
}

/* ========================== ADS1115 Driver ================================= */
static void ads1115_start_continuous(uint8_t mux_code)
{
    if (!g_ads_addr) return;
    uint16_t cfg = ((uint16_t)(mux_code & 0x07U) << 12) | 0x04E3U;
    uint8_t tx[3] = { 0x01U, (uint8_t)(cfg >> 8), (uint8_t)(cfg & 0xFFU) };
    HAL_I2C_Master_Transmit(&hi2c1, (uint16_t)(g_ads_addr << 1), tx, 3, 10);

    uint8_t ptr = 0x00U;
    HAL_I2C_Master_Transmit(&hi2c1, (uint16_t)(g_ads_addr << 1), &ptr, 1, 10);
}

static float ads1115_read_volts_fast(void)
{
    if (!g_ads_addr) return 0.0f;
    uint8_t rx[2] = {0, 0};
    if (HAL_I2C_Master_Receive(&hi2c1, (uint16_t)(g_ads_addr << 1), rx, 2, 10) != HAL_OK) {
        return 0.0f;
    }
    int16_t raw = (int16_t)(((uint16_t)rx[0] << 8) | rx[1]);
    return (float)raw * ADS_LSB_2V048;
}

static uint8_t i2c_probe_range(uint8_t first, uint8_t last, uint8_t preferred)
{
    if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(preferred << 1), 2, 10) == HAL_OK) {
        return preferred;
    }
    for (uint8_t a = first; a <= last; a++) {
        if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(a << 1), 2, 10) == HAL_OK) {
            return a;
        }
    }
    return 0;
}

/* ================== SSD1306 Driver with Dirty-Page Flush =================== */
static uint8_t oled_fb[128 * 8];
static uint8_t oled_fb_prev[128 * 8];

static void oled_cmd(uint8_t c)
{
    if (!g_oled_addr) return;
    uint8_t tx[2] = { 0x00U, c };
    HAL_I2C_Master_Transmit(&hi2c1, (uint16_t)(g_oled_addr << 1), tx, 2, 10);
}

static void oled_init(void)
{
    if (!g_oled_addr) return;
    static const uint8_t seq[] = {
        0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40,
        0x8D, 0x14, 0x20, 0x00, 0xA1, 0xC8, 0xDA, 0x12,
        0x81, 0xCF, 0xD9, 0xF1, 0xDB, 0x40, 0xA4, 0xA6, 0xAF
    };
    for (uint8_t i = 0; i < sizeof(seq); i++) oled_cmd(seq[i]);
    memset(oled_fb, 0x00, sizeof(oled_fb));
    memset(oled_fb_prev, 0xFF, sizeof(oled_fb_prev));
}

static void oled_clear(void)
{
    memset(oled_fb, 0, sizeof(oled_fb));
}

static void oled_pixel(int x, int y, bool on)
{
    if (x < 0 || x >= 128 || y < 0 || y >= 64) return;
    if (on) oled_fb[(y >> 3) * 128 + x] |=  (uint8_t)(1U << (y & 7));
    else    oled_fb[(y >> 3) * 128 + x] &= (uint8_t)~(1U << (y & 7));
}

static void oled_line(int x0, int y0, int x1, int y1)
{
    int dx = (x1 > x0) ? (x1 - x0) : (x0 - x1);
    int sx = (x0 < x1) ? 1 : -1;
    int dy = (y1 > y0) ? (y0 - y1) : (y1 - y0);
    int sy = (y0 < y1) ? 1 : -1;
    int err = dx + dy;
    for (;;) {
        oled_pixel(x0, y0, true);
        if (x0 == x1 && y0 == y1) break;
        int e2 = 2 * err;
        if (e2 >= dy) { err += dy; x0 += sx; }
        if (e2 <= dx) { err += dx; y0 += sy; }
    }
}

static void oled_rect(int x, int y, int w, int h)
{
    oled_line(x, y, x + w - 1, y);
    oled_line(x, y + h - 1, x + w - 1, y + h - 1);
    oled_line(x, y, x, y + h - 1);
    oled_line(x + w - 1, y, x + w - 1, y + h - 1);
}

static void oled_fill_rect(int x, int y, int w, int h, bool on)
{
    for (int j = y; j < y + h; j++)
        for (int i = x; i < x + w; i++)
            oled_pixel(i, j, on);
}

static void oled_flush(void)
{
    if (!g_oled_addr) return;
    for (uint8_t page = 0; page < 8; page++) {
        uint8_t *cur  = &oled_fb[page * 128];
        uint8_t *prev = &oled_fb_prev[page * 128];
        if (memcmp(cur, prev, 128) == 0) continue;

        oled_cmd((uint8_t)(0xB0U | page));
        oled_cmd(0x00U);
        oled_cmd(0x10U);
        for (uint8_t chunk = 0; chunk < 128; chunk += 32) {
            HAL_I2C_Mem_Write(&hi2c1, (uint16_t)(g_oled_addr << 1),
                              0x40U, I2C_MEMADD_SIZE_8BIT,
                              &cur[chunk], 32, 20);
        }
        memcpy(prev, cur, 128);
    }
}

static void glyph_lookup(char c, uint8_t col[5])
{
    if (c >= 'a' && c <= 'z') c = (char)(c - 'a' + 'A');
    memset(col, 0, 5);
    switch (c) {
        case '0': col[0]=0x3E; col[1]=0x51; col[2]=0x49; col[3]=0x45; col[4]=0x3E; break;
        case '1': col[0]=0x00; col[1]=0x42; col[2]=0x7F; col[3]=0x40; col[4]=0x00; break;
        case '2': col[0]=0x62; col[1]=0x51; col[2]=0x49; col[3]=0x49; col[4]=0x46; break;
        case '3': col[0]=0x22; col[1]=0x41; col[2]=0x49; col[3]=0x49; col[4]=0x36; break;
        case '4': col[0]=0x18; col[1]=0x14; col[2]=0x12; col[3]=0x7F; col[4]=0x10; break;
        case '5': col[0]=0x27; col[1]=0x45; col[2]=0x45; col[3]=0x45; col[4]=0x39; break;
        case '6': col[0]=0x3C; col[1]=0x4A; col[2]=0x49; col[3]=0x49; col[4]=0x30; break;
        case '7': col[0]=0x01; col[1]=0x71; col[2]=0x09; col[3]=0x05; col[4]=0x03; break;
        case '8': col[0]=0x36; col[1]=0x49; col[2]=0x49; col[3]=0x49; col[4]=0x36; break;
        case '9': col[0]=0x06; col[1]=0x49; col[2]=0x49; col[3]=0x29; col[4]=0x1E; break;
        case 'A': col[0]=0x7E; col[1]=0x11; col[2]=0x11; col[3]=0x11; col[4]=0x7E; break;
        case 'B': col[0]=0x7F; col[1]=0x49; col[2]=0x49; col[3]=0x49; col[4]=0x36; break;
        case 'C': col[0]=0x3E; col[1]=0x41; col[2]=0x41; col[3]=0x41; col[4]=0x22; break;
        case 'D': col[0]=0x7F; col[1]=0x41; col[2]=0x41; col[3]=0x22; col[4]=0x1C; break;
        case 'E': col[0]=0x7F; col[1]=0x49; col[2]=0x49; col[3]=0x49; col[4]=0x41; break;
        case 'F': col[0]=0x7F; col[1]=0x09; col[2]=0x09; col[3]=0x09; col[4]=0x01; break;
        case 'G': col[0]=0x3E; col[1]=0x41; col[2]=0x49; col[3]=0x49; col[4]=0x7A; break;
        case 'H': col[0]=0x7F; col[1]=0x08; col[2]=0x08; col[3]=0x08; col[4]=0x7F; break;
        case 'I': col[0]=0x00; col[1]=0x41; col[2]=0x7F; col[3]=0x41; col[4]=0x00; break;
        case 'J': col[0]=0x20; col[1]=0x40; col[2]=0x41; col[3]=0x3F; col[4]=0x01; break;
        case 'K': col[0]=0x7F; col[1]=0x08; col[2]=0x14; col[3]=0x22; col[4]=0x41; break;
        case 'L': col[0]=0x7F; col[1]=0x40; col[2]=0x40; col[3]=0x40; col[4]=0x40; break;
        case 'M': col[0]=0x7F; col[1]=0x02; col[2]=0x0C; col[3]=0x02; col[4]=0x7F; break;
        case 'N': col[0]=0x7F; col[1]=0x04; col[2]=0x08; col[3]=0x10; col[4]=0x7F; break;
        case 'O': col[0]=0x3E; col[1]=0x41; col[2]=0x41; col[3]=0x41; col[4]=0x3E; break;
        case 'P': col[0]=0x7F; col[1]=0x09; col[2]=0x09; col[3]=0x09; col[4]=0x06; break;
        case 'Q': col[0]=0x3E; col[1]=0x41; col[2]=0x51; col[3]=0x21; col[4]=0x5E; break;
        case 'R': col[0]=0x7F; col[1]=0x09; col[2]=0x19; col[3]=0x29; col[4]=0x46; break;
        case 'S': col[0]=0x46; col[1]=0x49; col[2]=0x49; col[3]=0x49; col[4]=0x31; break;
        case 'T': col[0]=0x01; col[1]=0x01; col[2]=0x7F; col[3]=0x01; col[4]=0x01; break;
        case 'U': col[0]=0x3F; col[1]=0x40; col[2]=0x40; col[3]=0x40; col[4]=0x3F; break;
        case 'V': col[0]=0x1F; col[1]=0x20; col[2]=0x40; col[3]=0x20; col[4]=0x1F; break;
        case 'W': col[0]=0x3F; col[1]=0x40; col[2]=0x38; col[3]=0x40; col[4]=0x3F; break;
        case 'X': col[0]=0x63; col[1]=0x14; col[2]=0x08; col[3]=0x14; col[4]=0x63; break;
        case 'Y': col[0]=0x07; col[1]=0x08; col[2]=0x70; col[3]=0x08; col[4]=0x07; break;
        case 'Z': col[0]=0x61; col[1]=0x51; col[2]=0x49; col[3]=0x45; col[4]=0x43; break;
        case ':': col[2]=0x36; break;
        case '.': col[2]=0x60; break;
        case '-': col[1]=0x08; col[2]=0x08; col[3]=0x08; break;
        case '+': col[1]=0x08; col[2]=0x1C; col[3]=0x08; break;
        case '/': col[0]=0x20; col[1]=0x10; col[2]=0x08; col[3]=0x04; col[4]=0x02; break;
        case '\\':col[0]=0x02; col[1]=0x04; col[2]=0x08; col[3]=0x10; col[4]=0x20; break;
        case '|': col[2]=0x7F; break;
        case '!': col[2]=0x5F; break;
        case '%': col[0]=0x23; col[1]=0x13; col[2]=0x08; col[3]=0x64; col[4]=0x62; break;
        case '=': col[1]=0x14; col[2]=0x14; col[3]=0x14; break;
        default: break;
    }
}

static void oled_text_ex(int x, int y, const char *s, bool inv)
{
    uint8_t col[5];
    while (*s && x < 128) {
        glyph_lookup(*s++, col);
        for (int cx = 0; cx < 5; cx++) {
            for (int cy = 0; cy < 7; cy++) {
                if ((col[cx] >> cy) & 1U) oled_pixel(x + cx, y + cy, !inv);
            }
        }
        x += 6;
    }
}

static void oled_text(int x, int y, const char *s)
{
    oled_text_ex(x, y, s, false);
}

/* ==================== Interactive OLED Page Renderers ====================== */
static void draw_nyquist_box(const ScanResult_t *r, int count, int x0, int y0, int w, int h)
{
    oled_line(x0, y0, x0, y0 + h);
    oled_line(x0, y0 + h, x0 + w, y0 + h);
    if (count <= 0) return;

    float max_zr = 1.0f, max_zi = 1.0f;
    for (int i = 0; i < count; i++) {
        if (r->pts[i].z_real >= Z_OPEN_OHM) continue;
        if (r->pts[i].z_real     > max_zr) max_zr = r->pts[i].z_real;
        if (r->pts[i].z_imag_neg > max_zi) max_zi = r->pts[i].z_imag_neg;
    }
    float scale = (max_zr > max_zi) ? max_zr : max_zi;
    if (scale < 10.0f) scale = 10.0f;

    int prev_x = -1, prev_y = -1;
    for (int i = count - 1; i >= 0; i--) {
        if (r->pts[i].z_real >= Z_OPEN_OHM) continue;
        int px = x0 + 2 + (int)((r->pts[i].z_real     / scale) * (float)(w - 4));
        int py = y0 + h - 2 - (int)((r->pts[i].z_imag_neg / scale) * (float)(h - 5));
        oled_fill_rect(px - 1, py - 1, 3, 3, true);
        if (prev_x >= 0) oled_line(prev_x, prev_y, px, py);
        prev_x = px;
        prev_y = py;
    }
}

static void render_oled_progress(const ScanResult_t *r, uint8_t step, uint8_t total_steps,
                                 const char *stage, int pts_done)
{
    if (!g_oled_addr) return;
    static const char spin_chars[4] = { '-', '/', '|', '\\' };
    char spin_str[2] = { spin_chars[g_spin_idx++ & 3U], '\0' };

    oled_clear();
    oled_text(0, 0, "SCANNING");
    oled_text(54, 0, spin_str);
    oled_text(68, 0, stage);

    char st[6] = { (char)('0' + step), '/', (char)('0' + total_steps), '\0' };
    oled_text(108, 0, st);
    oled_line(0, 9, 127, 9);

    oled_text(6, 12, "LIVE NYQ");
    draw_nyquist_box(r, pts_done, 4, 21, 56, 30);

    char num[14];
    if (pts_done > 0) {
        int idx = pts_done - 1;
        oled_text(66, 14, "F:");
        fmt_fixed(num, (float)SWEEP_FREQ_HZ[idx], 0);
        oled_text(78, 14, num);
        oled_text(78 + (int)strlen(num) * 6, 14, "HZ");

        oled_text(66, 25, "Z:");
        fmt_ohm_short(num, r->pts[idx].z_mag);
        oled_text(78, 25, num);

        oled_text(66, 36, "P:");
        fmt_fixed(num, r->pts[idx].phase_deg, 1);
        oled_text(78, 36, num);

        oled_text(66, 46, "RF:");
        fmt_ohm_short(num, r->rf_ohm);
        oled_text(84, 46, num);
    } else {
        oled_text(66, 16, "T:");
        fmt_fixed(num, r->temp_c, 1);
        oled_text(78, 16, num);
        oled_text(66, 28, "TB:");
        fmt_fixed(num, r->turb_pct, 0);
        oled_text(84, 28, num);
        oled_text(84 + (int)strlen(num) * 6, 28, "%");
        oled_text(66, 40, "WAIT EIS");
    }

    oled_rect(2, 55, 124, 8);
    int fill_w = (int)(((uint32_t)step * 120U) / (uint32_t)total_steps);
    if (fill_w > 0) oled_fill_rect(4, 57, fill_w, 4, true);

    oled_flush();
}

static void render_oled_page1(const ScanResult_t *r)
{
    oled_text(0, 0, g_scan_paused ? "PAUSED" : "SPECTRA");
    oled_text(50, 0, g_ui_auto ? "A1/3" : "1/3");

    char sc[6];
    fmt_fixed(sc, (float)r->score, 0);
    strcat(sc, "%");
    oled_text(102, 0, sc);

    oled_fill_rect(0, 9, 128, 9, true);
    oled_text_ex(2, 10, r->verdict_short, true);

    oled_text(6, 21, "NYQ");
    if (r->eis_cls != CLS_OPEN && r->eis_cls != CLS_SHORT) {
        draw_nyquist_box(r, NUM_FREQS, 4, 29, 56, 32);
    } else {
        oled_rect(4, 29, 56, 32);
        oled_text(14, 41, "NO CELL");
    }

    char num[14];
    oled_text(66, 21, "Z:");
    fmt_ohm_short(num, r->z30_25c);
    oled_text(78, 21, num);

    oled_text(66, 30, "P:");
    fmt_fixed(num, r->phase30, 1);
    oled_text(78, 30, num);

    oled_text(66, 39, "T:");
    fmt_fixed(num, r->temp_c, 0);
    oled_text(78, 39, num);
    oled_text(78 + (int)strlen(num) * 6, 39, "C");

    oled_text(66, 48, "TB:");
    fmt_fixed(num, r->turb_pct, 0);
    oled_text(84, 48, num);
    oled_text(84 + (int)strlen(num) * 6, 48, "%");

    oled_text(66, 56, "E:");
    oled_text(78, 56, cls_tag2(r->eis_cls));
    oled_text(96, 56, "O:");
    oled_text(108, 56, cls_tag2(r->opt_cls));
}

static void render_oled_page2(const ScanResult_t *r)
{
    oled_text(0, 0, g_ui_auto ? "A2/3 RANDLES" : "2/3 RANDLES");
    char sc[6];
    fmt_fixed(sc, (float)r->score, 0);
    strcat(sc, "%");
    oled_text(102, 0, sc);
    oled_line(0, 9, 127, 9);

    char num[14];
    oled_text(0, 11, "RS:");
    fmt_ohm_short(num, r->rs_ohm);
    oled_text(18, 11, num);

    oled_text(62, 11, "RCT:");
    fmt_ohm_short(num, r->rct_ohm);
    oled_text(86, 11, num);

    oled_text(0, 20, "CDL:");
    fmt_fixed(num, r->cdl_nf, 0);
    oled_text(24, 20, num);
    oled_text(24 + (int)strlen(num) * 6, 20, "N");

    oled_text(68, 20, "RF:");
    fmt_ohm_short(num, r->rf_ohm);
    oled_text(86, 20, num);

    oled_line(0, 28, 127, 28);

    for (int i = 0; i < NUM_FREQS; i++) {
        int y = 30 + i * 8;
        fmt_fixed(num, (float)SWEEP_FREQ_HZ[i], 0);
        oled_text(0, y, num);
        oled_text(20, y, "H");

        fmt_ohm_short(num, r->pts[i].z_mag);
        oled_text(34, y, num);

        fmt_fixed(num, r->pts[i].phase_deg, 1);
        oled_text(84, y, num);
    }
}

static void draw_labeled_bar(int y, const char *lbl, float pct, float marker_pct)
{
    oled_text(0, y, lbl);
    int bx = 16, bw = 78;
    oled_rect(bx, y + 1, bw, 6);
    int fw = (int)((pct / 100.0f) * (float)(bw - 4));
    if (fw < 0) fw = 0;
    if (fw > bw - 4) fw = bw - 4;
    if (fw > 0) oled_fill_rect(bx + 2, y + 3, fw, 2, true);

    if (marker_pct > 0.0f) {
        int mx = bx + 2 + (int)((marker_pct / 100.0f) * (float)(bw - 4));
        oled_line(mx, y, mx, y + 7);
    }

    char num[8];
    fmt_fixed(num, pct, 0);
    strcat(num, "%");
    oled_text(98, y, num);
}

static void render_oled_page3(const ScanResult_t *r)
{
    oled_text(0, 0, g_ui_auto ? "A3/3 OPTICS" : "3/3 OPTICS");
    char sc[6];
    fmt_fixed(sc, (float)r->score, 0);
    strcat(sc, "%");
    oled_text(102, 0, sc);
    oled_line(0, 9, 127, 9);

    draw_labeled_bar(11, "R",  r->trans_r,  0.0f);
    draw_labeled_bar(20, "G",  r->trans_g,  0.0f);
    draw_labeled_bar(29, "B",  r->trans_b,  0.0f);
    draw_labeled_bar(38, "TB", r->turb_pct, TURB_TOXIC_PCT);

    char num[12];
    oled_text(0, 47, "T:");
    fmt_fixed(num, r->temp_c, 1);
    oled_text(12, 47, num);
    oled_text(42, 47, "C");

    oled_text(58, 47, "DK:");
    fmt_fixed(num, r->dark_v, 2);
    oled_text(76, 47, num);
    oled_text(106, 47, "V");

    oled_text(0, 56, "E:");
    oled_text(12, 56, cls_name(r->eis_cls));
    oled_text(64, 56, "O:");
    oled_text(76, 56, cls_name(r->opt_cls));
}

static void render_oled_active_page(const ScanResult_t *r)
{
    if (!g_oled_addr || !r->valid) return;
    oled_clear();
    if (g_ui_page == 0)      render_oled_page1(r);
    else if (g_ui_page == 1) render_oled_page2(r);
    else                     render_oled_page3(r);
    oled_flush();
    g_ui_dirty = false;
}

/* ==================== Interactive Command & Button Poll ==================== */
static void print_help_menu(void)
{
    uart_puts("\r\n[CMD] 1=Verdict/Nyq | 2=Randles/EIS | 3=Optics | A=Auto | N=Next\r\n");
    uart_puts("[CMD] P=Pause/Resume | S=Scan Now | C=Calibrate Auth | R=Reset Cal\r\n");
}

static void poll_interactive_inputs(ScanResult_t *r)
{
    uint8_t btn_now = (HAL_GPIO_ReadPin(BTN_PORT, BTN_PIN) == GPIO_PIN_SET) ? 1U : 0U;
    if (g_btn_prev == 1U && btn_now == 0U) {
        g_ui_auto  = false;
        g_ui_page  = (uint8_t)((g_ui_page + 1U) % 3U);
        g_ui_dirty = true;
        uart_puts("[UI] Button -> Page ");
        uart_put_int((int32_t)(g_ui_page + 1U));
        uart_puts("\r\n");
    }
    g_btn_prev = btn_now;

    while (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_RXNE) != RESET) {
        char ch = (char)(huart1.Instance->DR & 0xFFU);
        if (ch == '\r' || ch == '\n' || ch == ' ') continue;
        if (ch >= 'a' && ch <= 'z') ch = (char)(ch - 'a' + 'A');

        switch (ch) {
            case '1':
                g_ui_auto = false; g_ui_page = 0; g_ui_dirty = true;
                uart_puts("[UI] Locked Page 1 (Verdict + Nyquist)\r\n");
                break;
            case '2':
                g_ui_auto = false; g_ui_page = 1; g_ui_dirty = true;
                uart_puts("[UI] Locked Page 2 (Randles + EIS Table)\r\n");
                break;
            case '3':
                g_ui_auto = false; g_ui_page = 2; g_ui_dirty = true;
                uart_puts("[UI] Locked Page 3 (Optical Spectrum)\r\n");
                break;
            case 'A':
                g_ui_auto = true; g_ui_dirty = true;
                uart_puts("[UI] Auto-Cycle OLED Pages ON\r\n");
                break;
            case 'N':
                g_ui_page = (uint8_t)((g_ui_page + 1U) % 3U);
                g_ui_dirty = true;
                uart_puts("[UI] Next -> Page ");
                uart_put_int((int32_t)(g_ui_page + 1U));
                uart_puts("\r\n");
                break;
            case 'P':
                g_scan_paused = !g_scan_paused;
                g_ui_dirty = true;
                uart_puts(g_scan_paused ? "[UI] Scanning PAUSED (send P or S to resume)\r\n"
                                        : "[UI] Scanning RESUMED\r\n");
                break;
            case 'S':
                g_trigger_scan = true;
                uart_puts("[UI] Single Scan Triggered\r\n");
                break;
            case 'C':
                if (r->valid && r->z30_25c > Z_SHORT_OHM && r->z30_25c < Z_OPEN_OHM) {
                    g_z_auth_nominal = r->z30_25c;
                    g_z_toxic_max    = g_z_auth_nominal * 0.35f;
                    g_z_auth_max     = g_z_auth_nominal * 2.05f;
                    uart_puts("[CAL] Authentic Ref set to Z30=");
                    uart_put_fixed(g_z_auth_nominal, 1);
                    uart_puts(" Ohm\r\n");
                    g_trigger_scan = true;
                } else {
                    uart_puts("[CAL] Cannot calibrate on open/short probe\r\n");
                }
                break;
            case 'R':
                g_z_auth_nominal = Z_AUTH_DEFAULT_OHM;
                g_z_toxic_max    = 4000.0f;
                g_z_auth_max     = 25000.0f;
                uart_puts("[CAL] Reset to default baseline (12200 Ohm)\r\n");
                g_trigger_scan = true;
                break;
            case 'H':
            case '?':
                print_help_menu();
                break;
            default:
                break;
        }
    }
}

/* ==================== Optical & Thermal Measurement ======================== */
static void rgb_all_off(void)
{
    HAL_GPIO_WritePin(RGB_R_PORT, RGB_R_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(RGB_G_PORT, RGB_G_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(RGB_B_PORT, RGB_B_PIN, GPIO_PIN_RESET);
}

static float clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static void measure_optical_and_thermal(ScanResult_t *r)
{
    uint16_t raw_t = adc_read_avg(ADC_CHANNEL_2, 4);
    if (raw_t < 10) raw_t = 10;
    if (raw_t > 4085) raw_t = 4085;
    float r_ntc = NTC_PULLUP_OHM * ((float)raw_t / (4095.0f - (float)raw_t));
    float inv_t = (1.0f / 298.15f) + (my_logf(r_ntc / NTC_R25_OHM) / NTC_BETA_K);
    r->temp_c   = clampf((1.0f / inv_t) - 273.15f, -10.0f, 95.0f);

    uint16_t raw_tb = adc_read_avg(ADC_CHANNEL_1, 4);
    r->turb_pct     = clampf((1.0f - ((float)raw_tb / 4095.0f)) * 100.0f, 0.0f, 100.0f);

    rgb_all_off();
    HAL_Delay(2);
    r->dark_v = ((float)adc_read_avg(ADC_CHANNEL_0, 4) / 4095.0f) * MCU_VREF;

    HAL_GPIO_WritePin(RGB_R_PORT, RGB_R_PIN, GPIO_PIN_SET);
    HAL_Delay(2);
    float vr = ((float)adc_read_avg(ADC_CHANNEL_0, 4) / 4095.0f) * MCU_VREF;
    HAL_GPIO_WritePin(RGB_R_PORT, RGB_R_PIN, GPIO_PIN_RESET);

    HAL_GPIO_WritePin(RGB_G_PORT, RGB_G_PIN, GPIO_PIN_SET);
    HAL_Delay(2);
    float vg = ((float)adc_read_avg(ADC_CHANNEL_0, 4) / 4095.0f) * MCU_VREF;
    HAL_GPIO_WritePin(RGB_G_PORT, RGB_G_PIN, GPIO_PIN_RESET);

    HAL_GPIO_WritePin(RGB_B_PORT, RGB_B_PIN, GPIO_PIN_SET);
    HAL_Delay(2);
    float vb = ((float)adc_read_avg(ADC_CHANNEL_0, 4) / 4095.0f) * MCU_VREF;
    HAL_GPIO_WritePin(RGB_B_PORT, RGB_B_PIN, GPIO_PIN_RESET);

    r->trans_r = clampf(((vr - r->dark_v) / OPT_FULL_SPAN_V) * 100.0f, 1.0f, 100.0f);
    r->trans_g = clampf(((vg - r->dark_v) / OPT_FULL_SPAN_V) * 100.0f, 1.0f, 100.0f);
    r->trans_b = clampf(((vb - r->dark_v) / OPT_FULL_SPAN_V) * 100.0f, 1.0f, 100.0f);

    r->abs_r = -my_log10f(r->trans_r / 100.0f);
    r->abs_g = -my_log10f(r->trans_g / 100.0f);
    r->abs_b = -my_log10f(r->trans_b / 100.0f);
}

/* ==================== Matched-Pipeline Quadrature EIS ====================== */
static void dft_channel_sweep(uint8_t mux_code, uint8_t steps, uint16_t dt_us,
                              uint8_t meas_cycles, float *out_re, float *out_im)
{
    ads1115_start_continuous(mux_code);
    delay_us(1200);

    float sum_cos = 0.0f;
    float sum_sin = 0.0f;
    uint16_t total_cycles = (uint16_t)(1U + meas_cycles);
    float step_rad = (2.0f * PI_F) / (float)steps;

    uint16_t t_next = micros16();
    for (uint16_t cyc = 0; cyc < total_cycles; cyc++) {
        for (uint8_t k = 0; k < steps; k++) {
            float theta = step_rad * (float)k;
            float c = my_cosf(theta);
            float s = my_sinf(theta);

            int32_t code = (int32_t)DAC_MID_CODE + (int32_t)(c * (float)DAC_SWEEP_AMP);
            mcp4725_write_fast((uint16_t)code);

            t_next = (uint16_t)(t_next + dt_us);
            while ((int16_t)(micros16() - t_next) < 0) {
                __NOP();
            }

            float v = ads1115_read_volts_fast();
            if (cyc >= 1U) {
                sum_cos += v * c;
                sum_sin += v * s;
            }
        }
    }

    float norm = 2.0f / (float)((uint16_t)steps * (uint16_t)meas_cycles);
    *out_re =  sum_cos * norm;
    *out_im = -sum_sin * norm;
}

static bool eis_auto_gain(ScanResult_t *r)
{
    uint8_t w = 128;
    mcp41010_set_wiper(w);
    float rf = mcp41010_rf_ohm(w);

    mcp4725_write_fast(DAC_MID_CODE + DAC_SWEEP_AMP);
    ads1115_start_continuous(0);
    HAL_Delay(2);
    float ve_hi = ads1115_read_volts_fast();
    ads1115_start_continuous(3);
    HAL_Delay(2);
    float vt_hi = ads1115_read_volts_fast();

    mcp4725_write_fast(DAC_MID_CODE - DAC_SWEEP_AMP);
    ads1115_start_continuous(0);
    HAL_Delay(2);
    float ve_lo = ads1115_read_volts_fast();
    ads1115_start_continuous(3);
    HAL_Delay(2);
    float vt_lo = ads1115_read_volts_fast();

    mcp4725_write_fast(DAC_MID_CODE);

    float dve = my_fabsf(ve_hi - ve_lo);
    float dvt = my_fabsf(vt_hi - vt_lo);

    if (dve < 0.05f) {
        dve = (2.0f * (float)DAC_SWEEP_AMP / 4095.0f) * MCU_VREF;
    }

    if (dvt < 0.0025f) {
        w = 15;
        mcp41010_set_wiper(w);
        rf = mcp41010_rf_ohm(w);
        mcp4725_write_fast(DAC_MID_CODE + DAC_SWEEP_AMP);
        ads1115_start_continuous(3);
        HAL_Delay(2);
        vt_hi = ads1115_read_volts_fast();
        mcp4725_write_fast(DAC_MID_CODE - DAC_SWEEP_AMP);
        HAL_Delay(2);
        vt_lo = ads1115_read_volts_fast();
        mcp4725_write_fast(DAC_MID_CODE);
        dvt = my_fabsf(vt_hi - vt_lo);
    }

    r->wiper  = w;
    r->rf_ohm = rf;
    if (dvt < 0.002f) return false;

    float z_est = rf * (dve / dvt);
    if (z_est < 3500.0f)       w = 204;
    else if (z_est < 16000.0f) w = 128;
    else                       w = 15;

    mcp41010_set_wiper(w);
    r->wiper  = w;
    r->rf_ohm = mcp41010_rf_ohm(w);
    return true;
}

static void extract_randles(ScanResult_t *r)
{
    float sx = 0.0f, sy = 0.0f, sxx = 0.0f, sxy = 0.0f;
    int valid = 0;

    for (int i = 0; i < NUM_FREQS; i++) {
        float w = 2.0f * PI_F * (float)SWEEP_FREQ_HZ[i];
        float x = r->pts[i].z_imag_neg / w;
        float y = r->pts[i].z_real;
        if (x > 0.0f && y > 0.0f) {
            sx  += x;
            sy  += y;
            sxx += x * x;
            sxy += x * y;
            valid++;
        }
    }

    float denom = (float)valid * sxx - sx * sx;
    if (valid >= 2 && my_fabsf(denom) > 1e-6f) {
        float slope = ((float)valid * sxy - sx * sy) / denom;
        float rs    = (sy - slope * sx) / (float)valid;
        if (slope > 5.0f && rs >= 0.0f && rs < r->pts[0].z_real) {
            float tau = 1.0f / slope;
            float rct_sum = 0.0f;
            for (int i = 0; i < NUM_FREQS; i++) {
                float wt = 2.0f * PI_F * (float)SWEEP_FREQ_HZ[i] * tau;
                rct_sum += (r->pts[i].z_real - rs) * (1.0f + wt * wt);
            }
            float rct = rct_sum / (float)NUM_FREQS;
            if (rct > 10.0f) {
                r->rs_ohm  = rs;
                r->rct_ohm = rct;
                r->cdl_nf  = (tau / rct) * 1e9f;
                return;
            }
        }
    }

    r->rs_ohm  = r->pts[NUM_FREQS - 1].z_real;
    r->rct_ohm = (r->pts[0].z_real > r->rs_ohm) ? (r->pts[0].z_real - r->rs_ohm) : 0.0f;
    r->cdl_nf  = 0.0f;
}

static void measure_eis_sweep(ScanResult_t *r)
{
    static const char *freq_labels[NUM_FREQS] = { "30HZ", "60HZ", "100HZ", "150HZ" };

    render_oled_progress(r, 2, 6, "AGC", 0);
    bool probe_ok = eis_auto_gain(r);
    if (!probe_ok) {
        for (int i = 0; i < NUM_FREQS; i++) {
            r->pts[i].z_mag      = 999999.0f;
            r->pts[i].phase_deg  = 0.0f;
            r->pts[i].z_real     = 999999.0f;
            r->pts[i].z_imag_neg = 0.0f;
        }
        r->rs_ohm = 999999.0f; r->rct_ohm = 0.0f; r->cdl_nf = 0.0f;
        r->z30_25c = 999999.0f; r->phase30 = 0.0f;
        return;
    }

    for (int i = 0; i < NUM_FREQS; i++) {
        float re_exc = 0.0f, im_exc = 0.0f;
        float re_tia = 0.0f, im_tia = 0.0f;

        dft_channel_sweep(0, SWEEP_STEPS[i], SWEEP_DT_US[i], 1, &re_exc, &im_exc);
        dft_channel_sweep(3, SWEEP_STEPS[i], SWEEP_DT_US[i], 1, &re_tia, &im_tia);

        float denom = re_tia * re_tia + im_tia * im_tia;
        if (denom < 1e-10f) {
            r->pts[i].z_mag      = 999999.0f;
            r->pts[i].phase_deg  = 0.0f;
            r->pts[i].z_real     = 999999.0f;
            r->pts[i].z_imag_neg = 0.0f;
        } else {
            float zr = -r->rf_ohm * (re_exc * re_tia + im_exc * im_tia) / denom;
            float zi = -r->rf_ohm * (im_exc * re_tia - re_exc * im_tia) / denom;
            if (zr < 0.0f) { zr = -zr; zi = -zi; }

            float zmag  = my_sqrtf(zr * zr + zi * zi);
            float phase = my_atan2f(zi, zr) * (180.0f / PI_F);
            if (phase > 0.0f && phase < 2.0f) { phase = 0.0f; zi = 0.0f; }

            r->pts[i].z_mag      = zmag;
            r->pts[i].phase_deg  = phase;
            r->pts[i].z_real     = zr;
            r->pts[i].z_imag_neg = (zi < 0.0f) ? (-zi) : 0.0f;
        }

        render_oled_progress(r, (uint8_t)(3 + i), 6, freq_labels[i], i + 1);
        poll_interactive_inputs(r);
    }

    mcp4725_write_fast(DAC_MID_CODE);

    float t_factor = 1.0f + TEMP_COEFF_EIS * (r->temp_c - 25.0f);
    if (t_factor < 0.5f) t_factor = 0.5f;
    r->z30_25c = r->pts[0].z_mag * t_factor;
    r->phase30 = r->pts[0].phase_deg;

    extract_randles(r);
}

/* ==================== Multi-Domain Fusion & LEDs =========================== */
static void set_verdict_leds(bool grn, bool yel, bool red)
{
    HAL_GPIO_WritePin(LED_GRN_PORT, LED_GRN_PIN, grn ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED_YEL_PORT, LED_YEL_PIN, yel ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED_RED_PORT, LED_RED_PIN, red ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void classify_sample(ScanResult_t *r)
{
    if (r->z30_25c >= Z_OPEN_OHM)        r->eis_cls = CLS_OPEN;
    else if (r->z30_25c <= Z_SHORT_OHM)  r->eis_cls = CLS_SHORT;
    else if (r->z30_25c < g_z_toxic_max) r->eis_cls = CLS_TOXIC;
    else if (r->z30_25c <= g_z_auth_max) r->eis_cls = CLS_AUTH;
    else                                 r->eis_cls = CLS_DILUTED;

    float avg_rg  = 0.5f * (r->trans_r + r->trans_g);
    float avg_rgb = (r->trans_r + r->trans_g + r->trans_b) / 3.0f;

    if (r->turb_pct > TURB_TOXIC_PCT || avg_rg < RGB_TOXIC_PCT) {
        r->opt_cls = CLS_TOXIC;
    } else if (r->turb_pct < TURB_DILUTED_PCT && avg_rgb > RGB_DILUTED_PCT) {
        r->opt_cls = CLS_DILUTED;
    } else {
        r->opt_cls = CLS_AUTH;
    }

    if (r->eis_cls == CLS_OPEN) {
        r->verdict_long  = "PROBE OPEN / DRY";
        r->verdict_short = "PROBE OPEN / DRY";
        r->verdict_csv   = "PROBE_OPEN";
        r->score         = 0;
        set_verdict_leds(false, true, false);
    } else if (r->eis_cls == CLS_SHORT) {
        r->verdict_long  = "PROBE SHORT FAULT";
        r->verdict_short = "PROBE SHORT!";
        r->verdict_csv   = "PROBE_SHORT";
        r->score         = 0;
        set_verdict_leds(false, false, true);
    } else if (r->eis_cls == CLS_TOXIC) {
        r->verdict_long  = "TOXIC ADULTERANT";
        r->verdict_short = "TOXIC ADULTERANT";
        r->verdict_csv   = "TOXIC";
        r->score         = (r->opt_cls == CLS_TOXIC) ? 10 : 18;
        set_verdict_leds(false, false, true);
    } else if (r->eis_cls == CLS_AUTH && r->opt_cls == CLS_AUTH) {
        float dev = my_fabsf(r->z30_25c - g_z_auth_nominal) / g_z_auth_nominal;
        int sc = (int)(98.0f - dev * 25.0f - (r->turb_pct > 45.0f ? (r->turb_pct - 45.0f) * 0.4f : 0.0f));
        if (sc < 80) sc = 80;
        if (sc > 99) sc = 99;
        r->verdict_long  = "AUTHENTIC";
        r->verdict_short = "AUTHENTIC";
        r->verdict_csv   = "AUTHENTIC";
        r->score         = sc;
        set_verdict_leds(true, false, false);
    } else if (r->eis_cls == CLS_DILUTED && r->opt_cls == CLS_DILUTED) {
        r->verdict_long  = "DILUTED SAMPLE";
        r->verdict_short = "DILUTED SAMPLE";
        r->verdict_csv   = "DILUTED";
        r->score         = 45;
        set_verdict_leds(false, true, false);
    } else {
        r->verdict_long  = "COUNTERFEIT / DOMAIN MISMATCH!";
        r->verdict_short = "COUNTERFEIT!";
        r->verdict_csv   = "COUNTERFEIT";
        r->score         = 30;
        set_verdict_leds(false, true, false);
    }
    r->valid = true;
}

/* ==================== Serial Telemetry Report ============================== */
static void print_report(const ScanResult_t *r)
{
    char buf[20];
    uart_puts("\r\n================ MULTI-DOMAIN SCAN #");
    uart_put_int((int32_t)g_scan_count);
    uart_puts(" ================\r\n");

    uart_puts("Temp=");     uart_put_fixed(r->temp_c, 1);
    uart_puts("C | Turb="); uart_put_fixed(r->turb_pct, 1);
    uart_puts("% | Dark="); uart_put_fixed(r->dark_v, 2);
    uart_puts("V\r\n");

    uart_puts("RGB Trans(%): R="); uart_put_fixed(r->trans_r, 1);
    uart_puts(" G=");              uart_put_fixed(r->trans_g, 1);
    uart_puts(" B=");              uart_put_fixed(r->trans_b, 1);
    uart_puts(" | Abs: R=");       uart_put_fixed(r->abs_r, 2);
    uart_puts(" G=");              uart_put_fixed(r->abs_g, 2);
    uart_puts(" B=");              uart_put_fixed(r->abs_b, 2);
    uart_puts("\r\n");

    uart_puts("Wiper="); uart_put_int(r->wiper);
    uart_puts("/255 (Rf="); uart_put_int((int32_t)(r->rf_ohm + 0.5f));
    uart_puts(" Ohm)\r\n");

    uart_puts("Freq   |Z|(Ohm)     Phase   Z_real   -Z_imag\r\n");
    for (int i = 0; i < NUM_FREQS; i++) {
        fmt_fixed(buf, (float)SWEEP_FREQ_HZ[i], 0); uart_put_pad(buf, 7);
        fmt_fixed(buf, r->pts[i].z_mag, 1);         uart_put_pad(buf, 13);
        fmt_fixed(buf, r->pts[i].phase_deg, 1);     uart_put_pad(buf, 8);
        fmt_fixed(buf, r->pts[i].z_real, 1);        uart_put_pad(buf, 9);
        fmt_fixed(buf, r->pts[i].z_imag_neg, 1);    uart_puts(buf);
        uart_puts("\r\n");
    }

    uart_puts("Randles: Rs=");    uart_put_int((int32_t)(r->rs_ohm + 0.5f));
    uart_puts(" Rct=");           uart_put_int((int32_t)(r->rct_ohm + 0.5f));
    uart_puts(" Cdl=");           uart_put_fixed(r->cdl_nf, 1);
    uart_puts("nF | |Z30|_25C="); uart_put_fixed(r->z30_25c, 1);
    uart_puts(" Ohm (Phase=");    uart_put_fixed(r->phase30, 1);
    uart_puts(" deg)\r\n");

    uart_puts("Class: EIS=");   uart_puts(cls_name(r->eis_cls));
    uart_puts(" OPT=");         uart_puts(cls_name(r->opt_cls));
    uart_puts(" -> VERDICT: "); uart_puts(r->verdict_long);
    uart_puts(" | Score=");     uart_put_int(r->score);
    uart_puts("%\r\n");

    uart_puts("DATA,");
    uart_put_fixed(r->pts[0].z_mag, 1); uart_puts(",");
    uart_put_fixed(r->pts[1].z_mag, 1); uart_puts(",");
    uart_put_fixed(r->pts[2].z_mag, 1); uart_puts(",");
    uart_put_fixed(r->pts[3].z_mag, 1); uart_puts(",");
    uart_put_int((int32_t)(r->rs_ohm + 0.5f));  uart_puts(",");
    uart_put_int((int32_t)(r->rct_ohm + 0.5f)); uart_puts(",");
    uart_put_fixed(r->cdl_nf, 1);   uart_puts(",");
    uart_put_fixed(r->trans_r, 1);  uart_puts(",");
    uart_put_fixed(r->trans_g, 1);  uart_puts(",");
    uart_put_fixed(r->trans_b, 1);  uart_puts(",");
    uart_put_fixed(r->turb_pct, 1); uart_puts(",");
    uart_put_fixed(r->temp_c, 1);   uart_puts(",");
    uart_puts(r->verdict_csv);      uart_puts(",");
    uart_put_int(r->score);
    uart_puts("\r\n");
}

/* =================== Interactive Dwell Between Scans ======================= */
static void interactive_dwell(ScanResult_t *r)
{
    uint8_t pages_to_show = g_ui_auto ? 3U : 1U;

    for (uint8_t step = 0; step < pages_to_show; step++) {
        if (g_ui_auto) {
            g_ui_page  = step;
            g_ui_dirty = true;
        }
        render_oled_active_page(r);

        uint32_t t0 = HAL_GetTick();
        while ((HAL_GetTick() - t0) < PAGE_DWELL_MS) {
            poll_interactive_inputs(r);
            if (g_ui_dirty) render_oled_active_page(r);
            if (g_trigger_scan) return;
            HAL_Delay(5);
        }
        if (!g_ui_auto) break;
    }

    while (g_scan_paused && !g_trigger_scan) {
        poll_interactive_inputs(r);
        if (g_ui_dirty) render_oled_active_page(r);
        HAL_Delay(5);
    }
}

/* =============================== Main ====================================== */
int main(void)
{
    HAL_Init();
    SystemClock_Config();
    GPIO_Init_All();
    TIM2_Init();
    USART1_Init();
    I2C1_Init();
    ADC1_Init();

    HAL_Delay(5);

    g_dac_addr  = i2c_probe_range(0x60, 0x63, MCP4725_ADDR_DEF);
    g_ads_addr  = i2c_probe_range(0x48, 0x4B, ADS1115_ADDR_DEF);
    g_oled_addr = i2c_probe_range(0x3C, 0x3D, SSD1306_ADDR_DEF);

    uart_puts("\r\n[BUS] PB6=SCL PB7=SDA | DAC=");
    if (g_dac_addr)  uart_put_hex8(g_dac_addr);  else uart_puts("NONE");
    uart_puts(" | ADS=");
    if (g_ads_addr)  uart_put_hex8(g_ads_addr);  else uart_puts("NONE");
    uart_puts(" | OLED=");
    if (g_oled_addr) uart_put_hex8(g_oled_addr); else uart_puts("NONE");
    uart_puts("\r\n");
    print_help_menu();

    mcp41010_set_wiper(128);
    mcp4725_write_fast(DAC_MID_CODE);

    if (g_oled_addr) {
        oled_init();
        oled_clear();
        oled_rect(0, 0, 128, 64);
        oled_text(16, 14, "SPECTRASENSE LAB");
        oled_text(16, 28, "MULTI-DOMAIN EIS");
        oled_text(19, 44, "READY TO SCAN!");
        oled_flush();
        HAL_Delay(30);
    }

    ScanResult_t scan;
    memset(&scan, 0, sizeof(scan));

    while (1) {
        g_trigger_scan = false;
        g_scan_count++;

        render_oled_progress(&scan, 1, 6, "OPTICS", 0);
        measure_optical_and_thermal(&scan);
        poll_interactive_inputs(&scan);

        measure_eis_sweep(&scan);
        classify_sample(&scan);
        print_report(&scan);

        interactive_dwell(&scan);
    }
}