# SpectraSense 

**Multi-Domain Liquid Authenticity & Forensic Spectrometer (STM32F103RET6 + EIS + 3-Wavelength Optics + Web Serial Dashboard)**

![MCU](https://img.shields.io/badge/MCU-STM32F103RET6%20(Cortex--M3)-03234B?style=flat-square)
![Firmware](https://img.shields.io/badge/Firmware-Bare--Metal%20STM32%20HAL%20(Zero--libm)-007ACC?style=flat-square)
![Technique](https://img.shields.io/badge/Sensing-4--Freq%20EIS%20%2B%20RGB%20Optics%20%2B%20NTC-2E8B57?style=flat-square)
![Dashboard](https://img.shields.io/badge/Dashboard-Offline%20Web%20Serial%20HTML5-F7DF1E?style=flat-square)
![Status](https://img.shields.io/badge/Stage-EWsim%20Verified%20%E2%86%92%20PCB%20Next-FF8C00?style=flat-square)

---

## Table of Contents
1. [System Overview (Combined Architecture)](#1-system-overview-combined-architecture)
2. [Signal Flow Block Diagram](#2-signal-flow-block-diagram)
3. [Component-by-Component Engineering Breakdown](#3-component-by-component-engineering-breakdown)
4. [Pinout & Bus Address Map](#4-pinout--bus-address-map)
5. [Signal Processing & Mathematical Models](#5-signal-processing--mathematical-models)
6. [Multi-Domain Sensor Fusion & Fault Matrix](#6-multi-domain-sensor-fusion--fault-matrix)
7. [Firmware Architecture (`firmware/main.c`)](#7-firmware-architecture-firmwaremainc)
8. [Companion Web Serial Dashboard](#8-companion-web-serial-dashboard)
9. [Repository Structure](#9-repository-structure)
10. [Quick Start, Interactive Controls & Verification](#10-quick-start-interactive-controls--verification)
11. [Engineering Lessons & Physical PCB Roadmap](#11-engineering-lessons--physical-pcb-roadmap)

---

## 1. System Overview (Combined Architecture)

Single-sensor liquid testers are fundamentally easy to spoof. A colorimeter or RGB optical sensor can be fooled by matching dye concentration; a simple DC conductivity probe can be fooled by adding trace ionic salts to diluted liquid—and DC excitation rapidly polarizes electrodes and degrades readings.

**SpectraSense Lab** solves this by fusing **four orthogonal physical domains** on a single low-cost mixed-signal embedded platform built around an **STM32F103RET6**:

1. **Electrochemical Impedance Spectroscopy (EIS):** Sweeps a zero-DC-bias AC cosine excitation (`30 Hz`, `60 Hz`, `100 Hz`, `150 Hz`) across the liquid cell, dynamically auto-ranges the feedback gain, extracts complex impedance $Z(\omega) = Z_{\text{real}} + jZ_{\text{imag}}$ via matched-pipeline quadrature DFT, and fits the **Randles equivalent circuit parameters** ($R_s$, $R_{ct}$, $C_{dl}$).
2. **3-Wavelength Optical Spectrometry:** Sequentially pulses Red, Green, and Blue emitters through an optical cuvette, subtracts ambient dark current, and computes wavelength-specific transmittance (%) and Beer–Lambert absorbance.
3. **Nephelometric Turbidity Sensing:** Measures suspended particulate scattering to catch opaque adulterants or over-clarified dilutions.
4. **Thermal Compensation:** Measures liquid temperature via a `100 kΩ` NTC thermistor and normalizes electrical impedance back to a `25 °C` reference so ambient temperature shifts do not cause false rejections.

When all domains agree, the system computes a confidence score and drives a standalone **128×64 SSD1306 OLED** (displaying live Nyquist plots, Randles parameters, and optical bars), **status LEDs**, and **115200-baud USART1 telemetry** into an offline **Web Serial HTML dashboard**. When domains conflict—for example, a liquid that looks authentic optically but fails electrochemically, or vice versa—the fusion engine immediately flags **`COUNTERFEIT / DOMAIN MISMATCH!`** instead of issuing a false pass.

> **Project Status:** Currently verified end-to-end in **EWsim** mixed-signal circuit and firmware simulation (Stage 1 & Stage 2 complete). Stage 3 physical 2-layer PCB fabrication and real-liquid benchmarking are underway.

---

## 2. Signal Flow Block Diagram

```text
                       +-------------------------------------------+
                       |           STM32F103RET6 (64 MHz)          |
                       |   TIM2 (1 us) | ADC1 (12-bit) | HAL C     |
                       +----+-----------+-----------+---------+----+
                            |           |           |         |
               I2C1 (400kHz)|  SPI (BB) |  ADC1     | GPIO    | USART1 (115200)
               PB6/PB7      |  PA4/5/7  |  PA0/1/2  | PB/PC   | PA9/PA10
                            v           v           v         v
        +-------------------+---+  +----+-----+  +--+------+  +------------------+
        | MCP4725 (0x62)        |  | MCP41010 |  | Optics  |  | Local HMI & PC   |
        | 12-bit DAC            |  | 10k Pot  |  | PA0: PD |  | - SSD1306 (0x3C) |
        | 1.65V +/- 0.32V cos() |  | (A-W Rf) |  | PA1: TB |  | - LEDs (G/Y/R)   |
        +-----------+-----------+  +----+-----+  | PA2:NTC |  | - PB12 Page Btn  |
                    |                   |        | RGB LED |  | - Web Serial UI  |
                    v                   |        +---------+  +------------------+
        +-----------+-----------+       |
        | Liquid Cell (SW1-SW3) |       |  Auto-Gain Feedback (Rf)
        | Randles: Rs+(Rct||Cdl)|       |
        +-----------+-----------+       |
                    | i_cell(t)         |
                    v                   v
        +-----------+-------------------+---+
        | Transimpedance Amplifier (TIA)    |
        | Inverting Op-Amp @ VREF_1V65      |
        +-----------+-----------------------+
                    |
                    v  AIN0-AIN1 (Vexc - Vref) & AIN2-AIN3 (Vtia - Vref)
        +-----------+-----------------------+
        | ADS1115 (0x48) 16-bit Delta-Sigma |
        | 860 SPS Continuous Differential   |
        +-----------------------------------+
```

---

## 3. Component-by-Component Engineering Breakdown

### 3.1 Microcontroller Core — `STM32F103RET6`
* **Role:** Deterministic timing master, DSP/DFT computation engine, sensor fusion controller, display renderer, and telemetry host.
* **Clock Tree:** Configured to **64 MHz** from the internal `8 MHz` HSI (`HSI/2 → PLL ×16`, `APB1 = 32 MHz`, `TIM2 = 64 MHz`, `ADC1 = 10.67 MHz ≤ 14 MHz`), eliminating external crystal dependency while maintaining exact microsecond sweep timing.
* **Peripherals Used:** `TIM2` (`1 µs` free-running timer for DFT phase lock), `I2C1` (`400 kHz` Fast Mode), `ADC1` (single-conversion multi-channel polling with `71.5`-cycle sampling), `USART1` (`115200 8N1`), and bit-banged SPI GPIO.

### 3.2 Excitation Stage — `MCP4725` (12-Bit I2C DAC) + `VREF_1V65` Virtual Ground
* **Role:** Generates a low-distortion, zero-DC-offset sinusoidal excitation across the liquid under test.
* **Operation:** Because the entire analog front end operates on a single `+3.3 V` rail, a buffered `10 kΩ / 10 kΩ` resistor divider (decoupled with `100 nF`) establishes a low-impedance **`VREF_1V65` (`1.65 V`) virtual ground**. The `MCP4725` (`0x62`) outputs a `±400` LSB (`≈ ±0.32 V` peak) cosine wave centered at code `2048` (`1.65 V`) via 2-byte I2C Fast Mode writes.
* **Electrode Protection:** Between sweeps, the DAC parks strictly at `2048` (`0 V` differential across the cell) to prevent DC electrolysis and electrode fouling.

### 3.3 Electrochemical Cell Bank — Randles Equivalent Models (`SW1–SW3`)
* **Role:** Models the real electrochemical interface of three distinct liquid classes inside EWsim using the standard **Randles circuit** ($R_s$ in series with $R_{ct} \parallel C_{dl}$), where $R_s$ represents bulk solution resistance, $R_{ct}$ is charge-transfer resistance, and $C_{dl}$ is double-layer capacitance:
  * **`SW1` — Authentic Liquid:** $R_s = 2.2\text{ k}\Omega$, $R_{ct} = 10\text{ k}\Omega$, $C_{dl} = 100\text{ nF}$ ($\vert{}Z_{30}\vert{} \approx 12.2\text{ k}\Omega$).
  * **`SW2` — Diluted / Watered-Down Sample:** $R_s = 12\text{ k}\Omega$, $R_{ct} = 47\text{ k}\Omega$, $C_{dl} = 22\text{ nF}$ ($\vert{}Z_{30}\vert{} \approx 59.0\text{ k}\Omega$).
  * **`SW3` — Toxic / Ionic Adulterant:** $R_s = 470\ \Omega$, $R_{ct} = 2.2\text{ k}\Omega$, $C_{dl} = 2.2\ \mu\text{F}$ ($\vert{}Z_{30}\vert{} \approx 2.67\text{ k}\Omega$).
  * **Fault & Stress Modes:** Leaving all switches open tests `PROBE OPEN / DRY`; closing `SW1 + SW3` simultaneously simulates partial adulteration.

### 3.4 Transimpedance Amplifier (TIA) & Programmable Gain — `Op-Amp` + `MCP41010`
* **Role:** Converts small AC cell currents ($i_{\text{cell}} = V_{\text{exc}} / Z_{\text{cell}}$) into a clean, measurable voltage centered at `VREF_1V65` across a `> 20×` impedance range without clipping or losing ADC resolution.
* **Circuit Topology:** Inverting TIA with non-inverting input tied to `VREF_1V65`, inverting input tied to the liquid cell return electrode, and the **`MCP41010` (`10 kΩ`, 8-bit SPI digital potentiometer)** placed in the feedback loop wired as a rheostat across pins **`A` and `W`** (`W` shorted to `B`, pin `A` on op-amp output):
  $$R_f(\text{wiper}) = \frac{255 - \text{wiper}}{255} \times 10\text{ k}\Omega$$
* **Automatic Gain Control (AGC):** Before every frequency sweep, the firmware applies a differential `±step` excitation to estimate $\vert{}Z\vert{}$ and selects one of three optimal gain tiers:
  * **Toxic / Low-Z (`< 3.5 kΩ`):** `wiper = 204` ($R_f = 2000\ \Omega$) — prevents op-amp saturation.
  * **Authentic / Mid-Z (`3.5 kΩ – 16 kΩ`):** `wiper = 128` ($R_f = 4980\ \Omega$) — maximizes mid-band SNR.
  * **Diluted / High-Z (`> 16 kΩ`):** `wiper = 15` ($R_f = 9412\ \Omega$) — boosts weak microamp currents.
* **Op-Amp Note:** Modeled with `LM358` in EWsim; upgraded to a true **rail-to-rail I/O op-amp (`MCP6002` or `TLV2372`)** for physical `3.3 V` hardware to eliminate high-side output headroom clipping.

### 3.5 Precision Differential ADC — `ADS1115` (16-Bit Delta-Sigma, `0x48`)
* **Role:** Acquires both the excitation reference voltage and the TIA output voltage differentially with `62.5 µV/LSB` resolution (`±2.048 V` PGA range) at `860 SPS` continuous mode.
* **Channel Allocation:**
  * `AIN0 – AIN1`: Measures true excitation voltage across the cell ($V_{\text{exc}} - V_{\text{ref}}$), removing DAC amplitude tolerance and output impedance errors.
  * `AIN2 – AIN3`: Measures TIA response ($V_{\text{tia}} - V_{\text{ref}}$), directly proportional to cell current.

### 3.6 3-Wavelength Optical Cuvette — `RGB LED` + Photodiode Receiver (`PA0`)
* **Role:** Captures the liquid's color-absorption fingerprint independently of its electrical conductivity.
* **Operation:** Common-cathode RGB LED (`PB0`, `PB1`, `PB10` via `220 Ω` resistors) illuminates the sample one wavelength at a time (`8 ms` settling per channel). The photodiode voltage is digitized on `PA0` (`ADC1_CH0`, 8-sample average) after first recording ambient `Dark` voltage with all LEDs off (`6 ms` settle) for background subtraction.

### 3.7 Turbidity Channel — `10 kΩ` Analog Front-End (`PA1`)
* **Role:** Detects suspended particles, cloudiness, or emulsion breakdown.
* **Operation:** Digitized via `ADC1_CH1` (8-sample average) with inverted nephelometric mapping (`higher voltage = clearer transmission = lower turbidity %`), matching real analog IR turbidity sensors (`TSW-20M` / `SEN0189`). Readings `> 60%` trigger `OPT=TOXIC`; readings `< 15%` combined with high RGB transmittance trigger `OPT=DILUTED`.

### 3.8 Thermal Compensation Front-End — `100 kΩ` NTC Thermistor (`PA2`)
* **Role:** Tracks sample temperature so natural ionic mobility shifts (typically `~2%/°C` in aqueous electrolytes) do not drift authentic samples across classification boundaries.
* **Operation:** Forms a ratiometric voltage divider with a `100 kΩ` pull-up resistor to `+3.3 V`, read via `ADC1_CH2` and solved using the logarithmic Beta equation ($\beta = 3950\text{ K}$).

### 3.9 Local HMI — `SSD1306` OLED (`0x3C`), Verdict LEDs & `PB12` Button
* **SSD1306 128×64 OLED:** Driven by a compact, zero-library framebuffer driver (`1024 B` RAM) using **dirty-page I2C comparison** (only changed 128-byte horizontal pages are transmitted). Displays live scanning animations, real-time point-by-point Nyquist plotting, and 3 interactive data pages.
* **Verdict LEDs:** Immediate glanceable hardware indicators (`220 Ω` series resistors):
  * **Green (`PC4`):** `AUTHENTIC` (EIS + Optics match)
  * **Yellow (`PC5`):** `DILUTED`, `COUNTERFEIT / DOMAIN MISMATCH`, or `PROBE OPEN / DRY`
  * **Red (`PB11`):** `TOXIC ADULTERANT` or `PROBE SHORT FAULT`
* **Physical Page Button (`PB12`):** Optional active-LOW momentary switch (internal pull-up enabled) to cycle OLED pages locally without a serial terminal.

### 3.10 Power Conditioning & Shared I2C Bus
* **Power Rail:** `5 V` source stepped down via a `3.3 V` regulator with `10 µF` bulk decoupling supplying the STM32, I2C peripherals, op-amps, and optical/thermal dividers.
* **I2C Pull-Ups:** Single shared pair of `4.7 kΩ` pull-up resistors to `+3.3 V` on `PB6 (SCL)` and `PB7 (SDA)` servicing the `MCP4725`, `ADS1115`, and `SSD1306`.

---

## 4. Pinout & Bus Address Map

### STM32F103RET6 Pin Assignment

| Pin | Peripheral / Mode | Connected To | Function |
| :--- | :--- | :--- | :--- |
| `PA0` | `ADC1_IN0` (Analog) | Photodiode receiver | Optical dark + R/G/B transmittance |
| `PA1` | `ADC1_IN1` (Analog) | Turbidity pot / sensor | Sample turbidity (`0–100%`) |
| `PA2` | `ADC1_IN2` (Analog) | `100 kΩ` NTC divider | Sample temperature (`°C`) |
| `PA4` | `GPIO_Output` (PP) | `MCP41010 CS` | Digital pot chip select (active LOW) |
| `PA5` | `GPIO_Output` (PP) | `MCP41010 CLK` | Bit-banged SPI clock |
| `PA7` | `GPIO_Output` (PP) | `MCP41010 SDI` | Bit-banged SPI data out |
| `PA9` | `USART1_TX` (AF_PP) | Serial Terminal / USB-TTL RX | `115200 8N1` telemetry output |
| `PA10` | `USART1_RX` (Input) | Serial Terminal / USB-TTL TX | Interactive CLI command input |
| `PB0` | `GPIO_Output` (PP) | RGB LED (Red, via `220 Ω`) | Red optical channel (`~630 nm`) |
| `PB1` | `GPIO_Output` (PP) | RGB LED (Green, via `220 Ω`) | Green optical channel (`~525 nm`) |
| `PB10` | `GPIO_Output` (PP) | RGB LED (Blue, via `220 Ω`) | Blue optical channel (`~470 nm`) |
| `PB6` | `I2C1_SCL` (AF_OD) | Shared I2C Bus (`4.7 kΩ` PU) | `400 kHz` I2C clock |
| `PB7` | `I2C1_SDA` (AF_OD) | Shared I2C Bus (`4.7 kΩ` PU) | `400 kHz` I2C data |
| `PB11` | `GPIO_Output` (PP) | Red LED (via `220 Ω`) | Toxic / Short-circuit verdict |
| `PB12` | `GPIO_Input` (Pull-Up) | Optional Push Button → GND | Cycle OLED pages locally |
| `PC4` | `GPIO_Output` (PP) | Green LED (via `220 Ω`) | Authentic verdict |
| `PC5` | `GPIO_Output` (PP) | Yellow LED (via `220 Ω`) | Diluted / Mismatch / Open verdict |

### I2C1 Bus Devices (`PB6`/`PB7`)

| Device | Default 7-Bit Address | Auto-Probe Range | Role |
| :--- | :--- | :--- | :--- |
| **SSD1306 OLED** | `0x3C` | `0x3C – 0x3D` | Local interactive display |
| **ADS1115 ADC** | `0x48` | `0x48 – 0x4B` | 16-bit differential EIS acquisition |
| **MCP4725 DAC** | `0x62` | `0x60 – 0x63` | AC cosine excitation generator |

---

## 5. Signal Processing & Mathematical Models

### 5.1 Matched-Pipeline Quadrature DFT (Phase-Delay Cancellation)
Sampling over I2C introduces fixed time skew from DAC write latency, zero-order-hold phase lag, and ADS1115 conversion group delay. To eliminate this without external phase-calibration hardware, the firmware runs **two identically timed `TIM2` quadrature sweeps** at each frequency (`30`, `60`, `100`, `150 Hz`)—first on `AIN0–AIN1` ($V_{\text{exc}}$) and immediately after on `AIN2–AIN3` ($V_{\text{tia}}$)—with one warm-up cycle discarded before integration:

$$\text{Re}(V) = \frac{2}{N} \sum_{k=0}^{N-1} v[k]\cos(\theta_k), \qquad \text{Im}(V) = -\frac{2}{N} \sum_{k=0}^{N-1} v[k]\sin(\theta_k)$$

Because both channels experience the exact same pipeline phase lag $e^{-j\omega t_d}$, taking the complex ratio cancels the delay completely:

$$Z(\omega) = -R_f \frac{\tilde{V}_{\text{exc}}(\omega)}{\tilde{V}_{\text{tia}}(\omega)} = Z_{\text{real}}(\omega) + j Z_{\text{imag}}(\omega)$$

### 5.2 Closed-Form 4-Point Randles Parameter Extraction
For a Randles cell $Z(\omega) = R_s + \frac{R_{ct}}{1 + j\omega \tau}$ where $\tau = R_{ct} C_{dl}$, separating real and imaginary parts yields an exact linear identity:

$$Z_{\text{real}}(\omega) = R_s + \frac{1}{\tau}\left(\frac{-Z_{\text{imag}}(\omega)}{\omega}\right)$$

The firmware runs 4-point Ordinary Least Squares (OLS) regression across $x_i = \frac{-Z_{\text{imag}}(\omega_i)}{\omega_i}$ and $y_i = Z_{\text{real}}(\omega_i)$ to directly extract:
* **Solution Resistance ($R_s$):** $y$-intercept of the regression line.
* **Time Constant ($\tau$):** Inverse of the regression slope.
* **Charge-Transfer Resistance ($R_{ct}$):** Mean of $(Z_{\text{real}}(\omega_i) - R_s)(1 + \omega_i^2 \tau^2)$.
* **Double-Layer Capacitance ($C_{dl}$):** $\tau / R_{ct}$.

### 5.3 Thermal Normalization & Optical Absorbance
* **NTC Temperature:**
  $$T = \left(\frac{1}{298.15} + \frac{1}{\beta}\ln\frac{R_{\text{NTC}}}{R_{25}}\right)^{-1} - 273.15\ ^\circ\text{C}$$
* **25 °C Normalized Impedance:**
  $$|Z_{30}|_{25^\circ\text{C}} = |Z_{30}| \cdot \big(1 + 0.02\,(T - 25.0)\big)$$
* **Optical Transmittance & Beer–Lambert Absorbance:**
  $$T_\lambda(\%) = \text{clamp}\!\left(\frac{V_\lambda - V_{\text{dark}}}{V_{\text{span}}} \times 100,\ 1,\ 100\right), \qquad A_\lambda = -\log_{10}\!\left(\frac{T_\lambda}{100}\right)$$

---

## 6. Multi-Domain Sensor Fusion & Fault Matrix

### Single-Domain Thresholds
* **EIS Domain (`|Z30|_25C`):**
  * `≤ 100 Ω` → `SHORT`
  * `< 4.0 kΩ` → `TOXIC`
  * `4.0 kΩ – 25.0 kΩ` → `AUTH`
  * `25.0 kΩ – 180.0 kΩ` → `DILUTED`
  * `≥ 180.0 kΩ` → `OPEN`
* **Optical Domain (`Turbidity` & `RGB Transmittance`):**
  * `Turb > 60%` **or** `avg(R, G) < 20%` → `TOXIC`
  * `Turb < 15%` **and** `avg(R, G, B) > 75%` → `DILUTED`
  * Otherwise → `AUTH`

### Fusion Verdict Rules

| EIS Class | Optical Class | Final Verdict | Score | Active LED |
| :--- | :--- | :--- | :--- | :--- |
| `OPEN` | Any | **`PROBE OPEN / DRY`** | `0%` | Yellow (`PC5`) |
| `SHORT` | Any | **`PROBE SHORT FAULT`** | `0%` | Red (`PB11`) |
| `TOXIC` | Any *(safety-first override)* | **`TOXIC ADULTERANT`** | `10%–18%` | Red (`PB11`) |
| `AUTH` | `AUTH` | **`AUTHENTIC`** | `80%–99%` | Green (`PC4`) |
| `DILUTED` | `DILUTED` | **`DILUTED SAMPLE`** | `45%` | Yellow (`PC5`) |
| `AUTH` / `DILUTED` | Mismatch *(e.g., `OPT=TOXIC`)* | **`COUNTERFEIT / DOMAIN MISMATCH!`** | `30%` | Yellow (`PC5`) |

---

## 7. Firmware Architecture (`firmware/main.c`)

* **100% Self-Contained (`Zero-libm` & Zero External Drivers):** Includes custom high-accuracy `my_sqrtf`, `my_sinf`, `my_cosf`, `my_atan2f`, `my_logf`, and `my_log10f` implementations so the project builds cleanly on toolchains that omit `-lm` (such as EWsim's `arm-none-eabi-gcc` linker profile).
* **No `printf("%f")` Heap/Flash Overhead:** Custom fixed-point UART and OLED formatters eliminate `newlib-nano` float-formatting linker flags and keep RAM/Flash usage compact.
* **Interactive 3-Page OLED UI:**
  * **Live Scanning Screen:** Spinner, current stage (`OPTICS`, `AGC`, `30HZ`–`150HZ`), bottom progress bar, and real-time Nyquist points drawn as each frequency finishes.
  * **Page 1 — Verdict & Nyquist:** Inverted verdict header, authenticity score, live Nyquist curve, $|Z_{30}|$, phase, temperature, turbidity, and EIS/OPT status tags.
  * **Page 2 — Randles & EIS Table:** Extracted $R_s$, $R_{ct}$, $C_{dl}$, active $R_f$, and all 4 frequency rows (`|Z|` and phase).
  * **Page 3 — Optical Spectrum:** Visual R/G/B transmittance bars, turbidity bar with `60%` toxic threshold marker, temperature, dark voltage, and domain classes.
* **Live Reference Calibration:** Sending `C` over serial re-centers the authentic impedance baseline and scales the toxic/diluted boundaries dynamically around any reference sample.

---

## 8. Companion Web Serial Dashboard

`dashboard/spectrasense_dashboard.html` is a single-file, zero-dependency HTML5 application that runs completely offline in Chrome or Edge:

* **Dual Input Modes:** Stream live over USB-TTL (`115200` baud) from physical STM32 hardware via the **Web Serial API**, or paste `USART1` logs straight from EWsim's Serial Terminal via **Paste EWsim Log**.
* **Interactive Analytics:** High-DPI Canvas **Nyquist Plot** (with dashed fitted Randles semicircle and `4 kΩ – 25 kΩ` authentic reference band) and **Bode Plot** toggle, previous-scan ghost overlay, hover tooltips, RGB/turbidity gauges, and mirrored hardware LED indicators.
* **Export Tools:** One-click **CSV scan history export** and a built-in **1600×900 PNG Screenshot Studio** for documentation and presentations.

---

## 9. Repository Structure

```text
SpectraSense-Lab/
├── firmware/
│   └── main.c                         # Complete zero-libm STM32F103RET6 HAL firmware
├── dashboard/
│   └── spectrasense_dashboard.html    # Offline Web Serial & Nyquist/Bode dashboard
├── docs/
│   ├── schematic_ewsim.png            # Annotated EWsim mixed-signal schematic
│   ├── slide1_authentic.png           # Authentic scan dashboard & OLED capture
│   └── slide2_spoof_mismatch.png      # Multi-domain counterfeit mismatch capture
└── README.md
```

---

## 10. Quick Start, Interactive Controls & Verification

### Running in EWsim or STM32CubeIDE
1. Load `firmware/main.c` into your STM32F103RET6 project. *(For blank STM32CubeIDE projects without `stm32f1xx_it.c`, define `void SysTick_Handler(void) { HAL_IncTick(); }`.)*
2. On physical STM32 hardware, change `#define PAGE_DWELL_MS 220U` to `2000U` for a comfortable 2-second page cadence.
3. Open a Serial Terminal at **`115200` baud (8N1)** and confirm the boot banner detects all three I2C peripherals:
   ```text
   [BUS] PB6=SCL PB7=SDA | DAC=0x62 | ADS=0x48 | OLED=0x3C
   ```
4. Open `dashboard/spectrasense_dashboard.html` in Chrome/Edge to connect via Web Serial (physical hardware) or paste scan logs (EWsim).

### Interactive Serial Commands (`USART1`)

| Key | Action |
| :--- | :--- |
| `1` / `2` / `3` | Lock OLED on Page 1 (Verdict/Nyquist), Page 2 (Randles/EIS), or Page 3 (Optics) |
| `A` | Enable Auto-Cycle across all 3 OLED pages |
| `N` | Jump immediately to the next OLED page (same as `PB12` button) |
| `P` | Pause / Resume continuous scanning to inspect frozen pages |
| `S` | Trigger an immediate single scan |
| `C` / `R` | Calibrate current sample as Authentic reference / Reset to default (`12.2 kΩ`) |
| `H` | Print the interactive command menu |

### Verification Test Matrix

| Test Scenario | Switch / Sensor Setup | Expected `\|Z30\|_25C` | Expected Verdict & LED |
| :--- | :--- | :--- | :--- |
| **Authentic Liquid** | `SW1` closed, `Turb` `25%–50%`, `RGB` `~50%` | `~12.0 kΩ` (`Cdl ≈ 100 nF`) | **`AUTHENTIC`** · Green |
| **Diluted Sample** | `SW2` closed, `Turb < 15%`, `RGB > 75%` | `~58.5 kΩ` (`Cdl ≈ 22 nF`) | **`DILUTED SAMPLE`** · Yellow |
| **Toxic Adulterant** | `SW3` closed, any optical setting | `~2.67 kΩ` (`Cdl ≈ 2.2 µF`) | **`TOXIC ADULTERANT`** · Red |
| **Optical Spoof Catch** | `SW1` closed, raise `Turb > 60%` | `~12.0 kΩ` (`EIS=AUTH`, `OPT=TOXIC`) | **`COUNTERFEIT / DOMAIN MISMATCH!`** · Yellow |
| **Dry / Open Probe** | All switches open | `> 180 kΩ` (`EIS=OPEN`) | **`PROBE OPEN / DRY`** · Yellow |

---

## 11. Engineering Lessons & Physical PCB Roadmap

### Key Debugging Findings from Stage 1–2 Verification
* **Digital Potentiometer Wiper Polarity:** Wiring the `MCP41010` feedback across `W–B` while firmware computed $R_{AW}$ created an exact `4×` impedance underestimation (`3.05 kΩ` instead of `12.2 kΩ`) and `4×` $C_{dl}$ inflation at `wiper = 204`. Swapping pins `A` and `B` restored `|Z|` and `Cdl` to within `< 2%` of theoretical values.
* **I2C Bus Contention & Reset Hygiene:** Forcing a brief `I2C1` peripheral reset on boot clears the classic STM32F1 `BUSY` lockup erratum, and verifying unique `0x3C` addressing eliminates OLED ACK collisions.
* **Simulator vs. Hardware Timing:** Running EWsim's analog solver alongside high-frequency I2C updates creates severe wall-clock slowdown; dirty-page OLED flushing and `1 µs` `TIM2` pacing keep measurements mathematically accurate regardless of simulation speed.

### Next Milestone — Physical Hardware (Part 2)
- [ ] Replace `LM358` with true rail-to-rail op-amps (**`MCP6002`** or **`TLV2372`**) to prevent high-side clipping on a `3.3 V` single supply.
- [ ] Lay out a 2-layer PCB in **EasyEDA** with partitioned `AGND`/`DGND` star grounding and `0.1 µF` decoupling capacitors on every IC power pin.
- [ ] Fabricate a light-tight matte-black optical cuvette and fixed-geometry **316L stainless-steel / graphite dip probe**.
- [ ] Benchmark real-world liquid datasets (authentic vs. diluted vs. adulterated milk, honey, and beverages) using live `C`-key reference calibration.

---

## License

Released under the [MIT License](LICENSE).

**Author:** Rishabh Kumar — B.Tech Electronics & Communication Engineering