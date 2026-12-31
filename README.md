# Ultra-Low-Power Environmental Sensing Node
### Dual-path temperature sensing + tiered power characterization on STM32L4

**Platform:** NUCLEO-L4R5ZI (STM32L4R5ZITx) · **Toolchain:** Native macOS (arm-none-eabi-gcc, OpenOCD, st-link, Makefile) · **Status:** Core build complete, characterized on hardware · **Last updated:** 05 Aug 2026

---

## What this is

An ultra-low-power environmental sensing node that measures temperature **two ways** — a digital I²C BME280 and a discrete analog NTC thermistor into a 16-bit oversampled ADC — to characterize the tradeoff between an integrated digital sensor and a hand-built analog front end. The analog temperature reading is still unverified (see [Known limitations](#known-limitations-stated-not-hidden)); the BME280 is the trusted sensor.

The node runs a **tiered power state machine** (Stop 2 deep sleep with LPTIM periodic wake), captures samples in **DMA bursts**, and its per-tier current draw was **measured directly on the bench** with an explicit accounting of which figures are measured versus taken from the datasheet — then rolled into a duty-cycle model that projects battery life.

Built entirely on a native macOS toolchain (no VM, no USB passthrough layer) as an embedded/analog interview portfolio piece targeting semiconductor IDMs, ATE, and capital-equipment firms.

---

## Headline result

| Quantity | Value | How it was obtained |
|---|---|---|
| Active current (I_active) | **4.85 mA** | Sense-resistor method: 0.485 V across a measured 100 Ω, stable across 3 reads |
| Active window (t_active) | **151 ms** | Measured in firmware via `HAL_GetTick` delta, consistent over hundreds of cycles |
| Sleep interval (t_sleep) | **2.0 s** | LPTIM1 period, 65535 LSE ticks @ 32768 Hz |
| Stop 2 current (I_stop2) | **~1–5 µA** | Datasheet value — below the bench meter's floor (stated as a limitation, not measured) |
| Active duty cycle | **7.02 %** | 151 ms / (151 ms + 2000 ms) |
| Average current (I_avg) | **≈ 343 µA** | 0.0702 · 4850 µA + 0.9298 · ~3 µA |
| Projected CR2032 life | **≈ 27 days** | 220 mAh / 0.343 mA (analytic, ignores self-discharge) |

**The insight that matters:** the active window is only ~7 % of the time but accounts for **~99 % of the average current** (≈340 µA of 343 µA). Stop 2 current is a rounding error in the average. Two consequences fall out of that:

1. The meter's inability to resolve µA-level sleep current **doesn't materially affect** the battery-life estimate — nearly all the uncertainty lives in the active term, which was actually measured.
2. The real optimization lever is **shrinking the active window, not deepening sleep** — which is exactly why the burst-then-idle, Normal-mode DMA architecture was chosen over a continuous circular buffer.

---

## Table of contents

- [Build log, phase by phase](#build-log-phase-by-phase)
- [Confirmed hardware](#confirmed-hardware)
- [Engineering decisions and traps worth defending](#engineering-decisions-and-traps-worth-defending)
- [Known limitations](#known-limitations-stated-not-hidden)
- [Scoped as future work](#scoped-as-future-work-designed-deliberately-not-built)
- [Reproduce / flash](#reproduce--flash)
- [Interview framing](#interview-framing-quick-reference)

---

## Build log, phase by phase

### Phase 0 — Hardware procurement & ML track
Hardware ordered (~$52 total, all US-warehouse Amazon listings, no import exposure): a NUCLEO-L4R5ZI dev board (confirmed genuine via `st-info --probe` and silkscreen despite a mislabeled listing title), a BME280 module, a 3-pack of HC-SR501 PIR sensors, and a DIYables opto-isolated relay. In parallel, an occupancy-prediction ML track was scoped against the UCI Occupancy Detection dataset — a 2-input (temperature, humidity) Keras model, INT8-quantized via TF Lite for on-device deployment through X-CUBE-AI. The BME280's pressure channel was deliberately kept as a logged/display value rather than forced into the model as a third input the training dataset doesn't support. (This ML track is intentionally the lowest build priority — see [Scoped as future work](#scoped-as-future-work-designed-deliberately-not-built).)

### Phase 1 — Native macOS toolchain
Installed entirely via Homebrew (`gcc-arm-embedded`, `openocd`, `cmake`, `stlink`) plus STM32CubeMX and the X-CUBE-AI expansion pack from ST directly. Deliberate choice to avoid the Parallels/Windows-VM path used on an earlier ESP32 project, which caused recurring USB-passthrough failures. Versions verified: `arm-none-eabi-gcc` 15.2.1, `openocd` 0.12.0, `cmake` 4.4.0, `st-info` 1.8.0.

### Phase 2 — Hardware bring-up: detection, build, flash, debug
- **USB detection failure, diagnosed to hardware:** first connection found 0 ST-Link programmers with 0 USB devices enumerated at all — not a driver/permissions issue. Root-caused to a charge-only USB cable (no data lines); swapping cables fixed it immediately.
- **Correct project generation:** used CubeMX's Board Selector (not the generic MCU Selector) to pull in Nucleo-specific peripheral defaults for the exact board (NUCLEO-L4R5ZI / STM32L4R5ZITx, FW_L4 v1.18.2, Makefile toolchain).
- **Blink test caught two reference-design assumptions that didn't hold:** a `HAL_GPIP_TogglePin` typo, and a wrong LED pin — most generic examples assume `LD1` on `GPIOC`, but this board's own CubeMX output showed the onboard LEDs are actually on `GPIOB`. Fixed to `HAL_GPIO_TogglePin(GPIOB, LD2_Pin)`. Clean build, flash verified (`Flash written and verified! jolly good!`), LD2 confirmed blinking on hardware.
- **Full hardware debug session proven:** OpenOCD + GDB over real SWD — set a breakpoint in `main()`, hit it on physical hardware, single-stepped through real instruction execution, and read a live variable (`uwTick`) directly from target memory. Two transient issues (a stale ST-Link session from a prior flash, and GDB's pager eating the first typed command) were diagnosed and resolved along the way.

### Phase 3 — BME280 digital baseline
Brought up I2C1 on PB8/PB9 (resolving a CubeMX pin conflict with SDMMC1), confirmed the BME280 present and genuine at I2C address **0x77** (the alternate-address variant, not the more commonly documented 0x76) with chip ID **0x60**, and wrote a from-scratch driver directly against the Bosch datasheet using **integer-only compensation math** — no floating point in the sensor compensation path itself.

Three facts discovered here shaped every later phase:
1. The board's ST-Link virtual COM port is wired to **LPUART1 (PG7/PG8)**, not USART3 as most Nucleo-144 docs assume. `_write()` was retargeted to `&hlpuart1`, and CubeMX's nonsensical default LPUART1 config (209700 baud / 7-bit) was manually corrected to 115200 8N1 in a `USER CODE` block so the fix survives regeneration.
2. `ctrl_hum` (register 0xF2) must be written **before** `ctrl_meas` (register 0xF4) in `BME280_Init`, or humidity oversampling silently never latches — a real quirk of the BME280's register interface, easy to lose on refactor.
3. `-u _printf_float` must be present in `LDFLAGS` alongside `-specs=nano.specs`, or `%f` prints blank — a `nano.specs` opt-in limitation that needs re-checking after every CubeMX regen (which rewrites the Makefile).

**Dynamic validation (breath test), added later to fully close this phase:** with the board running normal tiered operation, breathing directly on the sensor drove RH from a ~48.3 % baseline to a **90.8 % peak**, with T rising 23.5 °C → 27.85 °C, then decaying smoothly back toward baseline (74.9 % RH ~20 cycles later) — a clean diffusion-recovery curve, not noise or a stuck reading. Pressure stayed flat throughout (991.6–991.9 hPa), confirming the excursion was a real physical event at the sensor and not electrical noise (a shared-die pressure sensor would show a step on a supply glitch). This became the trusted reference channel used throughout Phase 4/5 to sanity-check the analog front end.

### Phase 4 — Analog front end
Goal: buffer a discrete NTC thermistor divider through the on-chip OPAMP1 (follower mode) and read it via oversampled ADC, as a point of comparison against the BME280.

**Signal chain proven; analog temperature sensing not.** The OPAMP→ADC chain was validated end-to-end (sane raw codes, healthy ±30-count dither consistent with real oversampled noise, correct post-boot settling). The NTC leg did not behave as expected: a pinch test that produced a clean +4 °C spike on the adjacent BME280 produced **nothing** on the NTC leg, an off-circuit DMM reading came back ~93–97 kΩ and unstable, and a long ambient-drift capture moved in the *wrong direction* for this divider topology.

**Initial interpretation:** the NTC was expected to be ~10 kΩ, so the ~93–97 kΩ reading looked about 10× off and the sensing element was treated as faulty.

**What subsequent measurements supported:** a 100 kΩ bead and a poor header connection (see [Known limitations](#known-limitations-stated-not-hidden)). Analog temperature sensing stays unverified until that connection is fixed.

The driver ships with a datasheet-nominal `THERM_BETA = 3950` and a two-point calibration hook rather than a beta fitted to unreliable drift data. Its current `THERM_R0_OHMS`/`THERM_T0_KELVIN` anchor predates this finding and should not be treated as a calibration.

### Phase 5 — ADC + DMA burst capture
Replaced the single polled ADC read with a 64-sample DMA burst per cycle (Normal mode, Half Word alignment), computing burst statistics (mean, min, max, peak-to-peak) as a reusable noise-floor tool.

**Debugging path worth keeping for the record:** first flash produced a **100 % failure rate** (every burst timed out) with `main.c` itself already correct. Systematically ruled out: missing IRQ wiring (present and correct), missing `HAL_ADC_MspInit` DMA linkage (present), a timing-margin theory (computed the real worst-case burst duration from first principles — 64 samples × 256× oversampling × 260 ADC cycles ÷ 30 MHz ≈ 142 ms — and widened the timeout to 300 ms; still failed 100 % of the time, which itself ruled out a marginal-timing explanation, since a timing issue would show intermittent, not universal, failure). Added direct hardware-register diagnostics (DMA `CNDTR`, raw `DMA1->ISR`, raw `ADC1->ISR`) to the timeout branch. On the next flash/reset, bursts completed cleanly and stayed clean across further resets — most likely a transient ADC overrun (OVR) latch from an earlier failed attempt that cleared on reset, though never directly confirmed since the diagnostic path was never re-triggered. The diagnostic code was left in place, dormant, in case the fault ever recurs.

**Result:** consistent, working bursts (`Traw_mean=17563 min=17544 max=17580 pp=36 ...`), with peak-to-peak spread reliably in the 32–95 count range — a legitimate, reusable noise-floor figure carried into Phase 7.

### Phase 6a — Tiered power state machine (Stop 2 + LPTIM wake)
Replaced the naive `HAL_Delay(1000)` idle loop with a real two-tier state machine: `ST_SAMPLE` (full active window — burst capture, both sensor reads, one print) and `ST_SLEEP` (`HAL_PWREx_EnterSTOP2Mode`, core fully halted until an interrupt wakes it).

- **LPTIM1 clocked from LSE (32.768 kHz)** — deliberately, because LSE keeps running in Stop 2 while APB-bus-clocked timers freeze; picking the wrong clock source here would produce a board that sleeps and never wakes. Configured for a ~2.0 s wake period (`LPTIM_WAKE_PERIOD = 65535`, capped by the 16-bit ARR at DIV1 — a longer sleep would mean raising the prescaler).
- **Proof it's real Stop 2, not just idle:** after this milestone landed, plain `st-flash` started failing with `Failed to enter SWD mode` — the debug port powers down with the core in Stop 2. That failure mode appearing for the first time right after this change is itself independent proof deep sleep genuinely engaged. (Flash workaround from here on: `st-flash --connect-under-reset`.)
- **Clock teardown/restore across the boundary**, correctly handled: entering Stop 2 tears down the PLL and high-speed clocks (SysTick suspended first so it can't wake the core); on exit, SYSCLK falls back to MSI, so `SystemClock_Config()` must re-run before any timed work (printf baud timing, `HAL_GetTick`, the ADC clock) — understanding this sequence, not just calling the sleep API, is the real interview substance here.
- Active window measured at **151 ms** against a ~2.0 s sleep window — awake ~7 % of the time, asleep ~93 %, with comfortable margin under the 142 ms theoretical burst-only floor.
- **Scope call:** the original plan specified a four-tier machine with a second, asynchronous COMP1+DAC-threshold wake source (Phase 6b). Two-tier LPTIM-only is what's built and is the proven, documented thesis; COMP wake is scoped future work, pulled forward only if an analog-first employer (e.g. ADI) becomes the top target — noting the same async-clock trap that hit the ADC applies to COMP too, so its clock source needs checking before wiring.

### Phase 7 — Power characterization
Turned the working state machine into measured, defensible numbers using the **JP5 IDD jumper** to isolate MCU-only current from the rest of the board.

- **Sense-resistor method:** the DMM's in-line mA path proved unreliable at low current (unresolvable reading, significant burden voltage), so a **100 Ω resistor** was inserted in series and the voltage drop measured in clean DC-volts mode instead — `I = V/R` → **0.485 V / 100 Ω = 4.85 mA**, repeatable across three reads. (First attempt used a 10 kΩ resistor — wildly too large, would have browned out the board trying to drop ~80 V; corrected to the 10–100 Ω range appropriate for a few mA on 3.3 V.)
- **`t_active` measured directly in firmware** (`HAL_GetTick` delta) rather than estimated: 151 ms, stable across hundreds of cycles.
- **`I_stop2` reported honestly as a limitation, not measured:** across the 100 Ω sense resistor, a µA-level sleep current produces only µV — unreadable on a 2000-count DMM with no µA range. Reported as the datasheet figure (~1–5 µA) with the limitation stated explicitly, rather than fabricated. Per the headline insight, this doesn't move the average-current result.
- **Burden-voltage caveat documented, not hidden:** the 100 Ω resistor drops ~0.485 V, so the MCU saw ~2.8 V rather than the full 3.3 V rail during the active read — making 4.85 mA a stated lower bound at a reduced rail, not an unqualified number.
- Rolled into the duty-cycle model (`I_avg ≈ 343 µA`, ~27-day CR2032 life) and the headline 7 %-duty / 99 %-current insight above.
- Confirmed `HAL_DBGMCU_EnableDBGStopMode()` absent (would have kept SWD alive through Stop 2 and inflated the sleep-current figure) before taking any IDD reading.
- **GPIO hygiene closed out the phase's one remaining open item:** audited `MX_GPIO_Init()` and found one floating digital input — `USB_OverCurrent_Pin`, CubeMX-generated as a plain `GPIO_MODE_INPUT`. On battery power USB is never connected, so this pin floats with its Schmitt trigger live, a leakage risk. Fixed by re-asserting it to `GPIO_MODE_ANALOG` in the existing `USER CODE` block (same pattern already used for the NTC's PC1 pin), disabling the input buffer entirely. Verified on hardware post-fix: `t_active=151 ms` and clean `-> STOP2` / `<- wake` cycling held constant across hundreds of further cycles — the edit changed nothing functionally, only removed a leakage path.

---

## Confirmed hardware

| Part | Identity | Notes |
|---|---|---|
| MCU board | NUCLEO-L4R5ZI (STM32L4R5ZITx) | chipid 0x470, 2 MB flash, 640 KB SRAM. Confirmed genuine via `st-info --probe` and board silkscreen despite a mislabeled listing. |
| Digital sensor | BME280 (genuine) | I²C 0x77, chip ID 0x60. Driver validated both statically and dynamically (breath test). |
| Analog divider | 9910 Ω fixed + 100 kΩ NTC | Divider topology proven (3.0 V at tap, correct for 100k/10k from 3.3 V). NTC blocked on a connector-seating fault — see Known Limitations. |
| Actuator | DIYables opto-isolated relay + PN2222 | Reserved for future control-loop work (Phase 8). Low-voltage resistive heater only — mains kept out. |
| Bench meter | Dawson DDM640, 2000-count | No µA range (200 mA floor, ~100 µA resolution). Basis for the Phase 7 sense-resistor method. |
| PIR sensors | HiLetgo HC-SR501 (3-pack) | Procured Phase 0 for the ML/occupancy track; not yet integrated. |
| Also on hand | Elegoo kit, 2× ESP32-C3 Super Mini, 3× HLK-PM01 mains modules, assorted resistors (10 Ω–10 kΩ) | Not all used. No new hardware purchases beyond the Phase 0 order. |

---

## Engineering decisions and traps worth defending

- **ADC/analog async-clock hang.** CubeMX defaults async-clocked peripherals (ADC, and later relevant to COMP) to a PLLSAI1-sourced clock that `SystemClock_Config()` never enables — `HAL_ADC_Init()` hangs on boot with zero serial output. Diagnosed by isolation build + register inspection, no debugger needed. Fixed by forcing `ADC_CLOCK_SYNC_PCLK_DIV4` (runs off the already-up HCLK), applied in both the `.ioc` and `main.c` with a comment so it survives regen. Same trap flagged as relevant to any future COMP wiring (Phase 6b).
- **UART routing.** The ST-Link virtual COM port is on **LPUART1 (PG7/PG8)**, not USART3 as most Nucleo-144 references assume. `_write()` retargeted to `&hlpuart1`, manually re-initialized to 115200 8N1 in a `USER CODE` block after CubeMX generated a nonsensical 209700 baud / 7-bit default.
- **Normal-mode DMA is intentional, not incomplete.** Burst-then-idle single-shot DMA with a full-completion callback, not a continuous circular buffer — because the CPU has nothing useful to do with a continuous stream while the board spends most of its life asleep. The Phase 7 duty-cycle result backs this quantitatively: shrinking the active window matters far more than deepening sleep, which is exactly what this architecture optimizes for.
- **Stop 2 gates SWD — a bug that's actually proof of correctness.** Plain `st-flash` began failing with `Failed to enter SWD mode` only after Stop 2 landed; that failure mode is independent evidence the core is genuinely reaching deep sleep. Flash with `--connect-under-reset`. `HAL_DBGMCU_EnableDBGStopMode()` is deliberately absent so it doesn't inflate the sleep-current figure.
- **100% failure ≠ intermittent failure — a debugging-methodology point.** When the Phase 5 DMA burst failed every single time even after widening the timeout with margin, that ruled out a timing-margin explanation (which would show intermittent failure) and correctly redirected debugging toward hardware-register-level inspection instead of more timeout-tuning guesswork.
- **Sense-resistor current measurement.** When the meter's mA path proved unreliable at low current, a small known series resistor (10–100 Ω, **never** kΩ — a first attempt at 10 kΩ would have browned out the board) plus a clean DC-volts reading gave `I = V/R`. The burden-voltage caveat is stated in the writeup rather than hidden.
- **Pin mapping.** The Arduino "A4" header hole routes to **PC1 (ADC1_IN2)** on the Nucleo-144, not PA4 — mapped by checking the actual schematic before trusting a channel assignment.
- **GPIO hygiene pattern.** Any CubeMX-generated `GPIO_MODE_INPUT`/`NOPULL` pin that's functionally unused should be re-asserted to `GPIO_MODE_ANALOG` inside a `USER CODE` block — disables the input buffer (lowest-leakage state) and survives CubeMX regeneration. Used for both the NTC's PC1 pin and the unused USB over-current pin.
- **Don't fit a calibration constant to bad data.** When the Phase 4 NTC readings and thermal-drift direction didn't match expectations, the decision was to ship clearly-marked nominal placeholders rather than calibrate against data known to be unreliable — a more defensible engineering call than a silently-wrong "calibrated" number. Later measurements pointed to a poor header connection, so the data was not safe to calibrate against.

---

## Known limitations (stated, not hidden)

- **NTC analog path — deferred on a connector fault, not a design fault.** The divider is validated (3.0 V at the tap, correct topology for the 100 kΩ bead, clean ADC/OPAMP signal chain proven independently of the sensing element). The root cause, isolated to the pin-seating level with a multimeter, is a male-male jumper not making reliable contact in the Nucleo's Zio/Arduino female header — confirmed by a 3.0 V junction reading against only ~0.13–0.18 V actually reaching the board pin. Fix path: fatter-pin jumpers or a header-pin adapter, verified by meter before trusting any reading, then re-anchor `THERM_R0_OHMS`/`THERM_T0_KELVIN` for the 100 kΩ bead. Until then, analog temperature sensing is unverified. Fully decoupled from the power characterization and everything else on the critical path.
- **Stop 2 current is datasheet, not measured** — below the bench meter's floor (no µA range). Per the headline insight, this does not move the battery-life estimate materially.
- **VREF assumed 3.3 V nominal**, not independently measured — a direct VREF measurement would tighten every derived Phase 7 figure.
- **Steady-state current, not integrated energy.** The DMM gives steady-state current points, not a current-vs-time trace; a true energy-per-wake-cycle figure would need an integrating instrument (e.g. Nordic PPK2, Joulescope). The battery-life projection here is computed analytically from measured tier current × measured tier duration and is stated as such.

---

## Scoped as future work (designed, deliberately not built)

- **Comparator/DAC-threshold wake (Phase 6b)** — a second, asynchronous wake source on top of the periodic LPTIM wake. Deepens the analog story especially for ADI; pulled forward only if an analog-first employer becomes the priority target.
- **Control loop onto the relay/heater (Phase 8).**
- **On-device occupancy-prediction ML (Phase 0 track)** — training pipeline scoped (UCI Occupancy Detection dataset, 2-input Keras model, INT8 quantization via X-CUBE-AI) but not yet integrated onto the board. Ranked last in build priority as the weakest fit for the target companies (Tier-1 analog/mixed-signal IDMs and ATE care far more about the power/analog work above than an on-device classifier).

---

## Reproduce / flash

```
# Stop 2 gates SWD, so connect under reset:
st-flash --connect-under-reset --reset write build/ai_thermostat.bin 0x8000000
```

Serial: 115200 8N1 on the ST-Link VCP (LPUART1, not USART3). Expect clean `-> STOP2` / `<- wake` cycling with `t_active=151 ms` per cycle.

```
ls /dev/cu.usbmodem*                       # port name flips between sessions — check first
exec 3<>/dev/cu.usbmodemNNNNN
stty -f /dev/cu.usbmodemNNNNN 115200 raw -echo
cat <&3
```

---

## Interview framing (quick reference)

- **"Walk me through your power measurement."** JP5 isolates MCU-only current. Active and Stop 2 differ by 3–4 orders of magnitude, so they're measured separately. The DMM's mA path was unreliable at low current, so a 100 Ω sense resistor + Ohm's law was used instead, resolved cleanly in DC-volts mode. The average is a duty-cycle-weighted combination of measured tier current and measured tier duration.
- **"How do you know your readings are good?"** Peak-to-peak is logged per burst as a live noise-floor figure; `t_active` was measured in firmware rather than estimated; assumptions are stated explicitly (VREF nominal, β nominal, ~2.8 V rail under the sense resistor). Where the instrument genuinely couldn't resolve a value (Stop 2 µA), the datasheet figure is reported and labeled as such rather than fabricated.
- **"What would you optimize next?"** The duty-cycle math shows the active window sets ~99 % of the average current once sleep is in the µA range — so the lever is shrinking the active window (faster burst, fewer prints), not deepening sleep further. That's the direct rationale for the burst-then-idle Normal-mode DMA architecture over a free-running circular buffer.
- **"Walk me through your circular buffer."** There isn't one, by design — see the Normal-mode DMA decision above.
