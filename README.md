# ATU-10---ESP32
Automatic antenna tuner with LC combination that contains 10 capacitors 10 inductances 1 rear/forward relay for C

The newest FAST version with log tuning
Here is the accelerated version, `tuner_595_s_power_fast.ino` (562 lines). All pin assignments, libraries, and fixes from the previous version—along with the Slovak comments—have been retained; every optimization is marked with the comment `ZRÝCHLENIE` (ACCELERATION).

What has been accelerated (calculated based on the number of steps):

ADC measurement (~20× faster): Instead of taking 10 samples with a `delay(1)` (~10 ms), it performs 8 alternating FWD/REV readings spaced 20 µs apart, discards the highest and lowest samples, and averages the remaining 6 (~0.4–0.5 ms). In `setup()`, 12-bit resolution and 11 dB attenuation are explicitly configured.
Tuning (~80×–90× fewer steps): First, it checks the L=0, C=0 state in a single step (~10 ms if the antenna is already matched). It then scans a logarithmic "coarse grid"—{0, 4, 10, 22, 45, 90, 180, 340, 620, 1023}—for both switch positions (up to 200 steps; the C-value scan follows a "serpentine" path to minimize relay clicking; ~2.1 s). Finally, it performs fine-tuning by successively halving the step size (64 → 32 → 16 → 8 → 4 → 2 → 1) for both L and C (typically 25–60 steps; ~0.3–0.6 s). If the relay state has not changed, both the write operation and the 10 ms wait are skipped.
Total time: the worst-case scenario drops from the original 12,417 steps (~4 min 8 s) to approximately 285 steps (~3 s); with a typical antenna, this is around 0.5–1.5 s.
OLED and Bypass response: I2C runs at 400 kHz (~7 ms for a screen refresh, down from ~28 ms), the Bypass button is polled every 50 ms, and after each tuning cycle, the number of steps, the time in ms, and the resulting SWR/L/C values ​​are output to the Serial interface.

FIXED version
Key code fixes:
Tuning without RF and infinite retuning loops: Tuning now initiates only when a valid signal is detected (fwd ≥ 0.1 V). If the carrier signal is lost during the tuning process, the operation is safely aborted, and the relays revert to their previous state. If the antenna cannot be tuned to an SWR below 1.5, the auto-tuning function locks; it unlocks once the carrier signal disappears, or after 30 seconds if the SWR changes by more than 0.5.
Negative SWR: The reflection coefficient (rho) is constrained to the range 0.00–0.99 (resulting in a maximum SWR of 199), ensuring it never becomes negative and preventing premature termination of the search due to erroneous values.
Fine-tuning search: The search window center points (`centerL`, `centerC`) are fixed before the loop begins, ensuring they do not shift during the scanning process.
Dual-core synchronization: Shared variables, ADC1 access, and `shiftOut` operations are protected by a mutex (`hwMutex`). `vTaskSuspend`/`vTaskResume` have been replaced by safer task notifications (`xTaskNotifyGive`/`ulTaskNotifyTake`), and Core 0 is prevented from accessing the hardware while tuning is in progress.
Bypass and OLED: In Bypass mode, the display shows "0 uH / 0 pF" and "BYPASS"; disabling Bypass restores the last tuned state. Pressing the button during tuning immediately halts the process and waits for the button to be released. If an OLED display is missing, the program will not freeze in an infinite loop (`for(;;)`), but instead outputs a message to the Serial interface and continues operation. Furthermore, `updateOutputs()` is now called only once per step, rather than three times. Hardware note regarding GPIO34: the pin is set to INPUT (the ESP32 silicon lacks an internal pull-up), so an external 10 kΩ pull-up resistor connected to 3.3 V is required for the button; alternatively, move the connection to one of the GPIO25–GPIO33 pins.

## Repository files

- [`tuner_595_s_power_fast.ino`](tuner_595_s_power_fast.ino) — FAST Arduino sketch for ESP32
- [`ATUner.kicad_pro`](ATUner.kicad_pro), [`ATUner.kicad_sch`](ATUner.kicad_sch), [`ATUner.kicad_pcb`](ATUner.kicad_pcb) — KiCad project
- [`ATU schéma.pdf`](ATU%20sch%C3%A9ma.pdf) — schematic PDF
- [`esp32-periferie-schema.pdf`](esp32-periferie-schema.pdf) — ESP32 peripheral wiring
- [`esp32-algoritmus.pdf`](esp32-algoritmus.pdf) — tuning algorithm
- [`gerber.zip`](gerber.zip) — PCB manufacturing files
- [`OLED display render.gif`](OLED%20display%20render.gif) — OLED display render
