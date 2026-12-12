# ForestNode — sensor acquisition stage

This patch adds the BMP280, DHT22 and MQ135 acquisition drivers and integrates them into the current STM32CubeIDE project.

## Files in this patch

- `Core/Inc/bmp280.h` / `Core/Src/bmp280.c`: BMP280 I2C driver, factory calibration readout and Bosch floating-point compensation.
- `Core/Inc/dht22.h` / `Core/Src/dht22.c`: DHT22 single-wire driver using TIM4 as a 1 MHz microsecond timebase; open-drain start pulse, response/data timing, checksum and power-on/sample-rate guards.
- `Core/Inc/mq135.h` / `Core/Src/mq135.c`: MQ135 ADC oversampling, divider compensation and a 48-hour preheat elapsed indicator. It intentionally does not report ppm or AQI.
- `Core/Inc/sensor_manager.h` / `Core/Src/sensor_manager.c`: combined sensor initialisation and timestamped sample snapshot.
- `Core/Src/main.c`: runs the existing bus diagnostics once at startup, initialises the sensor manager and samples all three sensors every 2.2 seconds.

## Hardware assumptions used by the code

| Device | Interface / pin | Assumption |
|---|---|---|
| BMP280 | I2C1 PB8/PB9 | I2C address is the address discovered by the existing diagnostics (normally 0x76; 0x77 is also accepted). CSB is tied high and SDO low for 0x76. |
| DHT22 | PB10 | External 5.1 kΩ pull-up to 3.3 V. PB10 is switched between open-drain output-low and input. |
| MQ135 breakout | PA0 / ADC1_IN0 | AO reaches PA0 through a 10 kΩ top / 15 kΩ bottom divider. Divider ratio is 0.6. The ADC reference is assumed to be 3.3 V. |
| DHT timing | TIM4 | TIM4 must be running at 1 MHz with ARR = 65535 (one timer count = 1 µs). Current CubeMX configuration uses HSI16, APB1 divide-by-1 and PSC=15. |

The SPI1 bus, W25Q64 flash diagnostics, and nRF24L01 diagnostics are retained. Flash storage and RF transmission are not implemented in this stage; no flash erase/program command or RF packet transmission is performed by the new sensor-acquisition code.

## Sampling behaviour

- Sensor sampling interval: `SENSOR_SAMPLE_INTERVAL_MS` in `Core/Src/main.c`, currently 2200 ms.
- The 2.2-second interval honours the AM2302/DHT22 requirement for more than 2 seconds after power-up and at least 2 seconds between requests.
- BMP280 is triggered in forced mode (temperature x2, pressure x4) and read after a 20 ms conversion wait. Calibration values are read from registers 0x88–0x9F and compensated using the Bosch floating-point equations.
- MQ135 takes eight ADC samples per acquisition and reports averaged raw counts and voltage estimates. The module output voltage is reconstructed by dividing the ADC voltage by 0.6.
- MQ135 `preheat_complete` becomes 1 after 48 hours have elapsed since this firmware initialised its driver. It resets after an MCU reboot; it is a conservative timer, not a measurement of heater power or proof of gas-sensor calibration.

## Debug expressions

Add these expressions in STM32CubeIDE after resuming and then suspending the target:

```text
sensor_manager_init_status
sensor_manager_init_complete
sensor_manager_sample_status
sensor_sample_count
sensor_sample_fault_mask

forestnode_snapshot.timestamp_ms
forestnode_snapshot.sequence

forestnode_snapshot.bmp_status
forestnode_snapshot.bmp_valid
forestnode_snapshot.bmp.temperature_c
forestnode_snapshot.bmp.pressure_pa
forestnode_snapshot.bmp.pressure_hpa

forestnode_snapshot.dht_status
forestnode_snapshot.dht_valid
forestnode_snapshot.dht.temperature_c
forestnode_snapshot.dht.humidity_percent

forestnode_snapshot.mq135_status
forestnode_snapshot.mq135_valid
forestnode_snapshot.mq135.raw_average
forestnode_snapshot.mq135.raw_minimum
forestnode_snapshot.mq135.raw_maximum
forestnode_snapshot.mq135.adc_voltage_v
forestnode_snapshot.mq135.module_output_voltage_v
forestnode_snapshot.mq135.warmup_elapsed_ms
forestnode_snapshot.mq135.preheat_complete
```

`sensor_sample_fault_mask` bits: bit 0 = BMP280, bit 1 = DHT22, bit 2 = MQ135. `sensor_manager_sample_status` is HAL_OK only when all three acquisitions succeed; use the per-sensor status and valid fields to identify a partial sample.

`diagnostic_runs` now increments once during startup. `main_loop_heartbeat` increments continuously (the main loop includes a 10 ms delay).

## Install into the existing project

The source patch is laid out relative to the project root. The current `.cproject` already includes `Core` as a source root, so no project metadata or linker-script changes are required.

From the existing project directory:

```bash
cd ~/Documents/CubeMX/ForestNode
unzip -o ~/Downloads/ForestNode_Sensor_Stage2.zip -d .
```

Then in STM32CubeIDE:

1. Select the `ForestNode` project and press **F5** (Refresh).
2. Select **Project → Clean**.
3. Select **Project → Build Project**.
4. Start a fresh Debug session, resume the target, and let it run for at least 3 seconds before suspending to inspect the first sample.

Do not regenerate code from the `.ioc` after applying the patch unless needed. If you do regenerate, keep the changes inside the `USER CODE` sections and reapply the patch if CubeMX replaces `Core/Src/main.c`.

## Interpretation and limits

- BMP280 pressure is absolute station pressure. Converting it to altitude requires a sea-level reference pressure; this stage does not invent one.
- MQ135 readings are electrical measurements only. PPM/AQI conversion needs the exact sensing circuit/load resistance and sensor-specific calibration (including an R0 reference); the code does not fabricate these values.
- The MQ135 manufacturer's manual specifies more than 48 hours initial preheating. A new or unconditioned sensor should not be treated as calibrated during that period.
- The firmware is not yet storing sensor records in W25Q64 or transmitting them over nRF24L01. Those are the next integration stage after these measurements have been verified on the physical node.
