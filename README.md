# STM32 IMU, Altitude and Airspeed Sensor Board

Bare sensor drivers on an **STM32F407 Discovery** that read a 9-axis IMU, a barometric sensor, a pitot-tube
differential pressure sensor, a power monitor and a GPS, and print attitude, altitude and airspeed over UART.
Every sensor is driven directly by register reads and writes over I2C (or bit-banged GPIO for the pitot ADC);
no third-party sensor libraries are used.

Built in three steps. Each folder in [`firmware/`](firmware) is a complete STM32CubeIDE project.

| Step | Folder | CubeIDE project | Adds |
|---|---|---|---|
| 1 | [`01_sensor_logger`](firmware/01_sensor_logger) | `Sensor_veri` | IMU + BME280 + **INA226** power monitor + **GPS** (NMEA over USART3) |
| 2 | [`02_imu_altitude`](firmware/02_imu_altitude) | `imu_altitude_speed` | Trimmed to IMU + barometric altitude |
| 3 | [`03_imu_altitude_airspeed`](firmware/03_imu_altitude_airspeed) | `speed_altitude_imu` | **Pitot-tube airspeed** from a 24-bit differential pressure sensor |

## Hardware

| Part | Bus | Address / pins | Used for |
|---|---|---|---|
| STM32F407VG Discovery | | 168 MHz | MCU |
| ADXL345 accelerometer | I2C2 (PB10 SCL, PB11 SDA) | `0x53` | Roll and pitch |
| ITG3200 gyroscope | I2C2 | `0x68` | Angular rate (°/s) |
| HMC5883L magnetometer | I2C2 | `0x1E` | Heading (yaw) |
| BME280 | I2C2 | `0x76` | Temperature, pressure, humidity, altitude |
| INA226 + 0.1 Ω shunt (step 1) | I2C2 | `0x40` | Bus voltage, current, power |
| GPS module (step 1) | USART3 (PD8 TX, PD9 RX), 9600 baud | | Raw NMEA sentences |
| Pitot tube + 24-bit pressure ADC (step 3) | GPIO bit-bang: PB0 SCK, PB1 OUT | | Dynamic pressure → airspeed |
| Serial output | USART2 (PA2 TX, PA3 RX), 9600 baud | | `printf` telemetry |

## What the firmware computes

- **Roll / pitch** from the accelerometer: `roll = atan2(ay, az)`, `pitch = atan2(−ax, √(ay² + az²))`.
- **Yaw** from the magnetometer: `atan2(my, mx)`, wrapped to 0–360°.
- **Altitude** from BME280 pressure with the barometric formula
  `h = 44330 · (1 − (p / 1013.25 hPa)^0.1903)`. BME280 temperature, pressure and humidity are compensated with
  the factory calibration registers read at start-up.
- **Airspeed** (step 3): the pressure ADC is averaged 50 times at start-up to get a zero offset, then
  `q = (raw − offset) · scale` and `v = √(2q / ρ)` with ρ = 1.225 kg/m³, reported in m/s and knots.
- **Power** (step 1): INA226 averaging 16 samples; current = shunt voltage / 0.1 Ω, power = bus voltage × current.

Example output of step 3:

```text
MPS OFFSET: <zero reading>
R: <roll>  P: <pitch>  Y: <yaw>
ALT: <m>
AIRSPEED: <m/s>
IAS: <kt> | q: <Pa>
TEMP: <°C> | PRESS: <hPa> | HUM: <%> | ALT: <m>
```

## Building

1. Open STM32CubeIDE and choose *File → Import → Existing Projects into Workspace*.
2. Select one of the folders under `firmware/`.
3. Build and flash to the Discovery board over ST-LINK.
4. Open a serial terminal at **9600 baud** on USART2 (PA2/PA3) through a USB-UART adapter.

The `.ioc` file in each folder holds the CubeMX pin and clock configuration. HAL drivers are included so the
projects build without regenerating code.

## Limitations

These are prototypes; known gaps, in the order I would fix them:

- **No sensor fusion.** Roll and pitch come from the accelerometer only, so they are disturbed by any acceleration.
  The gyro is read but not integrated; a complementary or Kalman filter is the next step.
- **Yaw is not tilt-compensated** and the magnetometer is not hard/soft-iron calibrated.
- **Gyro offsets are declared but never measured** (they stay 0).
- **Airspeed scale (`MPS_SCALE`) is an assumed value**, not calibrated against a reference. Air density is fixed at
  sea-level standard.
- Altitude uses a fixed 1013.25 hPa reference instead of the local sea-level pressure.
- Step 1 reads the GPS with two back-to-back blocking `HAL_UART_Receive` calls, so every other character is lost,
  and a 3 s delay per loop limits the update rate. An interrupt or DMA ring buffer would fix both.

## License

MIT for the code written for this project ([LICENSE](LICENSE)). The STM32 HAL, CMSIS and USB Host files are
STMicroelectronics/Arm code under their own licences; see [NOTICE](NOTICE).
