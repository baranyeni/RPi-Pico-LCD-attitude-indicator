# Raspberry Pi Pico LCD Attitude Indicator

A Raspberry Pi Pico (RP2040)-based automotive attitude indicator. It
uses an MPU6050 to measure motion and an Adafruit Mahony AHRS filter to
estimate roll and pitch, then renders an artificial horizon on a
1.28-inch GC9A01 round TFT display.

The project also includes a TM1637 clock display, a DS1302 RTC module,
and a TATA startup GIF.

## Features

-   Real-time roll and pitch estimation from the MPU6050.
-   Mahony IMU sensor fusion (gyroscope + accelerometer).
-   Gyroscope bias calibration at startup and on demand.
-   Manual attitude zeroing with a push button.
-   Optimized 240 × 240 RGB565 renderer using fixed-point coordinate
    transforms.
-   Bilinear bitmap sampling and sparse fixed-overlay rendering.
-   TFT_eSPI DMA transfer when supported by the configured display
    driver.
-   TATA animated startup screen.
-   DS1302 real-time clock displayed on a TM1637 4-digit module.

The configured frame interval is 15 ms (about 66.7 FPS target). Actual
frame rate depends on rendering and transfer time.

## Hardware

-   Raspberry Pi Pico / RP2040
-   GC9A01 1.28-inch, 240 × 240 SPI round TFT
-   MPU6050 accelerometer and gyroscope
-   TM1637 4-digit display
-   DS1302 RTC module
-   Momentary push button for calibration/zeroing

## Pinout

All GPIO numbers below refer to the **RP2040 GPIO numbers**, not
physical header pin numbers.

### GC9A01 TFT

  Display pin     Raspberry Pi Pico GPIO   Pico physical pin
  ------------- ------------------------ -------------------
  VCC                           3V3(OUT)                  36
  GND                                GND                  38
  SCK / CLK                         GP18                  24
  MOSI / SDA                        GP19                  25
  CS                                GP17                  22
  DC                                GP20                  26
  RST                               GP21                  27
  BLK / LED                     3V3(OUT)                  36

MISO is not used. The BLK/LED connection depends on the specific display
breakout; check the module's documentation before wiring it directly to
3.3 V.

Configure the matching pins in the `TFT_eSPI` `User_Setup.h` (or
selected setup file):

``` cpp
#define GC9A01_DRIVER
#define TFT_WIDTH  240
#define TFT_HEIGHT 240

#define TFT_MISO  -1
#define TFT_MOSI  19
#define TFT_SCLK  18
#define TFT_CS    17
#define TFT_DC    20
#define TFT_RST   21

#define TFT_SPI_PORT 0
#define SPI_FREQUENCY 27000000
```

### MPU6050

  MPU6050 pin     Raspberry Pi Pico GPIO   Pico physical pin
  ------------- ------------------------ -------------------
  VCC                           3V3(OUT)                  36
  GND                                GND                  38
  SDA                                GP0                   1
  SCL                                GP1                   2
  AD0                GND / leave default                 ---

The sketch uses I2C address `0x68` and sets the I2C clock to 400 kHz.
The MPU6050 INT pin is not used.

### Calibration button

  Button connection   Pico connection
  ------------------- ------------------------
  One terminal        GP16 (physical pin 21)
  Other terminal      GND

The input uses `INPUT_PULLUP`; no external pull-up resistor is required.
Pressing the button starts gyroscope calibration and captures a new
roll/pitch zero reference.

### TM1637 display

  TM1637 pin     Raspberry Pi Pico GPIO   Pico physical pin
  ------------ ------------------------ -------------------
  VCC                          3V3(OUT)                  36
  GND                               GND                  38
  CLK                              GP14                  19
  DIO                              GP15                  20

### DS1302 RTC

  DS1302 pin     Raspberry Pi Pico GPIO   Pico physical pin
  ------------ ------------------------ -------------------
  VCC                          3V3(OUT)                  36
  GND                               GND                  38
  DAT / IO                          GP5                   7
  CLK                               GP6                   9
  CE / RST                          GP4                   6

The RTC library's `ThreeWire` constructor is initialized in DAT, CLK, CE
order.

## Calibration and zeroing

The sketch performs calibration during startup. The vehicle and sensor
must remain completely still throughout the process.

Press the GP16 button to repeat the process:

1.  The gyroscope is sampled 500 times to estimate X/Y/Z bias.
2.  The Mahony filter is restarted.
3.  The filter is allowed to settle while additional samples are
    collected.
4.  The measured roll and pitch are stored as the new zero reference.

For reliable zeroing, park the vehicle on the surface that should
represent level and keep it stationary while calibration runs. The
button action temporarily blocks the main loop while calibration is in
progress.

## Software requirements

Install the following libraries through the Arduino Library Manager:

-   TFT_eSPI
-   Adafruit MPU6050
-   Adafruit Unified Sensor
-   Adafruit AHRS
-   TM1637Display
-   Makuna Rtc
-   AnimatedGIF

Use an RP2040-compatible Arduino core and configure `TFT_eSPI` for the
GC9A01 display and the pinout above.

## Project files

Keep the sketch and its bitmap/GIF headers in the same Arduino sketch
folder:

``` text
pico_attitude_mpu6050_calibration/
├── pico_attitude_mpu6050_calibration.ino
├── attitude_layers_optimized.h
└── tata_gif.h
```

The `.ino` filename should match the sketch folder name. The two header
files are required at compile time.

## Uploading

1.  Open the sketch in Arduino IDE.
2.  Select the Raspberry Pi Pico / RP2040 board and the correct port.
3.  Confirm that the `TFT_eSPI` setup matches the wiring.
4.  Compile and upload.
5.  Keep the vehicle stationary during startup calibration.

## Notes

-   This is a hobbyist display project, not a certified aviation or
    vehicle safety instrument.
-   The MPU6050 is a low-cost IMU. Accelerometer readings are affected
    by vehicle acceleration and vibration; gyro bias and temperature
    drift can affect long-term accuracy.
-   Verify roll direction and pitch direction on the installed hardware
    before relying on the display. Sensor orientation and mounting
    direction affect the displayed axes.
-   Check the voltage requirements of each breakout board. Do not assume
    every module's VCC pin is 3.3 V tolerant.
