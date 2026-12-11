# AirSoftSpeed

An airsoft chronograph based on an ESP8285, an optical sensor input, and an
SSD1306 OLED. The firmware measures the time between sensor pulses and uses it
to calculate projectile speed.

![Device Photo](IMG_20240621_171736.jpg)
![Operation Principle](Operation.png)

[3D-printable parts](https://www.printables.com/model/987796-airsoft-chronometer)

## Connection guide

Connect the components with the board powered off. GPIO numbers below are the
firmware's pin numbers; board labels such as `D4` vary between ESP8285 boards.

| Component | Pin | ESP8285 connection |
| --- | --- | --- |
| Digital optical sensor | `OUT` / `DO` | GPIO12 |
| Digital optical sensor | `GND` | GND |
| Digital optical sensor | `VCC` | 3.3V, if supported by the sensor module |
| SSD1306 OLED | `SDA` | GPIO2 |
| SSD1306 OLED | `SCL` | GPIO14 |
| SSD1306 OLED | `GND` | GND |
| SSD1306 OLED | `VCC` | 3.3V |
| SSD1306 OLED | `RST` (if exposed) | GPIO4 |

Use a common ground. The sensor output must be a digital, active-low signal
that produces a falling edge when triggered, and its output voltage must not
exceed 3.3V. The OLED is configured for I2C address `0x3C`; its reset pin is
configured as GPIO4. If your display has no reset connection, check its
hardware behavior before changing the reset-pin configuration.

The firmware currently attaches **one interrupt input (GPIO12)**. It does not
read two separate sensor pins. For the speed calculation to represent a known
distance, the signal on GPIO12 must produce two falling-edge events as the
projectile crosses the measurement path, with the event spacing matching the
configured distance. The current distance is 0.068169 m (68.169 mm). Confirm
that your sensor arrangement produces those two events; otherwise the displayed
speed will not be valid.

## Working principle

1. A projectile triggers the optical sensor, causing a falling edge on GPIO12.
2. The interrupt handler records the edge time using `micros64()`. Edges less
   than 200 microseconds apart are ignored as debounce.
3. The firmware measures the time interval between accepted edges. It converts
   that interval to seconds and calculates speed as
   `distance / elapsed_time`, using the configured 0.068169 m distance.
4. The OLED shows speed, elapsed time, and estimated kinetic energy for 0.2 g
   and 0.3 g projectiles. The same readings are written to the serial port.

Speed is meaningful only after two valid falling-edge events have been
received. The distance constant (`LED_DISTANCE`) and debounce interval
(`debounceTime`) are defined in `AirSoftSpeed/src/main.cpp` and should match
your sensor geometry and signal behavior.

## Build and upload

The PlatformIO project is in `AirSoftSpeed/` and uses the `esp8285` environment.
Open that directory in PlatformIO, build, and upload to the board. The serial
monitor is configured for **9600 baud**. The SSD1306 library dependency is
declared in `AirSoftSpeed/platformio.ini`.
