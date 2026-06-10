# Light-Controlled Servo (ESP32-S3)

A small ESP-IDF project: a light sensor (LDR) drives a servo. The brighter the
light, the larger the servo angle. Reads light → ADC → millivolts → servo pulse
width → PWM duty cycle, in a continuous super-loop.

## How it works

```
LDR (light) ──► ADC1_CH8 ──► calibration ──► SMA filter ──► map(mV → µs) ──► PWM duty ──► servo
```

1. **Read** the raw ADC value from the photoresistor (GPIO9 / ADC1 channel 8).
2. **Smooth** it with a Simple Moving Average (SMA) filter to remove noise.
3. **Calibrate** the smoothed raw value into millivolts (curve-fitting scheme).
4. **Map** the voltage range to a servo pulse width (500–2500 µs).
5. **Convert** the pulse width to a 12-bit PWM duty cycle and drive the servo via LEDC.
6. **Log** the values (throttled) and repeat every 20 ms.

## Hardware

| Component           | Connection                                               |
| ------------------- | -------------------------------------------------------- |
| MCU                 | Freenove ESP32-S3 WROOM                                  |
| Photoresistor (LDR) | voltage divider → **GPIO9** (ADC1_CH8)                   |
| Servo signal        | **GPIO14** (LEDC PWM, 50 Hz)                             |
| Servo power         | **external 6 V** (e.g. 4× AA), **not** the board's 3.3 V |

### LDR wiring (voltage divider)

```
   3.3V
    │
   [ LDR ]
    │
    ├────────► GPIO9  (ADC)
    │
   [ 10 kΩ ]
    │
   GND
```

### Servo wiring

```
  Signal (orange/white) ──► GPIO14
  V+     (red)           ──► external 6V
  GND    (brown/black)   ──► common GND (shared with ESP32)
```

## Build & flash

This is a [PlatformIO](https://platformio.org/) + ESP-IDF project.

```bash
pio run                 # build
pio run -t upload       # flash
pio device monitor      # serial monitor (115200 baud)
```

## Configuration

All tunables are `constexpr` constants at the top of [`src/main.cpp`](src/main.cpp):

| Constant                          | Default             | Description                                            |
| --------------------------------- | ------------------- | ------------------------------------------------------ |
| `SERVO_PIN`                       | `GPIO_NUM_14`       | Servo signal pin                                       |
| `SERVO_FREQ`                      | `50`                | PWM frequency (Hz) — standard for servos               |
| `SERVO_RESOLUTION`                | `LEDC_TIMER_12_BIT` | PWM duty resolution                                    |
| `SUPERLOOP_DELAY`                 | `20`                | Main loop period (ms)                                  |
| `SMA_WINDOW`                      | `16`                | Moving-average window size (larger = smoother, slower) |
| `LOG_INTERVAL_MS`                 | `500`               | How often logs are emitted                             |
| `SERVO_MIN_DEG` / `SERVO_MAX_DEG` | `10` / `170`        | Servo angle range (used for logging)                   |
| `SERVO_MIN_US` / `SERVO_MAX_US`   | `500` / `2500`      | Servo pulse-width range (µs)                           |
| `LIGHT_MIN_MV` / `LIGHT_MAX_MV`   | `50` / `3000`       | Light voltage range mapped to the servo                |

### Calibration tip

`LIGHT_MIN_MV` / `LIGHT_MAX_MV` should match what your circuit actually
produces. Watch the `voltage=... mV` log in your darkest and brightest
conditions, then set these constants to the observed extremes so the servo uses
its full range.

## Serial output

```
I (1200) Mini Project: raw=2103  filtered=2098  voltage=1502 mV
I (1200) Mini Project: deg=95  us=1500  duty=307
```

- `raw` — raw ADC reading
- `filtered` — after the SMA filter
- `voltage` — calibrated millivolts
- `deg` / `us` / `duty` — computed servo angle, pulse width, and PWM duty
