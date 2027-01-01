# Sirami Smart Garden firmware

ESP8266 (NodeMCU LoLin V3) firmware for drip irrigation, controlled from the [Sirami dashboard](https://github.com/dzakwannajmi/sirami). The wiring diagram is in that repository.

## Pins

| Part | Pin |
|---|---|
| Soil moisture module | AO to A0, VCC to D7 |
| DHT11 | D5 |
| 16x2 I2C LCD (0x27) | SDA D2, SCL D1 |
| Relay IN2 (pump) | D6 |

The pump has its own 4x AA battery supply. D8 and D4 drive optional indicator LEDs.

## Build

Needs [PlatformIO](https://platformio.org).

```
cp include/secrets.h.example include/secrets.h   # then fill it in
pio run -t upload
pio device monitor
```

## Behaviour

- Manual mode: the pump follows the dashboard button, with no time limit, even if the soil sensor reads a fault.
- Automatic mode: the pump starts below the dry threshold (limited to 10-55%), stops at 60% or after 20 seconds, then waits 60 seconds. A soil sensor fault keeps it off.
- A soil sensor fault does not stop the reports: `soil_moisture` is sent as `null`, so temperature and air humidity still reach the dashboard.
- Without a server connection for 30 seconds, the board applies the automatic rules with a 35% threshold.

`DRY_RAW` and `WET_RAW` in `src/main.cpp` are placeholders. Calibrate them with your own soil probe.
