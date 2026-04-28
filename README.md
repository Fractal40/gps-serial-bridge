# GPS Serial Bridge

ESP32-C3 firmware that bridges NMEA GPS data between UART, USB serial, and a TCP client.

## Features

- Reads GPS/NMEA data on `UART1`
- Mirrors NMEA lines to USB serial for debugging
- Serves a single TCP client on port `10110`
- Provides a web status/configuration page on port `80`
- Publishes BNO055 heading and attitude as NMEA-like sentences when detected
- Scans the I2C bus at boot and tries BNO055 addresses `0x28` and `0x29`

## Default Pin Mapping

- GPS UART RX: `GPIO20`
- GPS UART TX: `GPIO21`
- BNO055 SDA: `GPIO6`
- BNO055 SCL: `GPIO7`
- Status LED: `GPIO10`

Board-specific pin assignments live in `platformio.ini` under `build_flags`.

## Default Network Settings

- Hostname: `gps-serial-bridge`
- Fallback AP SSID: `GPS-Serial-Bridge`
- TCP port: `10110`
- Web UI: `http://<device-ip>/`

## Notes

- The firmware supports one TCP client at a time.
- On ESP32-C3, avoid using strapping pins like `GPIO8` and `GPIO9` for I2C unless you have a reason to.
