# AeroPulse

ESP32-S3 desk aircraft tracker with a 64×64 HUB75 RGB matrix, OpenSky flight data, microSD aircraft metadata and an ES8311-based widebody notification chime.

## Local setup

1. Keep the original production ZIP outside the repository as your backup.
2. In `firmware/AeroPulse_Production`, copy `secrets.example.h` to `secrets.h`.
3. Copy the four credential values and six reference/search-region coordinates from your original production sketch into the new local header. Do not commit this header.
4. Open `firmware/AeroPulse_Production/AeroPulse_Production.ino` in Arduino IDE. Select the same ESP32-S3 board, flash/partition settings and library versions used for production. Those exact versions/settings still need to be recorded.
5. Verify/compile, then test on the original hardware before tagging the baseline.

## Dependencies

- Arduino-ESP32 core (WiFi, WiFiClientSecure, HTTPClient, SD_MMC, ESP_I2S, Wire)
- ArduinoJson
- ESP32 HUB75 MatrixPanel I2S DMA library
- ES8311 local driver (included)

The existing microSD card must contain aircraft_index.bin, type_database.bin, strings.bin, operator_index.bin and operator_strings.bin at its root. These files are intentionally not included in source control.

## Security and releases

The baseline preserves the original runtime logic. Existing OpenSky HTTP clients disable TLS certificate verification; fix this before production internet-based OTA. Do not publish firmware built with real credentials because compiled firmware still contains them. Future unattended updates should use device-local persistent configuration, authenticated HTTPS downloads, signed firmware, an OTA-compatible partition layout and rollback validation.

No CI or OTA code is included in this baseline.

## Route information

The optional route overview queries the public ADSBDB callsign endpoint for the
currently selected aircraft. The returned route is a mapping, not a confirmed
real-time flight plan. The combined flight overview shows the live ADS-B callsign, two IATA codes
with a small aircraft silhouette, abbreviated city names, an estimate indicator, and available aircraft
identity metadata. If either IATA code is missing, the existing identity-only
overview is used.
Unknown, ambiguous (multi-leg), or unavailable
routes fall back to the existing aircraft display. Route data is held only in a
bounded, expiring RAM cache, not stored on microSD or distributed with firmware.

Route lookup uses ESP-IDF HTTPS certificate-bundle verification and requires a
network-synchronized clock; if either is unavailable the feature fails closed.
The existing OpenSky polling and nearest-aircraft selection remain unchanged.

Data source: https://www.adsbdb.com/ (public API). Flight route data credited
to David Taylor (Edinburgh) and Jim Mason (Glasgow); no permission to redistribute
the route database is implied.
