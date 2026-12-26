#pragma once

// Copy this file to secrets.h and replace the placeholders locally.
// Never commit secrets.h or firmware built with these real values.
const char* WIFI_SSID = "YOUR_WIFI_SSID";
const char* WIFI_PASSWORD = "YOUR_WIFI_PASSWORD";
const char* OPENSKY_CLIENT_ID = "YOUR_OPENSKY_CLIENT_ID";
const char* OPENSKY_CLIENT_SECRET = "YOUR_OPENSKY_CLIENT_SECRET";

// Example values only. Copy all six coordinates from your original sketch.
constexpr double HOME_LATITUDE = 0.0;
constexpr double HOME_LONGITUDE = 0.0;
constexpr double MIN_LATITUDE = -1.0;
constexpr double MAX_LATITUDE = 1.0;
constexpr double MIN_LONGITUDE = -1.0;
constexpr double MAX_LONGITUDE = 1.0;
