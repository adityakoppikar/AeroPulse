#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>
#include <SD_MMC.h>
#include <ESP_I2S.h>
#include <math.h>
#include <ctype.h>
#include <ESP32-HUB75-MatrixPanel-I2S-DMA.h>
#include "es8311.h"

// Private local configuration (copy secrets.example.h to secrets.h).
#include "secrets.h"


// =====================================================
// Timing
// =====================================================

constexpr unsigned long API_REFRESH_MS = 30000UL;
constexpr unsigned long PAGE_DURATION_MS = 4000UL;
constexpr unsigned long TOKEN_MARGIN_MS = 60000UL;

// =====================================================
// OpenSky endpoint
// =====================================================

const char* TOKEN_URL =
    "https://auth.opensky-network.org/auth/realms/"
    "opensky-network/protocol/openid-connect/token";

// =====================================================
// SD card pins
// =====================================================

#define BSP_SD_CLK  1
#define BSP_SD_CMD  44
#define BSP_SD_D0   17

constexpr size_t MAX_STRING_LENGTH = 128;

// =====================================================
// Wide-body AeroPulse signature chime
// =====================================================

// ES8311 codec control interface
constexpr int AUDIO_I2C_SDA = 47;
constexpr int AUDIO_I2C_SCL = 48;

// I2S audio interface
constexpr int AUDIO_I2S_BCLK = 43;
constexpr int AUDIO_I2S_LRC = 38;
constexpr int AUDIO_I2S_DOUT = 21;
constexpr int AUDIO_I2S_MCLK = 12;

// Onboard speaker power-amplifier enable
constexpr int AUDIO_PA_ENABLE = 11;

constexpr uint32_t AUDIO_SAMPLE_RATE = 16000;
constexpr int16_t CHIME_AMPLITUDE = 18000;
constexpr uint8_t CHIME_CODEC_VOLUME = 85;
constexpr uint32_t CHIME_GAP_MS = 60;
constexpr uint32_t CHIME_FADE_MS = 5;

// =====================================================
// RGB matrix configuration
// =====================================================

#define PANEL_RES_X 64
#define PANEL_RES_Y 64
#define PANEL_CHAIN 1

// Correct Waveshare ESP32-S3-RGB-Matrix mapping
#define R1_PIN   4
#define G1_PIN   5
#define B1_PIN   6

#define R2_PIN   7
#define G2_PIN   15
#define B2_PIN   16

#define A_PIN    18
#define B_PIN    8
#define C_PIN    3
#define D_PIN    42
#define E_PIN    9

#define LAT_PIN  40
#define OE_PIN   2
#define CLK_PIN  41

MatrixPanel_I2S_DMA* display = nullptr;

// =====================================================
// Binary database structures
// =====================================================

#pragma pack(push, 1)

struct CommonDatabaseHeader
{
    char magic[8];
    uint16_t formatVersion;
    uint16_t headerSize;
    uint32_t recordCount;
    uint16_t recordSize;
    uint16_t reserved;
    uint8_t padding[4];
};

struct AircraftRecord
{
    uint32_t icao24;
    uint32_t registrationOffset;
    uint16_t typeId;
    uint16_t reserved;
};

struct TypeRecord
{
    uint16_t typeId;
    uint8_t reserved0[2];
    uint32_t typecodeOffset;
    uint32_t displayNameOffset;
    uint32_t manufacturerOffset;
    uint32_t familyOffset;
    uint8_t wideBody;
    uint8_t engineCount;
    uint8_t reserved1[2];
};

struct OperatorRecord
{
    char icaoCode[3];
    uint8_t reserved0;
    char iataCode[2];
    uint8_t reserved1[2];
    uint32_t nameOffset;
    uint32_t telephonyOffset;
    uint32_t countryOffset;
};

struct StringTableHeader
{
    char magic[8];
    uint16_t formatVersion;
    uint16_t headerSize;
    uint32_t dataSize;
    uint32_t stringCount;
    uint8_t padding[4];
};

#pragma pack(pop)

static_assert(sizeof(CommonDatabaseHeader) == 24);
static_assert(sizeof(AircraftRecord) == 12);
static_assert(sizeof(TypeRecord) == 24);
static_assert(sizeof(OperatorRecord) == 20);
static_assert(sizeof(StringTableHeader) == 24);

// =====================================================
// Runtime aircraft object
// =====================================================

struct FlightWallAircraft
{
    bool available = false;
    bool databaseMatch = false;
    bool typeMatch = false;

    String icao24;
    String callsign;
    String country;

    char registration[MAX_STRING_LENGTH] = "";
    char typecode[MAX_STRING_LENGTH] = "";
    char model[MAX_STRING_LENGTH] = "";
    char manufacturer[MAX_STRING_LENGTH] = "";
    char family[MAX_STRING_LENGTH] = "";

    bool operatorMatch = false;
    char operatorIcao[4] = "";
    char operatorIata[3] = "";
    char operatorName[MAX_STRING_LENGTH] = "";
    char operatorTelephony[MAX_STRING_LENGTH] = "";
    char operatorCountry[MAX_STRING_LENGTH] = "";

    bool wideBody = false;
    uint8_t engineCount = 0;

    double latitude = 0.0;
    double longitude = 0.0;
    double distanceKm = 0.0;

    bool hasAltitude = false;
    double altitudeMetres = 0.0;

    bool hasVelocity = false;
    double velocityMps = 0.0;

    bool hasHeading = false;
    double headingDegrees = 0.0;

    bool hasVerticalRate = false;
    double verticalRateMps = 0.0;
};

// =====================================================
// Global state
// =====================================================

File aircraftFile;
File typeFile;
File stringsFile;
File operatorFile;
File operatorStringsFile;

CommonDatabaseHeader aircraftHeader;
CommonDatabaseHeader typeHeader;
CommonDatabaseHeader operatorHeader;
StringTableHeader stringsHeader;
StringTableHeader operatorStringsHeader;

FlightWallAircraft currentAircraft;

String accessToken;
unsigned long tokenExpiresAtMs = 0;

unsigned long lastApiRequestMs = 0;
unsigned long lastPageChangeMs = 0;

uint8_t currentPage = 0;

// Wide-body audio alert state
ES8311 audioCodec;
I2SClass audioI2S;
bool audioReady = false;
String lastAlertedWidebodyIcao;

// =====================================================
// Wide-body audio helpers
// =====================================================

void writeAudioSilence(uint32_t durationMs)
{
    if (!audioReady)
    {
        return;
    }

    constexpr size_t FRAMES_PER_BUFFER = 256;
    int16_t samples[FRAMES_PER_BUFFER * 2] = {};

    const uint32_t totalFrames =
        (AUDIO_SAMPLE_RATE * durationMs) / 1000UL;

    uint32_t writtenFrames = 0;

    while (writtenFrames < totalFrames)
    {
        const uint32_t remainingFrames =
            totalFrames - writtenFrames;

        const size_t framesThisTime =
            remainingFrames < FRAMES_PER_BUFFER
                ? static_cast<size_t>(remainingFrames)
                : FRAMES_PER_BUFFER;

        audioI2S.write(
            samples,
            framesThisTime * 2 * sizeof(int16_t)
        );

        writtenFrames += framesThisTime;
    }
}

void playAudioTone(
    float frequencyHz,
    uint32_t durationMs)
{
    if (!audioReady)
    {
        return;
    }

    constexpr size_t FRAMES_PER_BUFFER = 256;
    int16_t samples[FRAMES_PER_BUFFER * 2];

    const uint32_t totalFrames =
        (AUDIO_SAMPLE_RATE * durationMs) / 1000UL;

    const uint32_t fadeFrames =
        (AUDIO_SAMPLE_RATE * CHIME_FADE_MS) / 1000UL;

    uint32_t generatedFrames = 0;

    while (generatedFrames < totalFrames)
    {
        const uint32_t remainingFrames =
            totalFrames - generatedFrames;

        const size_t framesThisTime =
            remainingFrames < FRAMES_PER_BUFFER
                ? static_cast<size_t>(remainingFrames)
                : FRAMES_PER_BUFFER;

        for (size_t i = 0;
             i < framesThisTime;
             i++)
        {
            const uint32_t frame =
                generatedFrames + i;

            float envelope = 1.0f;

            if (fadeFrames > 0 && frame < fadeFrames)
            {
                envelope =
                    static_cast<float>(frame) /
                    static_cast<float>(fadeFrames);
            }
            else if (
                fadeFrames > 0 &&
                frame + fadeFrames > totalFrames)
            {
                envelope =
                    static_cast<float>(totalFrames - frame) /
                    static_cast<float>(fadeFrames);
            }

            const float phase =
                2.0f * PI * frequencyHz *
                static_cast<float>(frame) /
                static_cast<float>(AUDIO_SAMPLE_RATE);

            const int16_t sample =
                static_cast<int16_t>(
                    sinf(phase) *
                    CHIME_AMPLITUDE *
                    envelope
                );

            samples[i * 2] = sample;
            samples[i * 2 + 1] = sample;
        }

        audioI2S.write(
            samples,
            framesThisTime * 2 * sizeof(int16_t)
        );

        generatedFrames += framesThisTime;
    }
}

bool initializeAudio()
{
    pinMode(AUDIO_PA_ENABLE, OUTPUT);
    digitalWrite(AUDIO_PA_ENABLE, HIGH);

    if (!audioCodec.begin(
            AUDIO_I2C_SDA,
            AUDIO_I2C_SCL,
            400000))
    {
        digitalWrite(AUDIO_PA_ENABLE, LOW);

        Serial.println(
            "WARNING: ES8311 codec unavailable; "
            "AeroPulse will continue without audio."
        );

        return false;
    }

    audioCodec.setBitsPerSample(16);
    audioCodec.setVolume(CHIME_CODEC_VOLUME);

    audioI2S.setPins(
        AUDIO_I2S_BCLK,
        AUDIO_I2S_LRC,
        AUDIO_I2S_DOUT,
        -1,
        AUDIO_I2S_MCLK
    );

    if (!audioI2S.begin(
            I2S_MODE_STD,
            AUDIO_SAMPLE_RATE,
            I2S_DATA_BIT_WIDTH_16BIT,
            I2S_SLOT_MODE_STEREO))
    {
        digitalWrite(AUDIO_PA_ENABLE, LOW);

        Serial.println(
            "WARNING: I2S audio initialization failed; "
            "AeroPulse will continue without audio."
        );

        return false;
    }

    audioReady = true;

    Serial.println(
        "AeroPulse audio ready: ES8311 + I2S."
    );

    return true;
}

void playAeroPulseChime()
{
    if (!audioReady)
    {
        Serial.println(
            "Wide-body detected, but audio is unavailable."
        );

        return;
    }

    Serial.println(
        "WIDE-BODY ALERT: Playing AeroPulse chime."
    );

    playAudioTone(1200.0f, 120);
    writeAudioSilence(CHIME_GAP_MS);
    playAudioTone(1700.0f, 120);
    writeAudioSilence(CHIME_GAP_MS);
    playAudioTone(2300.0f, 250);
    writeAudioSilence(20);
}

void evaluateWidebodyAlert(
    const FlightWallAircraft& aircraft)
{
    const bool shouldAlert =
        aircraft.available &&
        aircraft.typeMatch &&
        aircraft.wideBody &&
        aircraft.icao24.length() > 0;

    if (!shouldAlert)
    {
        // Rearm after the selected aircraft is no longer
        // a known wide-body aircraft.
        lastAlertedWidebodyIcao = "";
        return;
    }

    if (aircraft.icao24 ==
        lastAlertedWidebodyIcao)
    {
        return;
    }

    lastAlertedWidebodyIcao =
        aircraft.icao24;

    Serial.printf(
        "Wide-body detected: %s | %s | %.1f km\n",
        aircraft.icao24.c_str(),
        aircraft.typecode[0]
            ? aircraft.typecode
            : "<unknown type>",
        aircraft.distanceKm
    );

    playAeroPulseChime();
}

// =====================================================
// Display helpers
// =====================================================

void printClipped(
    const char* text,
    size_t maxCharacters)
{
    if (text == nullptr)
    {
        return;
    }

    for (size_t i = 0;
         i < maxCharacters && text[i] != '\0';
         i++)
    {
        display->print(text[i]);
    }
}

void printClipped(
    const String& text,
    size_t maxCharacters)
{
    for (size_t i = 0;
         i < maxCharacters && i < text.length();
         i++)
    {
        display->print(text[i]);
    }
}

void drawSeparator(
    int y,
    uint16_t colour)
{
    display->drawFastHLine(
        0,
        y,
        PANEL_RES_X,
        colour
    );
}

String compactModelName(
    const char* manufacturer,
    const char* fullModel)
{
    String model =
        fullModel != nullptr
            ? String(fullModel)
            : "";

    String maker =
        manufacturer != nullptr
            ? String(manufacturer)
            : "";

    model.trim();
    maker.trim();

    // Example:
    // "Airbus A321 271NX" -> "A321 271NX"
    if (maker.length() > 0 &&
        model.startsWith(maker))
    {
        model.remove(0, maker.length());
        model.trim();
    }

    // Example:
    // "A321 271NX" -> "A321-271NX"
    model.replace(" ", "-");

    return model;
}

void drawAircraftIcon(
    int centerX,
    int centerY,
    uint16_t colour)
{
    // Nose
    display->drawPixel(
        centerX,
        centerY - 9,
        colour
    );

    // Fuselage
    display->drawFastVLine(
        centerX,
        centerY - 8,
        18,
        colour
    );

    // Main wings
    display->drawFastHLine(
        centerX - 9,
        centerY - 1,
        19,
        colour
    );

    display->drawFastHLine(
        centerX - 6,
        centerY - 2,
        13,
        colour
    );

    // Tailplane
    display->drawFastHLine(
        centerX - 4,
        centerY + 7,
        9,
        colour
    );

    // Wider fuselage
    display->drawFastVLine(
        centerX - 1,
        centerY - 5,
        11,
        colour
    );

    display->drawFastVLine(
        centerX + 1,
        centerY - 5,
        11,
        colour
    );
}

void drawStatusPage(
    const char* heading,
    const char* message)
{
    display->clearScreen();
    display->setTextWrap(false);
    display->setTextSize(1);

    const uint16_t cyan =
        display->color565(0, 220, 255);

    const uint16_t white =
        display->color565(255, 255, 255);

    const uint16_t grey =
        display->color565(80, 80, 80);

    display->setCursor(1, 1);
    display->setTextColor(cyan);
    printClipped(heading, 10);

    drawSeparator(11, grey);

    display->setCursor(1, 20);
    display->setTextColor(white);
    printClipped(message, 10);
}

// =====================================================
// Page 1: Aircraft identity
// =====================================================

void drawIdentityPage()
{
    display->clearScreen();
    display->setTextWrap(false);
    display->setTextSize(1);

    const uint16_t cyan =
        display->color565(0, 220, 255);

    const uint16_t yellow =
        display->color565(255, 220, 0);

    const uint16_t white =
        display->color565(255, 255, 255);

    const uint16_t orange =
        display->color565(255, 120, 0);

    const uint16_t grey =
        display->color565(80, 80, 80);

    drawAircraftIcon(
        9,
        11,
        cyan
    );

    // Callsign
    display->setCursor(21, 1);
    display->setTextColor(yellow);

    if (currentAircraft.callsign.length() > 0)
    {
        printClipped(
            currentAircraft.callsign,
            7
        );
    }
    else
    {
        display->print("UNKNOWN");
    }

    // Registration
    display->setCursor(21, 11);
    display->setTextColor(white);

    if (currentAircraft.registration[0])
    {
        printClipped(
            currentAircraft.registration,
            7
        );
    }
    else
    {
        display->print("NO REG");
    }

    // Typecode
    display->setCursor(21, 21);
    display->setTextColor(cyan);

    if (currentAircraft.typecode[0])
    {
        printClipped(
            currentAircraft.typecode,
            4
        );
    }
    else
    {
        display->print("----");
    }

    drawSeparator(
        31,
        grey
    );

    // Operator / airline
    display->setCursor(1, 35);
    display->setTextColor(orange);

    if (currentAircraft.operatorName[0])
    {
        printClipped(
            currentAircraft.operatorName,
            10
        );
    }
    else
    {
        display->print("OP UNKNOWN");
    }

    // Compact model
    String compactModel =
        compactModelName(
            currentAircraft.manufacturer,
            currentAircraft.model
        );

    display->setCursor(1, 47);
    display->setTextColor(white);

    if (compactModel.length() > 0)
    {
        printClipped(
            compactModel,
            10
        );
    }
    else
    {
        display->print("NO MODEL");
    }
}

// =====================================================
// Page 2: Telemetry
// =====================================================

void drawTelemetryPage()
{
    display->clearScreen();
    display->setTextWrap(false);
    display->setTextSize(1);

    const uint16_t white =
        display->color565(255, 255, 255);

    const uint16_t cyan =
        display->color565(0, 220, 255);

    const uint16_t green =
        display->color565(0, 255, 100);

    const uint16_t yellow =
        display->color565(255, 220, 0);

    const uint16_t grey =
        display->color565(90, 90, 90);

    display->setCursor(1, 0);
    display->setTextColor(cyan);
    display->print("TELEMETRY");

    drawSeparator(
        9,
        grey
    );

    char buffer[16];

    // Distance
    display->setCursor(1, 12);
    display->setTextColor(grey);
    display->print("DST");

    snprintf(
        buffer,
        sizeof(buffer),
        "%.1fKM",
        currentAircraft.distanceKm
    );

    display->setCursor(20, 12);
    display->setTextColor(green);
    printClipped(buffer, 7);

    // Altitude
    display->setCursor(1, 22);
    display->setTextColor(grey);
    display->print("ALT");

    if (currentAircraft.hasAltitude)
    {
        const int altitudeFeet =
            lround(
                currentAircraft.altitudeMetres *
                3.28084
            );

        snprintf(
            buffer,
            sizeof(buffer),
            "%dFT",
            altitudeFeet
        );
    }
    else
    {
        strcpy(buffer, "N/A");
    }

    display->setCursor(20, 22);
    display->setTextColor(white);
    printClipped(buffer, 7);

    // Speed
    display->setCursor(1, 32);
    display->setTextColor(grey);
    display->print("SPD");

    if (currentAircraft.hasVelocity)
    {
        const int speedKnots =
            lround(
                currentAircraft.velocityMps *
                1.94384
            );

        snprintf(
            buffer,
            sizeof(buffer),
            "%dKT",
            speedKnots
        );
    }
    else
    {
        strcpy(buffer, "N/A");
    }

    display->setCursor(20, 32);
    display->setTextColor(white);
    printClipped(buffer, 7);

    // Heading
    display->setCursor(1, 42);
    display->setTextColor(grey);
    display->print("HDG");

    if (currentAircraft.hasHeading)
    {
        int heading =
            lround(
                currentAircraft.headingDegrees
            );

        heading =
            ((heading % 360) + 360) % 360;

        snprintf(
            buffer,
            sizeof(buffer),
            "%03d",
            heading
        );
    }
    else
    {
        strcpy(buffer, "N/A");
    }

    display->setCursor(20, 42);
    display->setTextColor(yellow);
    printClipped(buffer, 7);

    // Vertical speed
    display->setCursor(1, 52);
    display->setTextColor(grey);
    display->print("V/S");

    if (currentAircraft.hasVerticalRate)
    {
        const int verticalRateFpm =
            lround(
                currentAircraft.verticalRateMps *
                196.8504
            );

        snprintf(
            buffer,
            sizeof(buffer),
            "%d",
            verticalRateFpm
        );
    }
    else
    {
        strcpy(buffer, "N/A");
    }

    display->setCursor(20, 52);
    display->setTextColor(white);
    printClipped(buffer, 7);
}

// =====================================================
// Page 3: Aircraft details
// =====================================================

void drawAircraftDetailsPage()
{
    display->clearScreen();
    display->setTextWrap(false);
    display->setTextSize(1);

    const uint16_t white =
        display->color565(255, 255, 255);

    const uint16_t cyan =
        display->color565(0, 220, 255);

    const uint16_t orange =
        display->color565(255, 120, 0);

    const uint16_t green =
        display->color565(0, 255, 100);

    const uint16_t grey =
        display->color565(90, 90, 90);

    display->setCursor(1, 0);
    display->setTextColor(cyan);
    display->print("AIRCRAFT");

    drawSeparator(
        9,
        grey
    );

    // Manufacturer
    display->setCursor(1, 12);
    display->setTextColor(orange);

    if (currentAircraft.manufacturer[0])
    {
        printClipped(
            currentAircraft.manufacturer,
            10
        );
    }
    else
    {
        display->print("UNKNOWN");
    }

    // Model
    String compactModel =
        compactModelName(
            currentAircraft.manufacturer,
            currentAircraft.model
        );

    display->setCursor(1, 22);
    display->setTextColor(white);

    if (compactModel.length() > 0)
    {
        printClipped(
            compactModel,
            10
        );
    }
    else
    {
        display->print("NO MODEL");
    }

    // Family
    display->setCursor(1, 32);
    display->setTextColor(cyan);
    display->print("FAM ");

    if (currentAircraft.family[0])
    {
        printClipped(
            currentAircraft.family,
            6
        );
    }
    else
    {
        display->print("N/A");
    }

    // Engine count
    display->setCursor(1, 42);
    display->setTextColor(green);

    if (currentAircraft.engineCount > 0)
    {
        display->print(
            currentAircraft.engineCount
        );

        display->print(" ENGINES");
    }
    else
    {
        display->print("ENG UNKNOWN");
    }

    // Body type
    display->setCursor(1, 52);

    if (!currentAircraft.typeMatch)
    {
        display->setTextColor(white);
        display->print("BODY N/A");
    }
    else if (currentAircraft.wideBody)
    {
        display->setTextColor(green);
        display->print("WIDE BODY");
    }
    else
    {
        display->setTextColor(white);
        display->print("NARROW");
    }
}

void drawCurrentPage()
{
    if (!currentAircraft.available)
    {
        drawStatusPage(
            "FLIGHTWALL",
            "SEARCHING"
        );

        return;
    }

    switch (currentPage)
    {
        case 0:
            drawIdentityPage();
            break;

        case 1:
            drawTelemetryPage();
            break;

        case 2:
            drawAircraftDetailsPage();
            break;

        default:
            currentPage = 0;
            drawIdentityPage();
            break;
    }
}

// =====================================================
// Display initialization
// =====================================================

bool initializeDisplay()
{
    HUB75_I2S_CFG::i2s_pins pins = {
        R1_PIN,
        G1_PIN,
        B1_PIN,
        R2_PIN,
        G2_PIN,
        B2_PIN,
        A_PIN,
        B_PIN,
        C_PIN,
        D_PIN,
        E_PIN,
        LAT_PIN,
        OE_PIN,
        CLK_PIN
    };

    HUB75_I2S_CFG config(
        PANEL_RES_X,
        PANEL_RES_Y,
        PANEL_CHAIN,
        pins
    );

    display =
        new MatrixPanel_I2S_DMA(config);

    if (!display ||
        !display->begin())
    {
        Serial.println(
            "ERROR: Matrix initialization failed."
        );

        return false;
    }

    display->setBrightness8(20);
    display->clearScreen();

    drawStatusPage(
        "FLIGHTWALL",
        "STARTING"
    );

    return true;
}

// =====================================================
// Wi-Fi
// =====================================================

bool connectToWiFi()
{
    if (WiFi.status() == WL_CONNECTED)
    {
        return true;
    }

    Serial.printf(
        "Connecting to Wi-Fi: %s\n",
        WIFI_SSID
    );

    drawStatusPage(
        "WI-FI",
        "CONNECTING"
    );

    WiFi.mode(WIFI_STA);
    WiFi.begin(
        WIFI_SSID,
        WIFI_PASSWORD
    );

    const unsigned long startedAt =
        millis();

    while (WiFi.status() != WL_CONNECTED)
    {
        Serial.printf(
            "Status: %d | elapsed: %lu ms\n",
            static_cast<int>(
                WiFi.status()
            ),
            millis() - startedAt
        );

        if (millis() - startedAt >=
            30000UL)
        {
            Serial.println(
                "ERROR: Wi-Fi connection timed out."
            );

            drawStatusPage(
                "WI-FI",
                "FAILED"
            );

            return false;
        }

        delay(1000);
    }

    Serial.println(
        "Wi-Fi connected."
    );

    Serial.print(
        "IP address: "
    );

    Serial.println(
        WiFi.localIP()
    );

    Serial.printf(
        "RSSI: %d dBm\n",
        WiFi.RSSI()
    );

    return true;
}

// =====================================================
// OAuth
// =====================================================

bool tokenIsValid()
{
    return
        accessToken.length() > 0 &&
        static_cast<long>(
            tokenExpiresAtMs - millis()
        ) > 0;
}

bool obtainAccessToken()
{
    if (!connectToWiFi())
    {
        return false;
    }

    WiFiClientSecure client;
    client.setInsecure();

    HTTPClient http;

    Serial.println(
        "Requesting OpenSky OAuth token..."
    );

    if (!http.begin(
            client,
            TOKEN_URL))
    {
        Serial.println(
            "ERROR: Token request initialization failed."
        );

        return false;
    }

    http.addHeader(
        "Content-Type",
        "application/x-www-form-urlencoded"
    );

    String requestBody =
        "grant_type=client_credentials"
        "&client_id=" +
        String(OPENSKY_CLIENT_ID) +
        "&client_secret=" +
        String(OPENSKY_CLIENT_SECRET);

    const int status =
        http.POST(requestBody);

    Serial.printf(
        "Token HTTP status: %d\n",
        status
    );

    if (status != HTTP_CODE_OK)
    {
        if (status > 0)
        {
            Serial.println(
                http.getString()
            );
        }
        else
        {
            Serial.println(
                http.errorToString(status)
            );
        }

        http.end();
        return false;
    }

    const String response =
        http.getString();

    http.end();

    JsonDocument document;

    const DeserializationError error =
        deserializeJson(
            document,
            response
        );

    if (error)
    {
        Serial.printf(
            "Token JSON error: %s\n",
            error.c_str()
        );

        return false;
    }

    const char* token =
        document["access_token"];

    if (token == nullptr ||
        token[0] == '\0')
    {
        Serial.println(
            "ERROR: Access token missing."
        );

        return false;
    }

    accessToken = token;

    const unsigned long expiresIn =
        document["expires_in"] |
        1800UL;

    unsigned long validForMs =
        expiresIn * 1000UL;

    if (validForMs >
        TOKEN_MARGIN_MS)
    {
        validForMs -=
            TOKEN_MARGIN_MS;
    }

    tokenExpiresAtMs =
        millis() + validForMs;

    Serial.println(
        "OAuth token received successfully."
    );

    Serial.printf(
        "Expires in: %lu seconds\n",
        expiresIn
    );

    return true;
}

bool ensureValidToken()
{
    if (tokenIsValid())
    {
        return true;
    }

    accessToken = "";
    tokenExpiresAtMs = 0;

    return obtainAccessToken();
}

// =====================================================
// SD database initialization
// =====================================================

bool magicMatches(
    const char actual[8],
    const char expected[8])
{
    return
        memcmp(
            actual,
            expected,
            8
        ) == 0;
}

bool readCommonHeader(
    File& file,
    const char expectedMagic[8],
    uint16_t expectedRecordSize,
    CommonDatabaseHeader& header)
{
    if (!file.seek(0))
    {
        return false;
    }

    if (file.read(
            reinterpret_cast<uint8_t*>(
                &header
            ),
            sizeof(header)
        ) != sizeof(header))
    {
        return false;
    }

    return
        magicMatches(
            header.magic,
            expectedMagic
        ) &&
        header.formatVersion == 1 &&
        header.headerSize == 24 &&
        header.recordSize ==
            expectedRecordSize;
}

bool readStringHeaderFor(
    File& file,
    StringTableHeader& header)
{
    if (!file.seek(0))
    {
        return false;
    }

    if (file.read(
            reinterpret_cast<uint8_t*>(
                &header
            ),
            sizeof(header)
        ) != sizeof(header))
    {
        return false;
    }

    return
        header.formatVersion == 1 &&
        header.headerSize == 24 &&
        header.dataSize <= file.size() - header.headerSize;
}

bool readStringHeader()
{
    const char expectedMagic[8] = {
        'F', 'W', 'S', 'T',
        'R', '0', '0', '1'
    };

    return
        readStringHeaderFor(
            stringsFile,
            stringsHeader
        ) &&
        magicMatches(
            stringsHeader.magic,
            expectedMagic
        );
}

bool readOperatorStringHeader()
{
    // The operator compiler uses its own string-table magic.
    // We validate the version, 24-byte header and declared file size.
    return readStringHeaderFor(
        operatorStringsFile,
        operatorStringsHeader
    );
}

bool initializeDatabase()
{
    Serial.println(
        "Mounting SD card..."
    );

    drawStatusPage(
        "DATABASE",
        "LOADING"
    );

    if (!SD_MMC.setPins(
            BSP_SD_CLK,
            BSP_SD_CMD,
            BSP_SD_D0))
    {
        Serial.println(
            "ERROR: SD pin configuration failed."
        );

        return false;
    }

    if (!SD_MMC.begin(
            "/sdcard",
            true))
    {
        Serial.println(
            "ERROR: SD mount failed."
        );

        drawStatusPage(
            "SD CARD",
            "FAILED"
        );

        return false;
    }

    aircraftFile =
        SD_MMC.open(
            "/aircraft_index.bin",
            FILE_READ
        );

    typeFile =
        SD_MMC.open(
            "/type_database.bin",
            FILE_READ
        );

    stringsFile =
        SD_MMC.open(
            "/strings.bin",
            FILE_READ
        );

    operatorFile =
        SD_MMC.open(
            "/operator_index.bin",
            FILE_READ
        );

    operatorStringsFile =
        SD_MMC.open(
            "/operator_strings.bin",
            FILE_READ
        );

    if (!aircraftFile ||
        !typeFile ||
        !stringsFile ||
        !operatorFile ||
        !operatorStringsFile)
    {
        Serial.println(
            "ERROR: Database files are missing."
        );

        return false;
    }

    const char aircraftMagic[8] = {
        'F', 'W', 'A', 'I',
        'I', 'D', 'X', '1'
    };

    const char typeMagic[8] = {
        'F', 'W', 'T', 'Y',
        'P', 'E', '0', '1'
    };

    const bool aircraftAndTypeValid =
        readCommonHeader(
            aircraftFile,
            aircraftMagic,
            sizeof(AircraftRecord),
            aircraftHeader
        ) &&
        readCommonHeader(
            typeFile,
            typeMagic,
            sizeof(TypeRecord),
            typeHeader
        ) &&
        readStringHeader();

    bool operatorValid = false;

    if (operatorFile.seek(0) &&
        operatorFile.read(
            reinterpret_cast<uint8_t*>(
                &operatorHeader
            ),
            sizeof(operatorHeader)
        ) == sizeof(operatorHeader))
    {
        const uint32_t expectedSize =
            operatorHeader.headerSize +
            operatorHeader.recordCount *
            static_cast<uint32_t>(
                operatorHeader.recordSize
            );

        operatorValid =
            operatorHeader.formatVersion == 1 &&
            operatorHeader.headerSize == 24 &&
            operatorHeader.recordSize ==
                sizeof(OperatorRecord) &&
            expectedSize == operatorFile.size() &&
            readOperatorStringHeader();
    }

    const bool valid =
        aircraftAndTypeValid && operatorValid;

    if (!valid)
    {
        Serial.println(
            "ERROR: Database validation failed."
        );

        drawStatusPage(
            "DATABASE",
            "INVALID"
        );

        return false;
    }

    Serial.println(
        "SD database ready."
    );

    Serial.printf(
        "Aircraft records: %lu\n",
        static_cast<unsigned long>(
            aircraftHeader.recordCount
        )
    );

    Serial.printf(
        "Operator records: %lu\n",
        static_cast<unsigned long>(
            operatorHeader.recordCount
        )
    );

    return true;
}

// =====================================================
// Local database access
// =====================================================

bool parseIcao24(
    const String& text,
    uint32_t& result)
{
    if (text.length() == 0 ||
        text.length() > 8)
    {
        return false;
    }

    result = 0;

    for (size_t i = 0;
         i < text.length();
         i++)
    {
        const char c = text[i];
        uint8_t digit = 0;

        if (c >= '0' && c <= '9')
        {
            digit =
                static_cast<uint8_t>(
                    c - '0'
                );
        }
        else if (c >= 'a' && c <= 'f')
        {
            digit =
                static_cast<uint8_t>(
                    c - 'a' + 10
                );
        }
        else if (c >= 'A' && c <= 'F')
        {
            digit =
                static_cast<uint8_t>(
                    c - 'A' + 10
                );
        }
        else
        {
            return false;
        }

        result =
            (result << 4) |
            digit;
    }

    return true;
}

bool readAircraftRecordAt(
    uint32_t index,
    AircraftRecord& record)
{
    if (index >=
        aircraftHeader.recordCount)
    {
        return false;
    }

    const uint32_t offset =
        aircraftHeader.headerSize +
        index *
        static_cast<uint32_t>(
            aircraftHeader.recordSize
        );

    return
        aircraftFile.seek(offset) &&
        aircraftFile.read(
            reinterpret_cast<uint8_t*>(
                &record
            ),
            sizeof(record)
        ) == sizeof(record);
}

bool findAircraft(
    uint32_t targetIcao,
    AircraftRecord& result,
    uint32_t& iterations)
{
    uint32_t low = 0;
    uint32_t high =
        aircraftHeader.recordCount;

    iterations = 0;

    while (low < high)
    {
        iterations++;

        const uint32_t middle =
            low +
            (high - low) / 2;

        AircraftRecord candidate;

        if (!readAircraftRecordAt(
                middle,
                candidate))
        {
            return false;
        }

        if (candidate.icao24 <
            targetIcao)
        {
            low = middle + 1;
        }
        else if (candidate.icao24 >
                 targetIcao)
        {
            high = middle;
        }
        else
        {
            result = candidate;
            return true;
        }
    }

    return false;
}

bool readTypeRecord(
    uint16_t typeId,
    TypeRecord& record)
{
    if (typeId == 0xFFFF ||
        typeId >=
            typeHeader.recordCount)
    {
        return false;
    }

    const uint32_t offset =
        typeHeader.headerSize +
        static_cast<uint32_t>(
            typeId
        ) *
        static_cast<uint32_t>(
            typeHeader.recordSize
        );

    return
        typeFile.seek(offset) &&
        typeFile.read(
            reinterpret_cast<uint8_t*>(
                &record
            ),
            sizeof(record)
        ) == sizeof(record) &&
        record.typeId == typeId;
}

bool readStringAt(
    uint32_t offset,
    char* output,
    size_t outputSize)
{
    if (output == nullptr ||
        outputSize == 0)
    {
        return false;
    }

    output[0] = '\0';

    if (offset == 0)
    {
        return true;
    }

    const uint32_t validSize =
        stringsHeader.headerSize +
        stringsHeader.dataSize;

    if (offset <
            stringsHeader.headerSize ||
        offset >= validSize ||
        offset >= stringsFile.size())
    {
        return false;
    }

    if (!stringsFile.seek(offset))
    {
        return false;
    }

    size_t position = 0;

    while (stringsFile.available())
    {
        const int value =
            stringsFile.read();

        if (value < 0)
        {
            break;
        }

        if (value == 0)
        {
            output[position] = '\0';
            return true;
        }

        if (position + 1 >=
            outputSize)
        {
            output[
                outputSize - 1
            ] = '\0';

            return true;
        }

        output[position++] =
            static_cast<char>(value);
    }

    output[position] = '\0';

    return false;
}

// =====================================================
// Operator database access
// =====================================================

bool extractOperatorCode(
    const String& callsign,
    char output[4])
{
    output[0] = '\0';

    if (callsign.length() < 3)
    {
        return false;
    }

    for (size_t i = 0; i < 3; i++)
    {
        const unsigned char c =
            static_cast<unsigned char>(callsign[i]);

        if (!isalnum(c))
        {
            return false;
        }

        output[i] =
            static_cast<char>(toupper(c));
    }

    output[3] = '\0';
    return true;
}

bool readOperatorRecordAt(
    uint32_t index,
    OperatorRecord& record)
{
    if (index >= operatorHeader.recordCount)
    {
        return false;
    }

    const uint32_t offset =
        operatorHeader.headerSize +
        index *
        static_cast<uint32_t>(
            operatorHeader.recordSize
        );

    return
        operatorFile.seek(offset) &&
        operatorFile.read(
            reinterpret_cast<uint8_t*>(
                &record
            ),
            sizeof(record)
        ) == sizeof(record);
}

int compareOperatorCode(
    const char target[3],
    const char candidate[3])
{
    return memcmp(target, candidate, 3);
}

bool findOperator(
    const char code[3],
    OperatorRecord& result,
    uint32_t& iterations)
{
    uint32_t low = 0;
    uint32_t high = operatorHeader.recordCount;
    iterations = 0;

    while (low < high)
    {
        iterations++;

        const uint32_t middle =
            low + (high - low) / 2;

        OperatorRecord candidate;

        if (!readOperatorRecordAt(
                middle,
                candidate))
        {
            return false;
        }

        const int comparison =
            compareOperatorCode(
                code,
                candidate.icaoCode
            );

        if (comparison > 0)
        {
            low = middle + 1;
        }
        else if (comparison < 0)
        {
            high = middle;
        }
        else
        {
            result = candidate;
            return true;
        }
    }

    return false;
}

bool readOperatorStringAt(
    uint32_t offset,
    char* output,
    size_t outputSize)
{
    if (output == nullptr || outputSize == 0)
    {
        return false;
    }

    output[0] = '\0';

    if (offset == 0)
    {
        return true;
    }

    const uint32_t validSize =
        operatorStringsHeader.headerSize +
        operatorStringsHeader.dataSize;

    if (offset < operatorStringsHeader.headerSize ||
        offset >= validSize ||
        offset >= operatorStringsFile.size() ||
        !operatorStringsFile.seek(offset))
    {
        return false;
    }

    size_t position = 0;

    while (operatorStringsFile.available())
    {
        const int value =
            operatorStringsFile.read();

        if (value < 0)
        {
            break;
        }

        if (value == 0)
        {
            output[position] = '\0';
            return true;
        }

        if (position + 1 >= outputSize)
        {
            output[outputSize - 1] = '\0';
            return true;
        }

        output[position++] =
            static_cast<char>(value);
    }

    output[position] = '\0';
    return false;
}

void enrichOperator(FlightWallAircraft& aircraft)
{
    char operatorCode[4] = "";

    if (!extractOperatorCode(
            aircraft.callsign,
            operatorCode))
    {
        return;
    }

    OperatorRecord record;
    uint32_t iterations = 0;

    aircraft.operatorMatch =
        findOperator(
            operatorCode,
            record,
            iterations
        );

    if (!aircraft.operatorMatch)
    {
        Serial.printf(
            "Operator %s not found after %lu iterations.\n",
            operatorCode,
            static_cast<unsigned long>(iterations)
        );
        return;
    }

    memcpy(aircraft.operatorIcao, operatorCode, 4);

    aircraft.operatorIata[0] = record.iataCode[0];
    aircraft.operatorIata[1] = record.iataCode[1];
    aircraft.operatorIata[2] = '\0';

    readOperatorStringAt(
        record.nameOffset,
        aircraft.operatorName,
        sizeof(aircraft.operatorName)
    );

    readOperatorStringAt(
        record.telephonyOffset,
        aircraft.operatorTelephony,
        sizeof(aircraft.operatorTelephony)
    );

    readOperatorStringAt(
        record.countryOffset,
        aircraft.operatorCountry,
        sizeof(aircraft.operatorCountry)
    );

    Serial.printf(
        "Operator lookup: %s -> %s (%s), %lu iterations.\n",
        aircraft.operatorIcao,
        aircraft.operatorName[0]
            ? aircraft.operatorName
            : "<unknown>",
        aircraft.operatorIata[0]
            ? aircraft.operatorIata
            : "--",
        static_cast<unsigned long>(iterations)
    );
}

// =====================================================
// Geographic distance
// =====================================================

double radiansFromDegrees(
    double degrees)
{
    return
        degrees * PI / 180.0;
}

double calculateDistanceKm(
    double latitude1,
    double longitude1,
    double latitude2,
    double longitude2)
{
    constexpr double EARTH_RADIUS_KM =
        6371.0;

    const double deltaLatitude =
        radiansFromDegrees(
            latitude2 - latitude1
        );

    const double deltaLongitude =
        radiansFromDegrees(
            longitude2 - longitude1
        );

    const double lat1 =
        radiansFromDegrees(
            latitude1
        );

    const double lat2 =
        radiansFromDegrees(
            latitude2
        );

    const double sinLat =
        sin(deltaLatitude / 2.0);

    const double sinLon =
        sin(deltaLongitude / 2.0);

    const double a =
        sinLat * sinLat +
        cos(lat1) *
        cos(lat2) *
        sinLon * sinLon;

    const double c =
        2.0 *
        atan2(
            sqrt(a),
            sqrt(1.0 - a)
        );

    return
        EARTH_RADIUS_KM * c;
}

// =====================================================
// OpenSky nearby request
// =====================================================

String buildStatesUrl()
{
    String url =
        "https://opensky-network.org/api/states/all";

    url += "?lamin=";
    url += String(
        MIN_LATITUDE,
        5
    );

    url += "&lomin=";
    url += String(
        MIN_LONGITUDE,
        5
    );

    url += "&lamax=";
    url += String(
        MAX_LATITUDE,
        5
    );

    url += "&lomax=";
    url += String(
        MAX_LONGITUDE,
        5
    );

    return url;
}

bool requestNearbyAircraft(
    String& responseBody)
{
    if (!ensureValidToken() ||
        !connectToWiFi())
    {
        return false;
    }

    WiFiClientSecure client;
    client.setInsecure();

    HTTPClient http;

    const String url =
        buildStatesUrl();

    Serial.println();
    Serial.println(
        "Requesting nearby aircraft..."
    );

    Serial.println(url);

    if (!http.begin(
            client,
            url))
    {
        Serial.println(
            "ERROR: States request initialization failed."
        );

        return false;
    }

    http.addHeader(
        "Authorization",
        "Bearer " + accessToken
    );

    const int status =
        http.GET();

    Serial.printf(
        "States HTTP status: %d\n",
        status
    );

    if (status ==
        HTTP_CODE_UNAUTHORIZED)
    {
        accessToken = "";
        tokenExpiresAtMs = 0;

        http.end();
        return false;
    }

    if (status != HTTP_CODE_OK)
    {
        if (status > 0)
        {
            Serial.println(
                http.getString()
            );
        }
        else
        {
            Serial.println(
                http.errorToString(status)
            );
        }

        http.end();
        return false;
    }

    responseBody =
        http.getString();

    Serial.printf(
        "Response size: %u bytes\n",
        static_cast<unsigned int>(
            responseBody.length()
        )
    );

    http.end();

    return true;
}

// =====================================================
// Select nearest aircraft and enrich it
// =====================================================

bool parseNearestAircraft(
    const String& responseBody,
    FlightWallAircraft& result)
{
    JsonDocument document;

    const DeserializationError error =
        deserializeJson(
            document,
            responseBody
        );

    if (error)
    {
        Serial.printf(
            "JSON error: %s\n",
            error.c_str()
        );

        return false;
    }

    JsonArray states =
        document["states"].as<JsonArray>();

    result =
        FlightWallAircraft();

    if (states.isNull() ||
        states.size() == 0)
    {
        return true;
    }

    size_t usableAircraft = 0;

    for (JsonVariant stateValue :
         states)
    {
        JsonArray state =
            stateValue.as<JsonArray>();

        if (state.size() < 17 ||
            state[0].isNull() ||
            state[5].isNull() ||
            state[6].isNull() ||
            state[8].isNull())
        {
            continue;
        }

        const bool onGround =
            state[8].as<bool>();

        if (onGround)
        {
            continue;
        }

        const double longitude =
            state[5].as<double>();

        const double latitude =
            state[6].as<double>();

        if (latitude < -90.0 ||
            latitude > 90.0 ||
            longitude < -180.0 ||
            longitude > 180.0)
        {
            continue;
        }

        usableAircraft++;

        const double distanceKm =
            calculateDistanceKm(
                HOME_LATITUDE,
                HOME_LONGITUDE,
                latitude,
                longitude
            );

        if (!result.available ||
            distanceKm <
                result.distanceKm)
        {
            result.available = true;

            result.icao24 =
                state[0].isNull()
                    ? ""
                    : String(
                        state[0]
                            .as<const char*>()
                    );

            result.callsign =
                state[1].isNull()
                    ? ""
                    : String(
                        state[1]
                            .as<const char*>()
                    );

            result.callsign.trim();

            result.country =
                state[2].isNull()
                    ? ""
                    : String(
                        state[2]
                            .as<const char*>()
                    );

            result.latitude =
                latitude;

            result.longitude =
                longitude;

            result.distanceKm =
                distanceKm;

            result.hasAltitude =
                !state[7].isNull();

            result.altitudeMetres =
                result.hasAltitude
                    ? state[7]
                        .as<double>()
                    : 0.0;

            result.hasVelocity =
                !state[9].isNull();

            result.velocityMps =
                result.hasVelocity
                    ? state[9]
                        .as<double>()
                    : 0.0;

            result.hasHeading =
                !state[10].isNull();

            result.headingDegrees =
                result.hasHeading
                    ? state[10]
                        .as<double>()
                    : 0.0;

            result.hasVerticalRate =
                !state[11].isNull();

            result.verticalRateMps =
                result.hasVerticalRate
                    ? state[11]
                        .as<double>()
                    : 0.0;
        }
    }

    Serial.printf(
        "API states: %u | usable airborne: %u\n",
        static_cast<unsigned int>(
            states.size()
        ),
        static_cast<unsigned int>(
            usableAircraft
        )
    );

    if (!result.available)
    {
        return true;
    }

    // Operator lookup is independent of the aircraft database.
    enrichOperator(result);

    uint32_t numericIcao = 0;

    if (!parseIcao24(
            result.icao24,
            numericIcao))
    {
        Serial.println(
            "ERROR: Invalid ICAO24 returned by API."
        );

        return true;
    }

    Serial.printf(
        "Searching local database for ICAO24: %s\n",
        result.icao24.c_str()
    );

    AircraftRecord aircraftRecord;
    uint32_t iterations = 0;

    const unsigned long lookupStarted =
        micros();

    result.databaseMatch =
        findAircraft(
            numericIcao,
            aircraftRecord,
            iterations
        );

    if (!result.databaseMatch)
    {
        Serial.printf(
            "Aircraft not found after %lu iterations.\n",
            static_cast<unsigned long>(
                iterations
            )
        );

        return true;
    }

    readStringAt(
        aircraftRecord.registrationOffset,
        result.registration,
        sizeof(result.registration)
    );

    TypeRecord typeRecord;

    result.typeMatch =
        readTypeRecord(
            aircraftRecord.typeId,
            typeRecord
        );

    if (result.typeMatch)
    {
        readStringAt(
            typeRecord.typecodeOffset,
            result.typecode,
            sizeof(result.typecode)
        );

        readStringAt(
            typeRecord.displayNameOffset,
            result.model,
            sizeof(result.model)
        );

        readStringAt(
            typeRecord.manufacturerOffset,
            result.manufacturer,
            sizeof(result.manufacturer)
        );

        readStringAt(
            typeRecord.familyOffset,
            result.family,
            sizeof(result.family)
        );

        result.wideBody =
            typeRecord.wideBody != 0;

        result.engineCount =
            typeRecord.engineCount;
    }

    const unsigned long lookupTime =
        micros() - lookupStarted;

    Serial.printf(
        "Database lookup completed in %lu us, %lu iterations.\n",
        lookupTime,
        static_cast<unsigned long>(
            iterations
        )
    );

    return true;
}

// =====================================================
// API update
// =====================================================

void updateFlightWall()
{
    String responseBody;

    if (!requestNearbyAircraft(
            responseBody))
    {
        Serial.println(
            "Nearby-aircraft request failed."
        );

        return;
    }

    FlightWallAircraft newAircraft;

    if (!parseNearestAircraft(
            responseBody,
            newAircraft))
    {
        return;
    }

    currentAircraft =
        newAircraft;

    evaluateWidebodyAlert(
        currentAircraft
    );

    currentPage = 0;
    lastPageChangeMs =
        millis();

    drawCurrentPage();

    if (!currentAircraft.available)
    {
        Serial.println(
            "No nearby airborne aircraft found."
        );

        return;
    }

    Serial.println();
    Serial.println(
        "===== Current FlightWall Aircraft ====="
    );

    Serial.printf(
        "Callsign     : %s\n",
        currentAircraft.callsign.length()
            ? currentAircraft.callsign.c_str()
            : "<unknown>"
    );

    Serial.printf(
        "Operator     : %s\n",
        currentAircraft.operatorName[0]
            ? currentAircraft.operatorName
            : "<unknown>"
    );

    Serial.printf(
        "Operator ICAO: %s\n",
        currentAircraft.operatorIcao[0]
            ? currentAircraft.operatorIcao
            : "<unknown>"
    );

    Serial.printf(
        "Operator IATA: %s\n",
        currentAircraft.operatorIata[0]
            ? currentAircraft.operatorIata
            : "<unknown>"
    );

    Serial.printf(
        "ICAO24       : %s\n",
        currentAircraft.icao24.c_str()
    );

    Serial.printf(
        "Registration : %s\n",
        currentAircraft.registration[0]
            ? currentAircraft.registration
            : "<unknown>"
    );

    Serial.printf(
        "Typecode     : %s\n",
        currentAircraft.typecode[0]
            ? currentAircraft.typecode
            : "<unknown>"
    );

    Serial.printf(
        "Aircraft     : %s\n",
        currentAircraft.model[0]
            ? currentAircraft.model
            : "<unknown>"
    );

    Serial.printf(
        "Manufacturer : %s\n",
        currentAircraft.manufacturer[0]
            ? currentAircraft.manufacturer
            : "<unknown>"
    );

    Serial.printf(
        "Family       : %s\n",
        currentAircraft.family[0]
            ? currentAircraft.family
            : "<unknown>"
    );

    Serial.printf(
        "Distance     : %.1f km\n",
        currentAircraft.distanceKm
    );

    if (currentAircraft.hasAltitude)
    {
        Serial.printf(
            "Altitude     : %.0f ft\n",
            currentAircraft.altitudeMetres *
            3.28084
        );
    }

    if (currentAircraft.hasVelocity)
    {
        Serial.printf(
            "Speed        : %.1f kt\n",
            currentAircraft.velocityMps *
            1.94384
        );
    }

    if (currentAircraft.hasHeading)
    {
        Serial.printf(
            "Heading      : %.1f degrees\n",
            currentAircraft.headingDegrees
        );
    }
}

// =====================================================
// Arduino lifecycle
// =====================================================

void setup()
{
    Serial.begin(115200);
    delay(3000);

    Serial.println();
    Serial.println(
        "===== FlightWall Live Matrix ====="
    );

    if (!initializeDisplay())
    {
        return;
    }

    // Initialize audio after the HUB75 display so the two
    // peripherals receive separate available hardware resources.
    initializeAudio();

    if (!connectToWiFi())
    {
        return;
    }

    if (!initializeDatabase())
    {
        return;
    }

    if (!ensureValidToken())
    {
        drawStatusPage(
            "OPENSKY",
            "AUTH FAIL"
        );

        return;
    }

    drawStatusPage(
        "FLIGHTWALL",
        "SEARCHING"
    );

    updateFlightWall();

    lastApiRequestMs =
        millis();

    lastPageChangeMs =
        millis();
}

void loop()
{
    const unsigned long now =
        millis();

    if (now - lastPageChangeMs >=
        PAGE_DURATION_MS)
    {
        lastPageChangeMs = now;

        currentPage =
            (currentPage + 1) % 3;

        drawCurrentPage();
    }

    if (now - lastApiRequestMs >=
        API_REFRESH_MS)
    {
        lastApiRequestMs = now;

        updateFlightWall();
    }

    delay(20);
}
