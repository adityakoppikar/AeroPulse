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
#include "route_resolver.h"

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
RouteInfo currentRoute = {};
bool routeAvailable = false;

String accessToken;
unsigned long tokenExpiresAtMs = 0;

unsigned long lastApiRequestMs = 0;
unsigned long lastPageChangeMs = 0;

uint8_t currentPage = 0;

// Startup readiness is explicit: Arduino calls loop() even when setup() returns early.
constexpr unsigned long STARTUP_RETRY_MS = 5000UL;
bool displayReady = false;
bool databaseReady = false;
bool startupComplete = false;
unsigned long lastStartupAttemptMs = 0;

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
    // Original 19x19 top-view airliner silhouette.
    // Swept wings, tapered fuselage and tailplane, with twin engine pods.
    // All pixels remain inside the previous icon's drawing area.
    static const uint32_t silhouette[19] = {
        0x00200, // .........#.........
        0x00700, // ........###........
        0x00700, // ........###........
        0x00700, // ........###........
        0x00700, // ........###........
        0x00700, // ........###........
        0x04710, // ....#...###...#....
        0x06FB0, // ....##.#####.##....
        0x07FF0, // ....###########....
        0x0FFF8, // ...#############...
        0x1FFFC, // ..###############..
        0x3FFFE, // .#################.
        0x3C71E, // .####...###...####.
        0x30706, // .##.....###.....##.
        0x00700, // ........###........
        0x00F80, // .......#####.......
        0x01FC0, // ......#######......
        0x03FE0, // .....#########.....
        0x03260, // .....##..#..##.....
    };

    for (int row = 0; row < 19; ++row)
    {
        for (int col = 0; col < 19; ++col)
        {
            if (silhouette[row] & (1UL << (18 - col)))
            {
                display->drawPixel(
                    centerX + col - 9,
                    centerY + row - 9,
                    colour
                );
            }
        }
    }
}

// =====================================================
// AeroPulse flight-management-inspired display theme
// Uniform 5x7 standard lettering for labels and values.
// =====================================================

struct AeroPulseDisplayPalette
{
    static constexpr uint16_t label = 0xEFBF; // #E8F4FF
    static constexpr uint16_t data = 0x07EC; // #00FF60
    static constexpr uint16_t identifier = 0x069F; // #00D0FF
    static constexpr uint16_t divider = 0x3A6C; // #384C60
    static constexpr uint16_t caution = 0xFD80; // #FFB000
};

void drawStatusPage(
    const char* heading,
    const char* message)
{
    display->clearScreen();
    display->setTextWrap(false);
    display->setTextSize(1);

    display->setCursor(1, 1);
    display->setTextColor(AeroPulseDisplayPalette::label);
    printClipped(heading, 10);

    drawSeparator(11, AeroPulseDisplayPalette::divider);

    display->setCursor(1, 20);
    const bool fault = strstr(message, "FAIL") != nullptr ||
                       strstr(message, "INVALID") != nullptr;
    display->setTextColor(fault ? AeroPulseDisplayPalette::caution :
                                   AeroPulseDisplayPalette::data);
    printClipped(message, 10);
}

// =====================================================
// Four-page display: uniform 5x7 text, six-pixel character advance.
// =====================================================

size_t fittedLength(const char* text, size_t maxCharacters)
{
    if (!text) return 0;
    size_t length = strlen(text);
    return length < maxCharacters ? length : maxCharacters;
}

void drawFittedText(const char* text, int x, int y,
                    uint16_t colour, size_t maxCharacters)
{
    if (!text || x < 0 || x >= PANEL_RES_X || y < 0 ||
        y + 7 > PANEL_RES_Y) return;

    size_t capacity = (PANEL_RES_X - x + 1) / 6;
    if (maxCharacters > capacity) maxCharacters = capacity;
    size_t length = fittedLength(text, maxCharacters);
    display->setCursor(x, y);
    display->setTextColor(colour);
    for (size_t i = 0; i < length; ++i)
    {
        // A trailing dot indicates that a label was shortened.
        char ch = (i + 1 == length && text[length] != '\0') ?
            '.' : static_cast<char>(toupper(static_cast<unsigned char>(text[i])));
        display->print(ch);
    }
}

void drawCenteredText(const char* text, int y, uint16_t colour)
{
    size_t length = fittedLength(text, 10);
    if (length == 0) return;
    int width = static_cast<int>(length * 6 - 1);
    drawFittedText(text, (PANEL_RES_X - width) / 2, y, colour, 10);
}

void beginDisplayPage(const char* title, uint16_t colour)
{
    display->clearScreen();
    display->setTextWrap(false);
    display->setTextSize(1);
    drawCenteredText(title, 2, colour);
    drawSeparator(11, AeroPulseDisplayPalette::divider);
}

void drawDataRow(const char* label, const char* value, int y,
                 uint16_t valueColour)
{
    // Maximum three label characters here; BODY uses its own four-character row.
    drawFittedText(label, 2, y, AeroPulseDisplayPalette::label, 4);
    size_t length = fittedLength(value, 7);
    if (length == 0) return;
    int x = PANEL_RES_X - static_cast<int>(length * 6);
    // Four-character labels need a wider gutter. Current four-character
    // label (BODY) has at most six value characters.
    int leftLimit = strlen(label) > 3 ? 27 : 21;
    if (x < leftLimit) x = leftLimit;
    drawFittedText(value, x, y, valueColour, 7);
}

uint16_t dataColour(const char* value)
{
    return strcmp(value, "N/A") == 0 ? AeroPulseDisplayPalette::label :
                                     AeroPulseDisplayPalette::data;
}

// Registration-like Indian callsigns are a display-only hint, never a database match.
bool inferredIndianRegistration(char (&registration)[7])
{
    const String& callsign = currentAircraft.callsign;
    if (callsign.length() != 5 || callsign[0] != 'V' || callsign[1] != 'T')
        return false;
    for (int i = 2; i < 5; ++i)
        if (callsign[i] < 'A' || callsign[i] > 'Z') return false;
    snprintf(registration, sizeof(registration), "VT-%c%c%c",
             callsign[2], callsign[3], callsign[4]);
    return true;
}

bool hasAircraftDetails()
{
    return currentAircraft.manufacturer[0] || currentAircraft.model[0] ||
           currentAircraft.engineCount > 0 || currentAircraft.typeMatch;
}

// Page 1: retain the full overview for identified aircraft; use a compact
// identity fallback when the aircraft record is incomplete.
void drawIdentityPage()
{
    const bool hasCallsign = currentAircraft.callsign.length() > 0;
    const char* identifier = hasCallsign ? currentAircraft.callsign.c_str() :
        (currentAircraft.icao24.length() ? currentAircraft.icao24.c_str() : "UNKNOWN");
    beginDisplayPage(identifier, hasCallsign ? AeroPulseDisplayPalette::data :
                     AeroPulseDisplayPalette::identifier);

    const char* airline = currentAircraft.operatorName[0] ?
        currentAircraft.operatorName : currentAircraft.operatorIcao;
    String model = compactModelName(currentAircraft.manufacturer, currentAircraft.model);
    if (currentAircraft.registration[0] && currentAircraft.typecode[0] &&
        airline[0] && model.length())
    {
        drawAircraftIcon(9, 22, AeroPulseDisplayPalette::identifier);
        drawFittedText(currentAircraft.registration, 21, 15,
                       AeroPulseDisplayPalette::identifier, 7);
        drawFittedText(currentAircraft.typecode, 21, 26,
                       AeroPulseDisplayPalette::data, 7);
        drawCenteredText(airline, 42, AeroPulseDisplayPalette::data);
        drawCenteredText(model.c_str(), 54, AeroPulseDisplayPalette::data);
        return;
    }

    // Four compact rows, with the address always available in the fallback.
    int y = 15;
    if (hasCallsign && currentAircraft.icao24.length())
    {
        drawDataRow("ICAO", currentAircraft.icao24.c_str(), y,
                    AeroPulseDisplayPalette::identifier);
        y += 11;
    }
    char inferred[7] = "";
    if (currentAircraft.registration[0])
    {
        drawCenteredText(currentAircraft.registration, y, AeroPulseDisplayPalette::identifier);
        y += 11;
    }
    else if (inferredIndianRegistration(inferred))
    {
        drawDataRow("REG?", inferred, y, AeroPulseDisplayPalette::caution);
        y += 11;
    }
    if (airline[0] && y <= 48)
    {
        drawCenteredText(airline, y, AeroPulseDisplayPalette::data);
        y += 11;
    }
    // Prefer the model if known; otherwise show the available typecode.
    if (model.length() && y <= 48)
    {
        drawCenteredText(model.c_str(), y, AeroPulseDisplayPalette::data);
        y += 11;
    }
    else if (currentAircraft.typecode[0] && y <= 48)
    {
        drawCenteredText(currentAircraft.typecode, y, AeroPulseDisplayPalette::data);
        y += 11;
    }
    if (!currentAircraft.registration[0] || !currentAircraft.typecode[0] ||
        !model.length())
        drawCenteredText(currentAircraft.registration[0] || currentAircraft.typecode[0] ||
                         model.length() ? "PARTIAL DB" : "NO AC DATA",
                         55, AeroPulseDisplayPalette::caution);
}

// Page 2: only render fields which are actually known.
void drawAircraftDetailsPage()
{
    beginDisplayPage("AIRCRAFT", AeroPulseDisplayPalette::label);
    if (currentAircraft.manufacturer[0])
        drawCenteredText(currentAircraft.manufacturer, 16, AeroPulseDisplayPalette::data);

    String model = compactModelName(currentAircraft.manufacturer, currentAircraft.model);
    if (model.length())
        drawCenteredText(model.c_str(), 27, AeroPulseDisplayPalette::identifier);

    if (currentAircraft.engineCount > 0)
    {
        char buffer[16];
        snprintf(buffer, sizeof(buffer), "%u", static_cast<unsigned int>(currentAircraft.engineCount));
        drawDataRow("ENG", buffer, 42, AeroPulseDisplayPalette::data);
    }
    if (currentAircraft.typeMatch)
        drawDataRow("BODY", currentAircraft.wideBody ? "WIDE" : "NARROW",
                    53, AeroPulseDisplayPalette::data);
}

// Page 3: proximity, barometric altitude and vertical speed.
void drawPositionPage()
{
    beginDisplayPage("POSITION", AeroPulseDisplayPalette::label);
    char buffer[24];
    snprintf(buffer, sizeof(buffer), "%.1fKM", currentAircraft.distanceKm);
    // Preserve the full number if the formatted value is wider than the value column.
    if (strlen(buffer) > 7)
        snprintf(buffer, sizeof(buffer), "%.0fKM", currentAircraft.distanceKm);
    drawDataRow("DST", strlen(buffer) <= 7 ? buffer : "N/A", 17,
                strlen(buffer) <= 7 ? AeroPulseDisplayPalette::data : AeroPulseDisplayPalette::label);

    if (currentAircraft.hasAltitude)
        snprintf(buffer, sizeof(buffer), "%ldFT", lround(currentAircraft.altitudeMetres * 3.28084));
    else
        strcpy(buffer, "N/A");
    if (strlen(buffer) > 7)
    {
        snprintf(buffer, sizeof(buffer), "%ld", lround(currentAircraft.altitudeMetres * 3.28084));
        drawDataRow("FT", strlen(buffer) <= 7 ? buffer : "N/A", 32,
                    strlen(buffer) <= 7 ? AeroPulseDisplayPalette::data : AeroPulseDisplayPalette::label);
    }
    else
        drawDataRow("ALT", buffer, 32, dataColour(buffer));

    if (currentAircraft.hasVerticalRate)
        snprintf(buffer, sizeof(buffer), "%ldFPM", lround(currentAircraft.verticalRateMps * 196.8504));
    else
        strcpy(buffer, "N/A");

    // Large climb/descent rates need four or five digits. Move the unit to
    // the label rather than clipping digits or silently rounding the measurement.
    if (strlen(buffer) > 7)
    {
        snprintf(buffer, sizeof(buffer), "%ld", lround(currentAircraft.verticalRateMps * 196.8504));
        drawDataRow("FPM", strlen(buffer) <= 7 ? buffer : "N/A", 47,
                    strlen(buffer) <= 7 ? AeroPulseDisplayPalette::data : AeroPulseDisplayPalette::label);
    }
    else
        drawDataRow("V/S", buffer, 47, dataColour(buffer));
}

// Page 4: ground speed and true track with a north-up track arrow.
void drawTrackCompass()
{
    constexpr int cx = 32;
    constexpr int cy = 51;
    constexpr int radius = 8;
    display->drawCircle(cx, cy, radius, AeroPulseDisplayPalette::divider);
    drawFittedText("N", 29, 35, AeroPulseDisplayPalette::label, 1);
    if (!currentAircraft.hasHeading || !isfinite(currentAircraft.headingDegrees))
        return;

    // OpenSky state[10] is true track, clockwise from true north.
    const double angle = currentAircraft.headingDegrees * 0.017453292519943295;
    const double sx = sin(angle);
    const double sy = -cos(angle);
    const double px = cos(angle);
    const double py = sin(angle);
    int tipX = cx + lround(7 * sx);
    int tipY = cy + lround(7 * sy);
    int baseX = cx - lround(3 * sx);
    int baseY = cy - lround(3 * sy);
    display->drawLine(cx - lround(7 * sx), cy - lround(7 * sy),
                      tipX, tipY, AeroPulseDisplayPalette::identifier);
    display->fillTriangle(tipX, tipY,
        baseX + lround(3 * px), baseY + lround(3 * py),
        baseX - lround(3 * px), baseY - lround(3 * py),
        AeroPulseDisplayPalette::identifier);
}

void drawMotionPage()
{
    beginDisplayPage("MOTION", AeroPulseDisplayPalette::label);
    char buffer[16];
    if (currentAircraft.hasVelocity)
        snprintf(buffer, sizeof(buffer), "%ldKT", lround(currentAircraft.velocityMps * 1.94384));
    else
        strcpy(buffer, "N/A");
    drawDataRow("SPD", strlen(buffer) <= 7 ? buffer : "N/A", 16,
                strlen(buffer) <= 7 ? dataColour(buffer) : AeroPulseDisplayPalette::label);

    if (currentAircraft.hasHeading && isfinite(currentAircraft.headingDegrees))
    {
        int track = static_cast<int>(lround(currentAircraft.headingDegrees));
        track = (track % 360 + 360) % 360;
        snprintf(buffer, sizeof(buffer), "%03d", track);
    }
    else
        strcpy(buffer, "N/A");
    drawDataRow("TRK", buffer, 28, dataColour(buffer));
    drawTrackCompass();
}

// Original 13x11 top-view aircraft outline: a single-pixel contour,
// swept main wings, small tailplane, and nose pointing toward destination.
void drawOverviewRouteSilhouette()
{
    static const uint16_t bitmap[11] = {
        0x0380, 0x0140, 0x18A0, 0x0C90,
        0x078E, 0x0801, 0x078E, 0x0C90,
        0x18A0, 0x0140, 0x0380
    };
    for (int y = 0; y < 11; ++y)
        for (int x = 0; x < 13; ++x)
            if (bitmap[y] & (1U << (12 - x)))
                display->drawPixel(25 + x, 15 + y, AeroPulseDisplayPalette::identifier);
}

// Small city names fit into two 24-pixel side columns underneath the route.
// The center remains reserved for the amber estimate marker.
uint16_t overviewCityGlyph(char c)
{
    static const uint16_t letters[] = {
        0x2BED, 0x6BAE, 0x3923, 0x6B6E, 0x79A7, 0x79A4, 0x396B,
        0x5BED, 0x7497, 0x126A, 0x5BAD, 0x4927, 0x5FED, 0x5FFD,
        0x2B6A, 0x6BA4, 0x2B59, 0x6BAD, 0x388E, 0x7492, 0x5B6F,
        0x5B6A, 0x5BFD, 0x5AAD, 0x5A92, 0x72A7
    };
    static const uint16_t digits[] = {
        0x7B6F, 0x2C97, 0x62A7, 0x628E, 0x5BC9, 0x798E, 0x39AA,
        0x7292, 0x2AAA, 0x2ACE
    };
    if (c >= 'A' && c <= 'Z') return letters[c - 'A'];
    if (c >= '0' && c <= '9') return digits[c - '0'];
    if (c == '.') return 0x0002;
    if (c == '-') return 0x01C0;
    return 0;
}

void drawOverviewCityName(const char* city, int columnX)
{
    size_t count = strlen(city);
    if (!count) return;
    bool shortened = count > 6;
    if (shortened) count = 6;
    const int width = static_cast<int>(count) * 4 - 1;
    const int startX = columnX + (24 - width) / 2;
    for (size_t i = 0; i < count; ++i)
    {
        const char c = (shortened && i + 1 == count) ? '.' : city[i];
        const uint16_t glyph = overviewCityGlyph(c);
        for (int row = 0; row < 5; ++row)
            for (int col = 0; col < 3; ++col)
                if (glyph & (1U << (14 - row * 3 - col)))
                    display->drawPixel(startX + static_cast<int>(i) * 4 + col,
                                       28 + row, AeroPulseDisplayPalette::label);
    }
}

void drawFlightOverviewPage()
{
    if (!routeAvailable)
    {
        // Preserve the previous adaptive identity-only layout on a route miss.
        drawIdentityPage();
        return;
    }

    beginDisplayPage(currentAircraft.callsign.c_str(),
                     AeroPulseDisplayPalette::identifier);
    drawFittedText(currentRoute.origin.iata, 2, 17, AeroPulseDisplayPalette::data, 3);
    drawOverviewRouteSilhouette();
    drawFittedText(currentRoute.destination.iata, 45, 17, AeroPulseDisplayPalette::data, 3);

    // Keep city glyphs one pixel inward from the matrix edge.
    drawOverviewCityName(currentRoute.origin.city, 1);
    drawOverviewCityName(currentRoute.destination.city, 39);

    // 3x5 amber EST: the route is a mapping, not a verified live flight plan.
    static const uint16_t estimateGlyphs[] = {0x79A7, 0x388E, 0x7492};
    for (int i = 0; i < 3; ++i)
        for (int y = 0; y < 5; ++y)
            for (int x = 0; x < 3; ++x)
                if (estimateGlyphs[i] & (1U << (14 - y * 3 - x)))
                    display->drawPixel(26 + i * 4 + x, 28 + y,
                                       AeroPulseDisplayPalette::caution);
    drawSeparator(34, AeroPulseDisplayPalette::divider);

    int y = 37;
    char inferred[7] = "";
    if (currentAircraft.registration[0])
        drawCenteredText(currentAircraft.registration, y, AeroPulseDisplayPalette::identifier);
    else if (inferredIndianRegistration(inferred))
        drawDataRow("REG?", inferred, y, AeroPulseDisplayPalette::caution);
    else if (currentAircraft.icao24.length())
        drawDataRow("ICAO", currentAircraft.icao24.c_str(), y, AeroPulseDisplayPalette::identifier);
    y += 9;

    // Prefer the compact type code; full model remains on the aircraft page.
    String model = compactModelName(currentAircraft.manufacturer, currentAircraft.model);
    if (currentAircraft.typecode[0]) {
        drawCenteredText(currentAircraft.typecode, y, AeroPulseDisplayPalette::data);
        y += 9;
    } else if (model.length()) {
        drawCenteredText(model.c_str(), y, AeroPulseDisplayPalette::data);
        y += 9;
    }
    const char* airline = currentAircraft.operatorName[0] ?
        currentAircraft.operatorName : currentAircraft.operatorIcao;
    if (airline[0] && y <= 55) {
        drawCenteredText(airline, y, AeroPulseDisplayPalette::label);
        y += 9;
    }
    if (y <= 55 && (!currentAircraft.registration[0] || !currentAircraft.typecode[0]))
        drawCenteredText(currentAircraft.registration[0] || currentAircraft.typecode[0] ||
                         model.length() ? "PARTIAL DB" : "NO AC DATA",
                         55, AeroPulseDisplayPalette::caution);
}

constexpr uint8_t DISPLAY_PAGE_COUNT = 4;

void drawCurrentPage()
{
    if (!currentAircraft.available)
    {
        drawStatusPage("FLIGHTWALL", "SEARCHING");
        return;
    }

    if (currentPage == 1 && !hasAircraftDetails()) currentPage = 2;
    switch (currentPage)
    {
        case 0: drawFlightOverviewPage(); break;
        case 1: drawAircraftDetailsPage(); break;
        case 2: drawPositionPage(); break;
        case 3: drawMotionPage(); break;
        default: currentPage = 0; drawFlightOverviewPage(); break;
    }
}

void refreshCurrentRoute()
{
    RouteInfo route = {};
    bool wasAvailable = routeAvailable;
    const bool available = resolveRoute(currentAircraft.available ? currentAircraft.icao24 : String(),
                                      currentAircraft.available ? currentAircraft.callsign : String(), route);
    routeAvailable = currentAircraft.available && available &&
                     route.origin.iata[0] && route.destination.iata[0];
    if (routeAvailable) currentRoute = route;
    if (!wasAvailable && routeAvailable) {
        currentPage = 0;
        lastPageChangeMs = millis();
        drawCurrentPage();
    } else if (wasAvailable && !routeAvailable && currentPage == 0) {
        drawCurrentPage();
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
        header.recordCount > 0 &&
        header.recordSize ==
            expectedRecordSize &&
        static_cast<uint64_t>(header.headerSize) +
            static_cast<uint64_t>(header.recordCount) *
            header.recordSize <= file.size();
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
        const uint64_t expectedSize =
            operatorHeader.headerSize +
            static_cast<uint64_t>(operatorHeader.recordCount) *
            operatorHeader.recordSize;

        operatorValid =
            operatorHeader.formatVersion == 1 &&
            operatorHeader.headerSize == 24 &&
            operatorHeader.recordCount > 0 &&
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
    uint32_t& iterations,
    bool& readError)
{
    readError = false;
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
            readError = true;
            Serial.printf("ERROR: Aircraft DB read failed at record %lu of %lu.\n",
                static_cast<unsigned long>(middle),
                static_cast<unsigned long>(aircraftHeader.recordCount));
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
    bool readError = false;

    const unsigned long lookupStarted =
        micros();

    result.databaseMatch =
        findAircraft(
            numericIcao,
            aircraftRecord,
            iterations,
            readError
        );

    if (!result.databaseMatch)
    {
        Serial.printf(
            readError ? "Aircraft lookup aborted after %lu iterations.\n" :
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

    const bool aircraftChanged =
        currentAircraft.available != newAircraft.available ||
        (newAircraft.available && (currentAircraft.icao24 != newAircraft.icao24 ||
                                   currentAircraft.callsign != newAircraft.callsign));

    if (aircraftChanged) {
        routeAvailable = false;
        currentRoute = {};
    }
    currentAircraft =
        newAircraft;

    evaluateWidebodyAlert(
        currentAircraft
    );

    if (aircraftChanged)
    {
        currentPage = 0;
        lastPageChangeMs = millis();
    }

    refreshCurrentRoute();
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
            "True track   : %.1f degrees\n",
            currentAircraft.headingDegrees
        );
    }
}

// =====================================================
// Arduino lifecycle
// =====================================================

// Release partial SD initialization before retrying. Never search unvalidated headers.
void resetDatabaseAfterFailure()
{
    if (aircraftFile) aircraftFile.close();
    if (typeFile) typeFile.close();
    if (stringsFile) stringsFile.close();
    if (operatorFile) operatorFile.close();
    if (operatorStringsFile) operatorStringsFile.close();
    SD_MMC.end();

    aircraftHeader = {};
    typeHeader = {};
    operatorHeader = {};
    stringsHeader = {};
    operatorStringsHeader = {};
    databaseReady = false;
}

bool tryCompleteStartup()
{
    if (!databaseReady)
    {
        if (!initializeDatabase())
        {
            resetDatabaseAfterFailure();
            Serial.println("Startup: database unavailable; will retry.");
            drawStatusPage("DATABASE", "RETRY");
            return false;
        }
        databaseReady = true;
    }

    // Local database readiness no longer depends on Wi-Fi connecting on time.
    if (!connectToWiFi())
    {
        Serial.println("Startup: Wi-Fi unavailable; will retry.");
        return false;
    }

    if (!ensureValidToken())
    {
        drawStatusPage("OPENSKY", "AUTH FAIL");
        Serial.println("Startup: authentication unavailable; will retry.");
        return false;
    }

    Serial.println("Startup complete: database, Wi-Fi and OpenSky ready.");
    drawStatusPage("FLIGHTWALL", "SEARCHING");
    beginRouteResolver();
    updateFlightWall();
    lastApiRequestMs = millis();
    lastPageChangeMs = millis();
    return true;
}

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
        Serial.println("Startup: display initialization failed.");
        return;
    }

    displayReady = true;

    // Initialize audio after the HUB75 display so the two
    // peripherals receive separate available hardware resources.
    initializeAudio();

    startupComplete = tryCompleteStartup();
    lastStartupAttemptMs = millis();
}

void loop()
{
    const unsigned long now =
        millis();

    if (!displayReady)
    {
        delay(1000);
        return;
    }

    if (!startupComplete)
    {
        if (now - lastStartupAttemptMs >= STARTUP_RETRY_MS)
        {
            startupComplete = tryCompleteStartup();
            lastStartupAttemptMs = millis();
        }
        delay(20);
        return;
    }

    if (now - lastPageChangeMs >=
        PAGE_DURATION_MS)
    {
        lastPageChangeMs = now;

        currentPage =
            (currentPage + 1) % DISPLAY_PAGE_COUNT;

        drawCurrentPage();
    }

    if (now - lastApiRequestMs >=
        API_REFRESH_MS)
    {
        lastApiRequestMs = now;

        updateFlightWall();
    }

    refreshCurrentRoute();
    delay(20);
}
