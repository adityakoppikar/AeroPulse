#include "route_resolver.h"
#include <ArduinoJson.h>
#include <WiFi.h>
#include <esp_http_client.h>
#include <esp_crt_bundle.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include <time.h>
#include <math.h>
#include <string.h>
#include <new>
#include <sdkconfig.h>

namespace {
constexpr uint32_t HIT_TTL = 60UL * 60 * 1000;
constexpr uint32_t MISS_TTL = 15UL * 60 * 1000;
constexpr uint32_t ERROR_TTL = 60UL * 1000;
constexpr uint32_t RATE_TTL = 5UL * 60 * 1000;
constexpr size_t CACHE_SIZE = 128;
constexpr size_t MAX_BODY = 4096;
enum class Status : uint8_t { Empty, Found, Missing, Error, RateLimited };

struct Key {
    char icao[7];
    char callsign[9];
};

struct Response {
    Key key;
    RouteInfo data;
    Status status;
    int httpStatus;
};

struct CacheEntry {
    Response response;
    uint32_t stored;
    uint32_t touched;
};

struct HttpBody {
    char text[MAX_BODY + 1];
    size_t size;
    bool overflow;
};

CacheEntry cache[CACHE_SIZE] = {};
QueueHandle_t requests = nullptr;
QueueHandle_t responses = nullptr;
bool busy = false;
bool started = false;
bool rateLimited = false;
bool hasRequested = false;
uint32_t lastRequest = 0;
uint32_t rateLimitStart = 0;

bool sameKey(const Key& a, const Key& b)
{
    return strcmp(a.icao, b.icao) == 0 && strcmp(a.callsign, b.callsign) == 0;
}

bool makeKey(const String& address, const String& callsign, Key& key)
{
    if (address.length() != 6 || callsign.length() == 0 || callsign.length() > 8)
        return false;
    for (size_t i = 0; i < 6; ++i) {
        char c = address[i];
        if (c >= 'a' && c <= 'f') c -= 'a' - 'A';
        if (!((c >= '0' && c <= '9') || (c >= 'A' && c <= 'F'))) return false;
        key.icao[i] = c;
    }
    for (size_t i = 0; i < callsign.length(); ++i) {
        char c = callsign[i];
        if (c >= 'a' && c <= 'z') c -= 'a' - 'A';
        if (!((c >= '0' && c <= '9') || (c >= 'A' && c <= 'Z'))) return false;
        key.callsign[i] = c;
    }
    return true;
}

uint32_t ttl(Status status)
{
    switch (status) {
        case Status::Found: return HIT_TTL;
        case Status::Missing: return MISS_TTL;
        case Status::RateLimited: return RATE_TTL;
        default: return ERROR_TTL;
    }
}

bool fresh(const CacheEntry& entry, uint32_t now)
{
    return entry.response.status != Status::Empty &&
           uint32_t(now - entry.stored) < ttl(entry.response.status);
}

void store(const Response& result, uint32_t now)
{
    for (CacheEntry& entry : cache) {
        if (entry.response.status != Status::Empty && sameKey(entry.response.key, result.key)) {
            entry = {result, now, now};
            return;
        }
    }
    size_t victim = 0;
    uint32_t oldest = 0;
    for (size_t i = 0; i < CACHE_SIZE; ++i) {
        if (!fresh(cache[i], now)) {
            victim = i;
            break;
        }
        uint32_t age = now - cache[i].touched;
        if (age >= oldest) {
            oldest = age;
            victim = i;
        }
    }
    cache[victim] = {result, now, now};
}

bool copyCode(const char* input, char* output, size_t capacity, size_t length)
{
    if (!input || strlen(input) != length || length >= capacity) return false;
    for (size_t i = 0; i < length; ++i) {
        char c = input[i];
        if (!((c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9'))) return false;
    }
    memcpy(output, input, length);
    output[length] = 0;
    return true;
}

void copyCity(const char* input, char (&out)[24])
{
    size_t n = 0;
    if (input) for (size_t i = 0; input[i] && n < sizeof(out) - 1; ++i) {
        unsigned char c = input[i];
        if (c >= 'a' && c <= 'z') c -= 'a' - 'A';
        if ((c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') ||
            c == ' ' || c == '-' || c == '.') out[n++] = static_cast<char>(c);
    }
    out[n] = 0;
}

bool readAirport(JsonVariantConst json, RouteAirport& airport)
{
    if (!json.is<JsonObjectConst>()) return false;
    copyCode(json["iata_code"].as<const char*>(), airport.iata, sizeof(airport.iata), 3);
    copyCode(json["icao_code"].as<const char*>(), airport.icao, sizeof(airport.icao), 4);
    copyCity(json["municipality"].as<const char*>(), airport.city);
    return airport.iata[0] || airport.icao[0];
}

bool coordinates(JsonVariantConst airport, double& lat, double& lon)
{
    if (!airport["latitude"].is<double>() || !airport["longitude"].is<double>()) return false;
    lat = airport["latitude"].as<double>();
    lon = airport["longitude"].as<double>();
    return isfinite(lat) && isfinite(lon) && fabs(lat) <= 90 && fabs(lon) <= 180;
}

uint32_t greatCircle(double lat1, double lon1, double lat2, double lon2)
{
    constexpr double rad = 0.017453292519943295;
    double a = pow(sin((lat2 - lat1) * rad / 2), 2) +
        cos(lat1 * rad) * cos(lat2 * rad) * pow(sin((lon2 - lon1) * rad / 2), 2);
    if (a < 0) a = 0;
    if (a > 1) a = 1;
    return static_cast<uint32_t>(lround(12742.0 * asin(sqrt(a))));
}

esp_err_t onHttpEvent(esp_http_client_event_t* event)
{
    if (event->event_id != HTTP_EVENT_ON_DATA || event->data_len <= 0) return ESP_OK;
    auto* body = static_cast<HttpBody*>(event->user_data);
    size_t n = static_cast<size_t>(event->data_len);
    if (n > MAX_BODY - body->size) {
        body->overflow = true;
        return ESP_FAIL;
    }
    memcpy(body->text + body->size, event->data, n);
    body->size += n;
    body->text[body->size] = 0;
    return ESP_OK;
}

Response lookup(const Key& key)
{
    Response result = {};
    result.key = key;
    result.status = Status::Error;
    if (WiFi.status() != WL_CONNECTED || time(nullptr) < 1700000000) return result;
#if defined(CONFIG_MBEDTLS_CERTIFICATE_BUNDLE) && CONFIG_MBEDTLS_CERTIFICATE_BUNDLE
    char url[80];
    snprintf(url, sizeof(url), "https://api.adsbdb.com/v0/callsign/%s", key.callsign);
    // Body is allocated on heap, not on the FreeRTOS task stack.
    HttpBody* body = new (std::nothrow) HttpBody{};
    if (!body) return result;
    esp_http_client_config_t config = {};
    config.url = url;
    config.timeout_ms = 3000;
    config.crt_bundle_attach = esp_crt_bundle_attach;
    config.disable_auto_redirect = true;
    config.event_handler = onHttpEvent;
    config.user_data = body;
    config.user_agent = "AeroPulse/route-resolver (github.com/adityakoppikar/AeroPulse)";
    esp_http_client_handle_t client = esp_http_client_init(&config);
    if (!client) { delete body; return result; }
    esp_err_t error = esp_http_client_perform(client);
    result.httpStatus = esp_http_client_get_status_code(client);
    esp_http_client_cleanup(client);
    if (result.httpStatus == 429) result.status = Status::RateLimited;
    else if (error == ESP_OK && !body->overflow) {
        JsonDocument document;
        if (!deserializeJson(document, body->text, body->size)) {
            const char* message = document["response"].as<const char*>();
            if ((result.httpStatus == 404 || result.httpStatus == 200) &&
                message && strcmp(message, "unknown callsign") == 0)
                result.status = Status::Missing;
            else if (result.httpStatus == 200) {
                JsonVariantConst route = document["response"]["flightroute"];
                const char* returned = route["callsign_icao"].as<const char*>();
                const char* alternate = route["callsign"].as<const char*>();
                if (((returned && strcmp(returned, key.callsign) == 0) ||
                     (alternate && strcmp(alternate, key.callsign) == 0)) &&
                    route["midpoint"].isNull() &&
                    readAirport(route["origin"], result.data.origin) &&
                    readAirport(route["destination"], result.data.destination)) {
                    const char* number = route["callsign_iata"].as<const char*>();
                    if (number && strlen(number) > 0 && strlen(number) < sizeof(result.data.flightNumber))
                        copyCode(number, result.data.flightNumber, sizeof(result.data.flightNumber), strlen(number));
                    double lat1, lon1, lat2, lon2;
                    if (coordinates(route["origin"], lat1, lon1) &&
                        coordinates(route["destination"], lat2, lon2)) {
                        result.data.directDistanceKm = greatCircle(lat1, lon1, lat2, lon2);
                        result.data.hasDistance = true;
                    }
                    result.status = Status::Found;
                } else if (!route.isNull()) {
                    result.status = Status::Missing; // ambiguous or incomplete mapping
                }
            }
        }
    }
    delete body;
#else
    // Do not silently fall back to insecure TLS when the board lacks a CA bundle.
    result.httpStatus = -2;
#endif
    return result;
}

void routeWorker(void*)
{
    Key key = {};
    for (;;) {
        if (xQueueReceive(requests, &key, portMAX_DELAY) == pdTRUE) {
            Response result = lookup(key);
            xQueueSend(responses, &result, portMAX_DELAY);
        }
    }
}
} // namespace

void beginRouteResolver()
{
    if (started) return;
    started = true;
    configTime(0, 0, "pool.ntp.org", "time.google.com");
    Serial.println("Route: waiting for TLS clock synchronization.");
#if !defined(CONFIG_MBEDTLS_CERTIFICATE_BUNDLE) || !CONFIG_MBEDTLS_CERTIFICATE_BUNDLE
    Serial.println("Route: certificate bundle unavailable; secure route lookups disabled.");
    return;
#endif
    requests = xQueueCreate(1, sizeof(Key));
    responses = xQueueCreate(1, sizeof(Response));
    if (!requests || !responses ||
        xTaskCreate(routeWorker, "RouteResolver", 8192, nullptr, 1, nullptr) != pdPASS) {
        if (requests) vQueueDelete(requests);
        if (responses) vQueueDelete(responses);
        requests = responses = nullptr;
        Serial.println("Route: worker unavailable; continuing without route data.");
    }
}

bool resolveRoute(const String& icao24, const String& callsign, RouteInfo& result)
{
    uint32_t now = millis();
    if (!requests || !responses) return false;
    Response response = {};
    if (xQueueReceive(responses, &response, 0) == pdTRUE) {
        busy = false;
        store(response, now);
        if (response.status == Status::RateLimited) {
            rateLimited = true;
            rateLimitStart = now;
        }
        const char* status = response.status == Status::Found ? "found" :
            response.status == Status::Missing ? "unavailable" :
            response.status == Status::RateLimited ? "rate limited" : "request failed";
        Serial.printf("Route: %s HTTP %d %s\n", response.key.callsign,
                      response.httpStatus, status);
        if (response.status == Status::Found)
            Serial.printf("Route: %s -> %s\n",
                response.data.origin.iata[0] ? response.data.origin.iata : response.data.origin.icao,
                response.data.destination.iata[0] ? response.data.destination.iata : response.data.destination.icao);
    }
    Key key = {};
    if (!makeKey(icao24, callsign, key)) return false;
    for (CacheEntry& entry : cache) {
        if (fresh(entry, now) && sameKey(entry.response.key, key)) {
            entry.touched = now;
            if (entry.response.status != Status::Found) return false;
            result = entry.response.data;
            return true;
        }
    }
    if (rateLimited && uint32_t(now - rateLimitStart) >= RATE_TTL) rateLimited = false;
    if (!busy && !rateLimited && (!hasRequested || uint32_t(now - lastRequest) >= 30000UL) &&
        WiFi.status() == WL_CONNECTED &&
        time(nullptr) >= 1700000000 && xQueueSend(requests, &key, 0) == pdTRUE) {
        busy = true;
        hasRequested = true;
        lastRequest = now;
        Serial.printf("Route: requesting %s\n", key.callsign);
    }
    return false;
}
