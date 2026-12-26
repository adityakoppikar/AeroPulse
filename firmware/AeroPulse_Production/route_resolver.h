#pragma once
#include <Arduino.h>

struct RouteAirport {
    char iata[4];
    char icao[5];
    char city[24];
};

struct RouteInfo {
    char flightNumber[9];
    RouteAirport origin;
    RouteAirport destination;
    uint32_t directDistanceKm;
    bool hasDistance;
};

// All public functions are called only from the Arduino loop/setup.
// The worker owns its HTTPS client and communicates through POD queues.
void beginRouteResolver();
bool resolveRoute(const String& icao24, const String& callsign, RouteInfo& result);
