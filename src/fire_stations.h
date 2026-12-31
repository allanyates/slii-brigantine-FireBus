// Station definitions shared by the controller and the stations.
#pragma once
#include "firebus_protocol.h"

typedef enum {
  FOREPEAK,
  POS_MESS,
  MIDSHIP_MESS,
  GALLEY,
  WARDROOM,
  CAPTAINS_CABIN,
  ENGINE_ROOM,
  AFTPEAK,
  DECKHOUSE,
  ALL_STATIONS
} stationLocation_t;

#define STATION_COUNT 9
static_assert(STATION_COUNT == ALL_STATIONS && STATION_COUNT == firebus::MAX_STATIONS,
              "station count, location list and bus size must agree");

typedef enum {
  STATION_TYPE_SMALL,
  STATION_TYPE_LARGE
} stationType_t;

typedef enum {
  SILENCE_LED_OFF,
  SILENCE_LED_ON,
  SILENCE_LED_BLINK,
  SILENCE_LED_DOUBLEBLINK,
  SILENCE_LED_NOP
} ledState_t;

static const char* const STATION_NAMES[STATION_COUNT] = {
  "Forepeak", "PO's Mess", "Midship Mess", "Galley", "Wardroom",
  "Captain's Cabin", "Engine Room", "Aftpeak", "Deckhouse" };

// Fits the controller's display column
static const char* const STATION_SHORT_NAMES[STATION_COUNT] = {
  "Forepeak", "PO's Mess", "Midship Mess", "Galley", "Wardroom",
  "Capn's Cabin", "Engine Room", "Aftpeak", "Deckhouse" };
