#pragma once

// =============================================================================
//  drivers/lora_mission — SX127x LoRa mission-upload receiver (VSPI)
//
//  Receives waypoints as small chunked packets, assembles them into a mission
//  buffer, and ACKs each chunk. Shares VSPI with the SD card (CS arbitration).
//
//  Packet layout (14 bytes): [seq][total][x:f32][y:f32][z:f32]
//  ACK (2 bytes): [0xA5][seq]
// =============================================================================

#include <Arduino.h>
#include <SPI.h>
#include "lora_telem_proto.h"

namespace lora_mission {

constexpr uint8_t  MAX_WAYPOINTS = 32;

struct Waypoint { float x, y, z; };

bool begin(SPIClass* spi);

// Poll for incoming chunks; call frequently. Assembles + ACKs.
void poll();

// Start asynchronous TX. poll() switches back to continuous RX after TX done.
bool sendRaw(const uint8_t* buf, uint16_t len);
bool transmitting();

void setUplinkHandler(void (*cb)(const uint8_t* buf, int len, float snr));

bool     missionReady();
uint16_t waypointCount();
bool     getWaypoint(uint16_t i, Waypoint& wp);
bool     healthy();

}  // namespace lora_mission
