#pragma once
#include <stdint.h>

#ifndef HARRP_ROBOT_WIFI_PASSWORD
#if __has_include("HARRPSecrets.h")
#include "HARRPSecrets.h"
#else
#error "Copy HARRPSecrets.example.h to HARRPSecrets.h and set the robot Wi-Fi password."
#endif
#endif

// Shared by the Nano AP and the palm station. Lab configuration only.
// Keep the separate wearable configuration in sync when changing credentials.
namespace HARRPNetwork {
constexpr char AP_SSID[] = "robot";
constexpr char AP_PASSWORD[] = HARRP_ROBOT_WIFI_PASSWORD;
static_assert(sizeof(AP_PASSWORD) >= 9 && sizeof(AP_PASSWORD) <= 64,
              "Set an 8-63 byte Wi-Fi password in the local HARRPSecrets.h");
constexpr uint16_t WEARABLE_UDP_PORT = 5005;
constexpr uint16_t PALM_UDP_PORT = 5006;
constexpr uint32_t LINK_ACTIVITY_MS = 1000;
constexpr uint32_t PALM_HEARTBEAT_MS = 200;
static_assert(PALM_HEARTBEAT_MS < LINK_ACTIVITY_MS, "Heartbeat must refresh the link");
} // namespace HARRPNetwork
