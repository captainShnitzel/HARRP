// HARRP V2 palm: communications only. No motor, encoder, or homing code.
#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <esp_random.h>
#ifndef HARRP_PALM_GREEN_LED_PIN
#include <esp32-hal-rgb-led.h>
#endif
#include <atomic>
#include <cerrno>
#include "HARRPNetwork.h"
#include "HARRPProtocol.h"

namespace Palm {
using namespace HARRPNetwork;
constexpr uint32_t WIFI_RETRY_MS = 5000;
constexpr uint32_t UDP_RETRY_MS = 500;
constexpr uint32_t REPORT_MS = 1000;
constexpr uint32_t LED_HALF_PERIOD_MS = 500;
constexpr uint8_t RX_BUDGET = 4;

WiFiUDP udp;
IPAddress localIp, hubIp;
std::atomic<bool> lostStation{false};
bool online = false, bound = false, fingerRecent = false;
bool greenOn = false;
uint32_t session = 0, sequence = 0;
uint32_t lastJoin = 0, lastBind = 0, lastBeat = 0, lastReport = 0, lastFinger = 0;
uint32_t heartbeats = 0, fingers = 0, rejected = 0, socketErrors = 0;

void setGreen(bool on) {
#ifdef HARRP_PALM_GREEN_LED_PIN
  digitalWrite(HARRP_PALM_GREEN_LED_PIN, on ? HIGH : LOW);
#else
  // Standalone palm board marked RGB@IO48. V1 wiring uses GPIO48 for MUX S2.
  constexpr uint8_t RGB_PIN = 48;
  neopixelWrite(RGB_PIN, 0, on ? 16 : 0, 0);
#endif
  greenOn = on;
}

void updateStatusLed(uint32_t now) {
  static bool blinking = false;
  static uint32_t lastToggle = 0;
  const bool waiting = online && !fingerRecent;
  bool next = online;
  if (waiting) {
    if (blinking && uint32_t(now - lastToggle) < LED_HALF_PERIOD_MS) return;
    lastToggle = now;
    next = !greenOn; // Start on when joining, off when traffic stops.
  }
  blinking = waiting;
  if (next != greenOn) setGreen(next);
}

void onWifiEvent(WiFiEvent_t event) {
  if (event == ARDUINO_EVENT_WIFI_STA_DISCONNECTED) lostStation.store(true);
}

void join(uint32_t now) {
  lastJoin = now;
  Serial.printf("PALM joining %s (DHCP)\n", AP_SSID);
  WiFi.begin(AP_SSID, AP_PASSWORD);
}

void closeSocket() {
  udp.stop();
  bound = false;
  fingerRecent = false;
}

void socketFailure(uint32_t now) {
  closeSocket();
  lastBind = now;
  ++socketErrors;
  Serial.println("PALM UDP error; retrying");
}

bool maintainLink(uint32_t now) {
  const bool lost = lostStation.exchange(false);
  const bool connected = WiFi.status() == WL_CONNECTED;
  const IPAddress ip = connected ? WiFi.localIP() : IPAddress();
  const IPAddress gateway = connected ? WiFi.gatewayIP() : IPAddress();
  const bool ready = connected && uint32_t(ip) != 0 && uint32_t(gateway) != 0;

  if (online && (lost || !ready || !(localIp == ip) || !(hubIp == gateway))) {
    closeSocket();
    online = false;
    Serial.println("PALM Wi-Fi lost or DHCP address changed");
  }
  if (!ready) {
    if (uint32_t(now - lastJoin) >= WIFI_RETRY_MS) join(now);
    return false;
  }
  if (!online) {
    online = true;
    localIp = ip;
    hubIp = gateway;
    lastBind = now - UDP_RETRY_MS;
    Serial.printf("PALM Wi-Fi connected: ip=%s hub=%s:%u RSSI=%ld dBm\n",
                  localIp.toString().c_str(), hubIp.toString().c_str(),
                  unsigned(PALM_UDP_PORT), (long)WiFi.RSSI());
  }
  if (!bound && uint32_t(now - lastBind) >= UDP_RETRY_MS) {
    lastBind = now;
    if (udp.begin(PALM_UDP_PORT) != 1) {
      socketFailure(now);
      return false;
    }
    bound = true;
    lastBeat = now - PALM_HEARTBEAT_MS; // Register without waiting for a command.
    lastReport = now - REPORT_MS;
    // Radio is up. Only a reboot changes the producer session, not a rejoin.
    while (session == 0) session = esp_random();
  }
  return bound;
}

void sendHeartbeat(uint32_t now) {
  if (uint32_t(now - lastBeat) < PALM_HEARTBEAT_MS) return;
  lastBeat = now;
  uint8_t payload[HRP2::METADATA_SIZE];
  HRP2::write32(payload, session);
  HRP2::write32(payload + 4, sequence++);
  HRP2::write32(payload + 8, now);
  HRP2::Frame frame;
  if (!HRP2::encode(frame, HRP2::SENSOR, payload, sizeof(payload)) ||
      !udp.beginPacket(hubIp, PALM_UDP_PORT) ||
      udp.write(frame.bytes, frame.length) != frame.length ||
      udp.endPacket() != 1) {
    socketFailure(now);
    return;
  }
  ++heartbeats; // Local send success only. HRP2 has no ACK.
}

void receiveFingerTraffic(uint32_t now) {
  // Check the envelope only. Never interpret or apply a movement command.
  for (uint8_t n = 0; n < RX_BUDGET; ++n) {
    errno = 0;
    const int size = udp.parsePacket();
    const int err = errno;
    if (size <= 0) {
      if (err && err != EAGAIN && err != EWOULDBLOCK && err != EINTR) socketFailure(now);
      return;
    }
    HRP2::Frame frame;
    if (!(udp.remoteIP() == hubIp) || udp.remotePort() != PALM_UDP_PORT ||
        size > int(HRP2::MAX_FRAME) || udp.read(frame.bytes, size_t(size)) != size) {
      udp.flush();
      ++rejected;
      continue;
    }
    if (HRP2::validate(frame.bytes, size_t(size)) != HRP2::Validation::Valid ||
        frame.bytes[4] != HRP2::FINGER) {
      ++rejected;
      continue;
    }
    ++fingers;
    lastFinger = now;
    fingerRecent = true;
  }
}

void service(uint32_t now) {
  if (maintainLink(now)) {
    sendHeartbeat(now);
    if (bound) receiveFingerTraffic(now);
  }
  if (uint32_t(now - lastFinger) >= LINK_ACTIVITY_MS) fingerRecent = false;
  updateStatusLed(now);

  if (!bound || uint32_t(now - lastReport) < REPORT_MS) return;
  lastReport = now;
  Serial.printf("PALM wifi=UP rssi=%lddBm heartbeat_tx=%lu finger_rx=%lu "
                "finger_recent=%u rejected=%lu udp_errors=%lu\n",
                (long)WiFi.RSSI(), (unsigned long)heartbeats, (unsigned long)fingers,
                unsigned(fingerRecent), (unsigned long)rejected, (unsigned long)socketErrors);
}
} // namespace Palm

void setup() {
  Serial.begin(115200);
#ifdef HARRP_PALM_GREEN_LED_PIN
  pinMode(HARRP_PALM_GREEN_LED_PIN, OUTPUT);
#endif
  Palm::setGreen(false);
  WiFi.persistent(false);
  WiFi.onEvent(Palm::onWifiEvent);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  Palm::join(millis());
}

void loop() {
  Palm::service(millis());
  delay(2);
}
