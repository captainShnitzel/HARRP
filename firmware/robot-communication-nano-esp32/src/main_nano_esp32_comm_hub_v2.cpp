// HARRP V2: two independent HRP2 clients on the robot AP.
// Wearable ARM -> Teensy UART; wearable FINGER -> palm UDP. No motor logic.
// See ../HARRP_V2_Communication_Protocol.md for the connection test.
#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <driver/uart.h>
#include <esp_wifi.h>
#include <esp_idf_version.h>
#if ESP_IDF_VERSION_MAJOR >= 5
#include <esp_wifi_ap_get_sta_list.h>
#else
#include <esp_netif_sta_list.h>
#endif
#include <atomic>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include "HARRPProtocol.h"
#include "HARRPNetwork.h"

#ifndef HARRP_NANO_READY_PIN
#define HARRP_NANO_READY_PIN D2
#endif
#ifndef HARRP_DIAGNOSTIC_LEVEL
#define HARRP_DIAGNOSTIC_LEVEL 2
#endif

namespace Config {
using namespace HARRPNetwork;
constexpr uint8_t MAX_WIFI_PEERS = 2;

// Hub-generated error code reported upstream to Wearable when Palm S3 disconnects
constexpr uint8_t ERR_CODE_PALM_DISCONNECTED = 22;

constexpr uint32_t UART_BAUD = 2000000;
constexpr uint32_t USB_BAUD = 115200;
constexpr uint8_t TEENSY_READY = D3; // Teensy GPIO27 -> Nano D3
constexpr int NANO_READY = HARRP_NANO_READY_PIN;
constexpr uint8_t LED_RED = ::LED_RED, LED_GREEN = ::LED_GREEN, LED_BLUE = ::LED_BLUE;
constexpr uint8_t DISPLAY_ONES[4] = {A0, A1, A2, A3};
constexpr uint8_t DISPLAY_TENS[4] = {A4, A5, A6, A7};
constexpr bool DISPLAY_ENABLED = true;
constexpr int DIAGNOSTIC_LEVEL = HARRP_DIAGNOSTIC_LEVEL;

constexpr size_t UART_RX_BYTES = 2048;
constexpr size_t UART_TX_BYTES = 1024;
constexpr size_t UART_BYTES_PER_PASS = 256;
constexpr size_t RX_READY_HEADROOM = 2 * HRP2::MAX_FRAME + 128;
constexpr uint32_t UART_PARTIAL_TIMEOUT_MS = 20;
constexpr uint8_t UDP_PACKETS_PER_PASS = 4;
constexpr uint8_t ERROR_FORWARD_SLOTS = 8;
constexpr uint8_t ERROR_LOG_SLOTS = 16;
constexpr uint8_t LINK_LOG_SLOTS = 8;
constexpr size_t USB_BYTES_PER_PASS = 96;

constexpr uint32_t WIFI_RETRY_MS = 2000;
constexpr uint32_t WIFI_HEALTH_MS = 250;
constexpr uint32_t COMMAND_MAX_AGE_MS = 250;  // Max queued lifetime for real-time frames
constexpr uint32_t DIAGNOSTIC_PERIOD_MS = 1000;

static_assert(UART_RX_BYTES > RX_READY_HEADROOM, "RX ring cannot grant a frame");
static_assert(DIAGNOSTIC_LEVEL >= 0 && DIAGNOSTIC_LEVEL <= 2, "Diagnostic level must be 0..2");
}

using HRP2::Frame;

struct PendingFrame {
  Frame frame;
  uint32_t enqueuedMs = 0;
  bool pending = false;
};

// Completely separated outbound slots (no shared buffers between subsystems)
PendingFrame toTeensyArm;          // ARM (0x00) -> Teensy via UART
PendingFrame toPalmFingers;        // FINGER (0x01) -> Palm ESP32-S3 via Port 5006
PendingFrame toWearableArmSensor;  // SENSOR (0x02) from Teensy -> Wearable via Port 5005
PendingFrame toWearablePalmSensor; // SENSOR (0x02) from Palm S3 -> Wearable via Port 5005

struct ErrorFrames {
  Frame frames[Config::ERROR_FORWARD_SLOTS];
  uint8_t head = 0;
  uint8_t count = 0;
} toWearableErrors; // ERROR (0x03) FIFO -> Wearable via Port 5005

struct Counters {
  uint32_t wearableUdpRx = 0, palmUdpRx = 0, uartAccepted = 0;
  uint32_t invalid = 0, crcErrors = 0, unsupported = 0, wrongDirection = 0;
  uint32_t replaced = 0, staleDropped = 0, uartTimeouts = 0;
  uint32_t noPalm = 0, stationLookupFailures = 0;
  uint32_t uartFramesSent = 0, wearableUdpTx = 0, palmUdpTx = 0;
  uint32_t errorEvents = 0, errorLogLost = 0, errorForwardLost = 0;
  uint32_t wifiRetries = 0, wearableSockFails = 0, palmSockFails = 0;
  uint32_t peerChanges = 0, linkLogLost = 0;
  uint32_t maxLoopUs = 0;
} counters;

struct UartHardwareCounters {
  std::atomic<uint32_t> bufferFull{0};
  std::atomic<uint32_t> fifoOverflow{0};
  std::atomic<uint32_t> frameErrors{0};
  std::atomic<uint32_t> parityErrors{0};
  std::atomic<uint32_t> breakErrors{0};
} uartHardwareCounters;

struct ErrorEvent { uint32_t receivedMs = 0; uint8_t code = 0; };
ErrorEvent errorLog[Config::ERROR_LOG_SLOTS];
uint8_t errorHead = 0, errorCount = 0;
bool hasDisplayedError = false;
uint8_t displayedError = 0;

enum class LinkEvent : uint8_t {
  ApUp,
  ApDown,
  WearableUp,
  WearableDown,
  PalmS3Up,
  PalmS3Down,
  WearableSocketDown,
  PalmSocketDown,
  ReadyUnconfigured,
  UartUnavailable
};
struct LinkReport { uint32_t receivedMs = 0; LinkEvent event = LinkEvent::ApDown; };
LinkReport linkLog[Config::LINK_LOG_SLOTS];
uint8_t linkHead = 0, linkCount = 0;
char usbLine[1280] = {};
size_t usbLength = 0, usbOffset = 0;
uint32_t lastStatusMs = 0;

struct IsolatedUdpChannel {
  WiFiUDP socket;
  const uint16_t localPort;
  bool socketReady = false;
  bool socketAttempted = false;
  uint32_t lastSocketAttemptMs = 0;

  bool peerKnown = false;
  IPAddress peerIp;
  uint16_t peerPort = 0;
  uint32_t lastRxMs = 0;
  uint32_t lastTxMs = 0;
  bool seenTx = false;

  explicit IsolatedUdpChannel(uint16_t port) : localPort(port) {}
};

IsolatedUdpChannel wearableChan(Config::WEARABLE_UDP_PORT); // Port 5005
IsolatedUdpChannel palmChan(Config::PALM_UDP_PORT);         // Port 5006
bool palmLinkLost = false; // Only after losing a previously registered palm.

std::atomic<uint32_t> wifiEvents{0};
constexpr uint32_t EVENT_AP_STOP = 1, EVENT_DISCONNECT = 2;
bool apReady = false;
bool wifiAttempted = false;
uint32_t lastWifiAttemptMs = 0, lastHealthMs = 0;

uint32_t lastUartMs = 0;
bool seenUart = false;
uint32_t lastUartTxMs = 0;
bool seenUartTx = false;

Frame uartRx, uartTx;
size_t uartTxOffset = 0;
bool uartTxActive = false;
uint32_t uartLastByteMs = 0;
bool uartInitialized = false, readyPinOkay = false;

void logLink(LinkEvent event) {
  if (linkCount == Config::LINK_LOG_SLOTS) {
    linkHead = (linkHead + 1) % Config::LINK_LOG_SLOTS;
    --linkCount;
    ++counters.linkLogLost;
  }
  LinkReport& report = linkLog[(linkHead + linkCount) % Config::LINK_LOG_SLOTS];
  report.receivedMs = millis();
  report.event = event;
  ++linkCount;
}

void retainError(const Frame& frame, bool latchDisplay = true) {
  if (errorCount == Config::ERROR_LOG_SLOTS) {
    errorHead = (errorHead + 1) % Config::ERROR_LOG_SLOTS;
    --errorCount;
    ++counters.errorLogLost;
  }
  ErrorEvent& event = errorLog[(errorHead + errorCount) % Config::ERROR_LOG_SLOTS];
  event.receivedMs = millis();
  event.code = frame.bytes[HRP2::HEADER_SIZE];
  ++errorCount;
  ++counters.errorEvents;
  if (latchDisplay) {
    displayedError = event.code;
    hasDisplayedError = true;
  }
}

void enqueueErrorToWearable(const Frame& frame) {
  if (toWearableErrors.count == Config::ERROR_FORWARD_SLOTS) {
    ++counters.errorForwardLost;
  } else {
    uint8_t tail = (toWearableErrors.head + toWearableErrors.count) % Config::ERROR_FORWARD_SLOTS;
    toWearableErrors.frames[tail] = frame;
    ++toWearableErrors.count;
  }
}

bool validated(const Frame& frame) {
  HRP2::Validation result = HRP2::validate(frame.bytes, frame.length);
  if (result == HRP2::Validation::Valid) return true;
  ++counters.invalid;
  if (result == HRP2::Validation::BadCrc) ++counters.crcErrors;
  if (result == HRP2::Validation::ReservedId) ++counters.unsupported;
  return false;
}

// A link-loss event is not a latched controller fault. It clears on re-registration.
void reportPalmLoss() {
  Frame error;
  const uint8_t code = Config::ERR_CODE_PALM_DISCONNECTED;
  if (!HRP2::encode(error, HRP2::ERROR, &code, 1)) return;
  retainError(error, false);
  if (wearableChan.peerKnown) enqueueErrorToWearable(error);
}

void publish(PendingFrame& slot, const Frame& frame) {
  if (slot.pending) ++counters.replaced;
  memcpy(slot.frame.bytes, frame.bytes, frame.length);
  slot.frame.length = frame.length;
  slot.enqueuedMs = millis();
  slot.pending = true;
}

bool isStale(const PendingFrame& slot, uint32_t now) {
  return uint32_t(now - slot.enqueuedMs) > Config::COMMAND_MAX_AGE_MS;
}

void resetWearablePeer() {
  if (wearableChan.peerKnown) {
    ++counters.peerChanges;
    logLink(LinkEvent::WearableDown);
  }
  wearableChan.peerKnown = false;
  wearableChan.peerIp = IPAddress(0, 0, 0, 0);
  wearableChan.peerPort = 0;
  wearableChan.seenTx = false;

  // Flush unsent commands & upstream feedback bound to the disconnected Wearable
  toTeensyArm.pending = false;
  toPalmFingers.pending = false;
  toWearableArmSensor.pending = false;
  toWearablePalmSensor.pending = false;
  counters.errorForwardLost += toWearableErrors.count;
  toWearableErrors.head = toWearableErrors.count = 0;
}

// Resets ONLY Palm S3 state & finger queues; Arm (Teensy) & Wearable remain unaffected
void resetPalmPeer() {
  const bool wasActive = palmChan.peerKnown;

  palmChan.peerKnown = false;
  palmChan.peerIp = IPAddress(0, 0, 0, 0);
  palmChan.peerPort = 0;
  palmChan.seenTx = false;

  // Flush ONLY Palm-related pending frames
  toPalmFingers.pending = false;
  toWearablePalmSensor.pending = false;

  // The known -> unknown transition itself debounces repeated checks.
  if (wasActive) {
    ++counters.peerChanges;
    logLink(LinkEvent::PalmS3Down);
    palmLinkLost = true;
    reportPalmLoss();
  }
}

void failWearableSocket() {
  if (wearableChan.socketReady) {
    ++counters.wearableSockFails;
    logLink(LinkEvent::WearableSocketDown);
  }
  wearableChan.socketReady = false;
  wearableChan.socket.stop();
  resetWearablePeer();
}

void failPalmSocket() {
  if (palmChan.socketReady) {
    ++counters.palmSockFails;
    logLink(LinkEvent::PalmSocketDown);
  }
  palmChan.socketReady = false;
  palmChan.socket.stop();
  resetPalmPeer();
}

// One consistent AP snapshot for both peers. A failed or incomplete DHCP
// lookup is not evidence that either station disconnected.
void reconcileDisconnectedStations() {
  wifi_sta_list_t stations = {};
  if (esp_wifi_ap_get_sta_list(&stations) != ESP_OK) {
    ++counters.stationLookupFailures;
    return;
  }
#if ESP_IDF_VERSION_MAJOR >= 5
  wifi_sta_mac_ip_list_t clients = {};
  const auto result = esp_wifi_ap_get_sta_list_with_ip(&stations, &clients);
#else
  esp_netif_sta_list_t clients = {};
  const auto result = esp_netif_get_sta_list(&stations, &clients);
#endif
  if (result != ESP_OK || clients.num != stations.num) {
    ++counters.stationLookupFailures;
    return;
  }
  bool wearablePresent = false, palmPresent = false;
  for (int i = 0; i < clients.num; ++i) {
    const uint32_t ip = clients.sta[i].ip.addr;
    if (ip == 0) return; // DHCP is still settling; the RX deadlines still apply.
    if (ip == uint32_t(wearableChan.peerIp)) wearablePresent = true;
    if (ip == uint32_t(palmChan.peerIp)) palmPresent = true;
  }
  // Discard any datagrams still queued for the departed station only.
  if (wearableChan.peerKnown && !wearablePresent) {
    resetWearablePeer();
    wearableChan.socket.stop();
    wearableChan.socketReady = wearableChan.socketAttempted = false;
  }
  if (palmChan.peerKnown && !palmPresent) {
    resetPalmPeer();
    palmChan.socket.stop();
    palmChan.socketReady = palmChan.socketAttempted = false;
  }
}

bool recentPeer(const IsolatedUdpChannel& chan, uint32_t now) {
  return chan.peerKnown && uint32_t(now - chan.lastRxMs) < Config::LINK_ACTIVITY_MS;
}

void expirePeers(uint32_t now) {
  // Keep sockets listening on silence. Flush the old lease before any rebind.
  if (wearableChan.peerKnown && !recentPeer(wearableChan, now)) resetWearablePeer();
  if (palmChan.peerKnown && !recentPeer(palmChan, now)) resetPalmPeer();
}

bool bindAndVerifyPeer(IsolatedUdpChannel& chan, const IsolatedUdpChannel& other,
                       LinkEvent upEvent, IPAddress ip, uint16_t port, uint32_t now) {
  expirePeers(now);
  if (port == 0 || uint32_t(ip) == 0 || (other.peerKnown && other.peerIp == ip)) return false;
  if (chan.peerKnown && (!(chan.peerIp == ip) || chan.peerPort != port)) return false;
  if (!chan.peerKnown) {
    ++counters.peerChanges;
    logLink(upEvent);
    chan.peerKnown = true;
    chan.peerIp = ip;
    chan.peerPort = port;
  }
  chan.lastRxMs = now;
  return true;
}

// 1. Wearable Channel Handler (Dedicated UDP Port 5005)
void handleWearableFrame(const Frame& frame, IPAddress ip, uint16_t port) {
  const uint8_t id = frame.bytes[4];
  PendingFrame* target = nullptr;
  bool errorFrame = false;

  switch (id) {
    case HRP2::ARM:
      target = &toTeensyArm;
      break;
    case HRP2::FINGER:
      target = &toPalmFingers;
      break;
    case HRP2::ERROR:
      errorFrame = true;
      break;
    default:
      ++counters.wrongDirection;
      return;
  }

  if (!bindAndVerifyPeer(wearableChan, palmChan, LinkEvent::WearableUp, ip, port, millis())) {
    ++counters.wrongDirection;
    return;
  }

  ++counters.wearableUdpRx;
  // Still refresh the wearable lease if only flex data is available.
  // Never replay a pre-registration finger command to the next palm.
  if (target == &toPalmFingers && !recentPeer(palmChan, millis())) {
    ++counters.noPalm;
    return;
  }

  if (target != nullptr) {
    publish(*target, frame);
  } else if (errorFrame) {
    retainError(frame);
  }
}

// 2. Palm ESP32-S3 Channel Handler (Dedicated UDP Port 5006)
// Accepts periodic SENSOR or ERROR frames for registration, link monitoring, and upstream telemetry.
void handlePalmFrame(const Frame& frame, IPAddress ip, uint16_t port) {
  const uint8_t id = frame.bytes[4];
  PendingFrame* target = nullptr;
  bool errorFrame = false;

  switch (id) {
    case HRP2::SENSOR:
      target = &toWearablePalmSensor; // Dedicated Palm sensor stream
      break;
    case HRP2::ERROR:
      errorFrame = true;
      break;
    default:
      ++counters.wrongDirection;
      return;
  }

  if (!bindAndVerifyPeer(palmChan, wearableChan, LinkEvent::PalmS3Up, ip, port, millis())) {
    ++counters.wrongDirection;
    return;
  }

  ++counters.palmUdpRx;
  palmLinkLost = false;
  // A metadata-only palm SENSOR is a local registration/heartbeat, not a
  // sensor sample for the wearable. Forward real sensor data unchanged.
  if (id == HRP2::SENSOR && frame.length ==
      HRP2::HEADER_SIZE + HRP2::METADATA_SIZE + HRP2::CRC_SIZE) return;

  if (target != nullptr) {
    publish(*target, frame);
  } else if (errorFrame) {
    retainError(frame);
    enqueueErrorToWearable(frame);
  }
}

// 3. Teensy 4.1 Channel Handler (Hardware UART0)
void handleUartFrame(const Frame& frame) {
  const uint8_t id = frame.bytes[4];
  PendingFrame* target = nullptr;
  bool errorFrame = false;

  switch (id) {
    case HRP2::SENSOR:
      target = &toWearableArmSensor; // Dedicated Teensy (Arm) sensor stream
      break;
    case HRP2::ERROR:
      errorFrame = true;
      break;
    default:
      ++counters.wrongDirection;
      return;
  }

  seenUart = true;
  lastUartMs = millis();
  ++counters.uartAccepted;

  if (target != nullptr) {
    publish(*target, frame);
  } else if (errorFrame) {
    retainError(frame);
    enqueueErrorToWearable(frame);
  }
}

void serviceUartTx() {
  if (!uartInitialized) return;
  if (uartTxActive && uartTxOffset == uartTx.length) {
    // Wait for physical completion without blocking other links.
    if (uart_wait_tx_done(UART_NUM_0, 0) != ESP_OK) return;
    uartTxActive = false;
    ++counters.uartFramesSent;
    lastUartTxMs = millis();
    seenUartTx = true;
  }
  // Leave the frame (and its original timestamp) in the latest-value slot
  // until at least one byte is written. READY or a zero write can delay it.
  if (!uartTxActive && !toTeensyArm.pending) return;
  if (!uartTxActive && isStale(toTeensyArm, millis())) {
    toTeensyArm.pending = false;
    ++counters.staleDropped;
    return;
  }
  const int capacity = Serial0.availableForWrite();
  if (capacity <= 0) return;
  if (!uartTxActive) {
    if (digitalRead(Config::TEENSY_READY) != HIGH) return;
    uartTx = toTeensyArm.frame;
    uartTxOffset = 0;
  }
  size_t count = uartTx.length - uartTxOffset;
  if (count > size_t(capacity)) count = size_t(capacity);
  if (count > Config::UART_BYTES_PER_PASS) count = Config::UART_BYTES_PER_PASS;
  const size_t written = Serial0.write(uartTx.bytes + uartTxOffset, count);
  if (!written) return;
  if (!uartTxActive) {
    toTeensyArm.pending = false;
    uartTxActive = true;
  }
  uartTxOffset += written; // Once started, finish this exact frame even if READY falls.
}

void updateNanoReady() {
  if (!readyPinOkay) return;
  int occupied = Serial0.available();
  bool ready = uartInitialized && occupied >= 0 &&
               size_t(occupied) <= Config::UART_RX_BYTES - Config::RX_READY_HEADROOM;
  digitalWrite(Config::NANO_READY, ready ? HIGH : LOW);
}

void discardUartPrefix(size_t count) {
  uartRx.length -= count;
  memmove(uartRx.bytes, uartRx.bytes + count, uartRx.length);
}

void parseUartBuffer() {
  while (uartRx.length >= 4) {
    if (memcmp(uartRx.bytes, HRP2::MAGIC, 4) != 0) { discardUartPrefix(1); continue; }
    if (uartRx.length < HRP2::HEADER_SIZE) return;
    HRP2::Validation headerResult = HRP2::validateHeader(uartRx.bytes);

    if (headerResult != HRP2::Validation::Valid) {
      ++counters.invalid;
      if (headerResult == HRP2::Validation::ReservedId)
        ++counters.unsupported;
      discardUartPrefix(1);
      continue;
    }
    size_t expected = HRP2::HEADER_SIZE + HRP2::read16(uartRx.bytes + 5) + HRP2::CRC_SIZE;
    if (uartRx.length < expected) return;
    HRP2::Validation result = HRP2::validate(uartRx.bytes, expected);
    if (result != HRP2::Validation::Valid) {
      ++counters.invalid;
      if (result == HRP2::Validation::BadCrc) ++counters.crcErrors;
      discardUartPrefix(1);
      continue;
    }
    Frame frame;
    frame.length = expected;
    memcpy(frame.bytes, uartRx.bytes, expected);
    discardUartPrefix(expected);
    handleUartFrame(frame);
  }
}

void serviceUartRx() {
  if (!uartInitialized) return;
  uint32_t now = millis();
  if (uartRx.length != 0 && Serial0.available() == 0 &&
      uint32_t(now - uartLastByteMs) > Config::UART_PARTIAL_TIMEOUT_MS) {
    discardUartPrefix(1);
    parseUartBuffer();
    uartRx.length = 0;
    ++counters.uartTimeouts;
  }
  updateNanoReady();
  for (size_t count = 0; count < Config::UART_BYTES_PER_PASS; ++count) {
    if (Serial0.available() <= 0) break;
    int value = Serial0.read();
    if (value < 0) break;
    uartLastByteMs = millis();
    uartRx.bytes[uartRx.length++] = uint8_t(value);
    parseUartBuffer();
  }
  updateNanoReady();
}

void failSocket(IsolatedUdpChannel& chan) {
  if (&chan == &palmChan) failPalmSocket();
  else failWearableSocket();
}

void serviceUdpRx(IsolatedUdpChannel& chan) {
  if (!chan.socketReady) return;
  for (uint8_t count = 0; count < Config::UDP_PACKETS_PER_PASS; ++count) {
    errno = 0;
    const int size = chan.socket.parsePacket();
    const int err = errno;
    if (size <= 0) {
      if (err != 0 && err != EAGAIN && err != EWOULDBLOCK && err != EINTR)
        failSocket(chan);
      return;
    }
    const IPAddress ip = chan.socket.remoteIP();
    const uint16_t port = chan.socket.remotePort();
    Frame frame;
    if (size > int(HRP2::MAX_FRAME) || chan.socket.read(frame.bytes, size_t(size)) != size) {
      chan.socket.flush();
      ++counters.invalid;
      continue;
    }
    frame.length = size_t(size);
    if (!validated(frame)) continue;
    if (&chan == &palmChan) handlePalmFrame(frame, ip, port);
    else handleWearableFrame(frame, ip, port);
  }
}

bool sendOnChannel(IsolatedUdpChannel& chan, const Frame& frame) {
  if (!chan.socketReady || !chan.peerKnown) return false;
  if (!chan.socket.beginPacket(chan.peerIp, chan.peerPort) ||
      chan.socket.write(frame.bytes, frame.length) != frame.length ||
      chan.socket.endPacket() != 1) {
    failSocket(chan);
    return false;
  }
  if (&chan == &palmChan) ++counters.palmUdpTx;
  else ++counters.wearableUdpTx;
  chan.lastTxMs = millis();
  chan.seenTx = true;
  return true;
}

void sendLatest(IsolatedUdpChannel& chan, PendingFrame& slot) {
  if (!slot.pending || !chan.socketReady || !chan.peerKnown) return;
  if (isStale(slot, millis())) {
    slot.pending = false;
    ++counters.staleDropped;
  } else if (sendOnChannel(chan, slot.frame)) {
    slot.pending = false;
  }
}

void serviceWearableUdpTx() {
  if (!wearableChan.socketReady || !wearableChan.peerKnown) return;
  // Bound each pass: one event, one arm snapshot, one palm snapshot.
  if (toWearableErrors.count != 0) {
    const Frame& frame = toWearableErrors.frames[toWearableErrors.head];
    if (!sendOnChannel(wearableChan, frame)) return;
    toWearableErrors.head = (toWearableErrors.head + 1) % Config::ERROR_FORWARD_SLOTS;
    --toWearableErrors.count;
  }

  sendLatest(wearableChan, toWearableArmSensor);
  sendLatest(wearableChan, toWearablePalmSensor);
}

void servicePalmUdpTx() {
  expirePeers(millis());
  sendLatest(palmChan, toPalmFingers);
}

void onWifiEvent(WiFiEvent_t event) {
  if (event == ARDUINO_EVENT_WIFI_AP_STOP) wifiEvents.fetch_or(EVENT_AP_STOP);
  if (event == ARDUINO_EVENT_WIFI_AP_STADISCONNECTED) wifiEvents.fetch_or(EVENT_DISCONNECT);
}

void maintainSocket(IsolatedUdpChannel& chan, LinkEvent downEvent, uint32_t& failCounter, uint32_t now) {
  if (chan.socketReady) return;
  if (chan.socketAttempted && uint32_t(now - chan.lastSocketAttemptMs) < Config::WIFI_RETRY_MS) return;
  chan.socketAttempted = true;
  chan.lastSocketAttemptMs = now;
  chan.socket.stop();
  chan.socketReady = chan.socket.begin(chan.localPort) == 1;
  if (!chan.socketReady) {
    ++failCounter;
    logLink(downEvent);
  }
}

void serviceWifi() {
  uint32_t now = millis();
  uint32_t events = wifiEvents.exchange(0);

  if (events & EVENT_AP_STOP) {
    if (apReady) logLink(LinkEvent::ApDown);
    apReady = false;
    failWearableSocket();
    failPalmSocket();
  }
  expirePeers(now);
  if ((events & EVENT_DISCONNECT) || uint32_t(now - lastHealthMs) >= Config::WIFI_HEALTH_MS) {
    lastHealthMs = now;
    if (apReady && (WiFi.getMode() != WIFI_AP || WiFi.softAPIP() == IPAddress(0, 0, 0, 0))) {
      apReady = false;
      logLink(LinkEvent::ApDown);
      failWearableSocket();
      failPalmSocket();
    }
    if (apReady && (wearableChan.peerKnown || palmChan.peerKnown))
      reconcileDisconnectedStations();
  }

  if (!apReady) {
    if (wifiAttempted && uint32_t(now - lastWifiAttemptMs) < Config::WIFI_RETRY_MS) return;
    wifiAttempted = true;
    lastWifiAttemptMs = now;
    ++counters.wifiRetries;

    WiFi.mode(WIFI_AP);
    apReady = WiFi.softAP(Config::AP_SSID, Config::AP_PASSWORD, 1, 0, Config::MAX_WIFI_PEERS);
    if (!apReady) return;
    logLink(LinkEvent::ApUp);
    wearableChan.socketAttempted = false;
    palmChan.socketAttempted = false;
  }

  maintainSocket(wearableChan, LinkEvent::WearableSocketDown, counters.wearableSockFails, now);
  maintainSocket(palmChan, LinkEvent::PalmSocketDown, counters.palmSockFails, now);
}

void writeGlyph(const uint8_t* pins, uint8_t glyph) {
  for (uint8_t i = 0; i < 4; ++i) digitalWrite(pins[i], (glyph >> i) & 1);
}
void showCode(uint8_t left, uint8_t right) {
  if (!Config::DISPLAY_ENABLED) return;
  static uint8_t previous = 0xFF;
  uint8_t code = uint8_t((left << 4) | right);
  if (code == previous) return;
  previous = code;
  writeGlyph(Config::DISPLAY_TENS, left);
  writeGlyph(Config::DISPLAY_ONES, right);
}

void serviceDisplayAndLeds() {
  uint32_t now = millis();

  // Both wireless peripherals are monitored via periodic RX activity
  bool wearableAlive = wearableChan.peerKnown &&
                       uint32_t(now - wearableChan.lastRxMs) < Config::LINK_ACTIVITY_MS;
  bool palmAlive = palmChan.peerKnown &&
                   uint32_t(now - palmChan.lastRxMs) < Config::LINK_ACTIVITY_MS;
  bool socketsOk = wearableChan.socketReady && palmChan.socketReady;

  bool uartRxRecent = seenUart && uint32_t(now - lastUartMs) < Config::LINK_ACTIVITY_MS;
  bool uartTxRecent = seenUartTx && uint32_t(now - lastUartTxMs) < Config::LINK_ACTIVITY_MS;
  bool uartAlive = uartInitialized && (uartRxRecent || uartTxRecent);

  if (hasDisplayedError) showCode(displayedError / 10, displayedError % 10);
  else if (!apReady || !socketsOk) showCode(13, 1); // E1: AP or isolated socket down
  else if (palmLinkLost) showCode(Config::ERR_CODE_PALM_DISCONNECTED / 10, Config::ERR_CODE_PALM_DISCONNECTED % 10);
  else if (!wearableAlive) showCode(0, 1);           // 01: Wearable inactive
  else if (!palmAlive) showCode(0, 2);               // 02: Palm S3 inactive/unregistered
  else if (!uartAlive) showCode(0, 3);               // 03: Teensy UART inactive
  else showCode(0, 7);                               // 07: All 3 links active

  bool blink = (now / 300) % 2 != 0;
  digitalWrite(Config::LED_RED, (apReady && socketsOk) ? HIGH : (blink ? LOW : HIGH));
  digitalWrite(Config::LED_GREEN, (wearableAlive && palmAlive && uartAlive) ? LOW : HIGH);
  digitalWrite(Config::LED_BLUE, (!wearableAlive || !palmAlive) && blink ? LOW : HIGH);
}

const char* linkName(LinkEvent event) {
  switch (event) {
    case LinkEvent::ApUp: return "AP_UP";
    case LinkEvent::ApDown: return "AP_DOWN";
    case LinkEvent::WearableUp: return "WEARABLE_UP";
    case LinkEvent::WearableDown: return "WEARABLE_DOWN";
    case LinkEvent::PalmS3Up: return "PALM_S3_UP";
    case LinkEvent::PalmS3Down: return "PALM_S3_DOWN";
    case LinkEvent::WearableSocketDown: return "WEARABLE_UDP_SOCKET_DOWN";
    case LinkEvent::PalmSocketDown: return "PALM_UDP_SOCKET_DOWN";
    case LinkEvent::ReadyUnconfigured: return "NANO_READY_UNCONFIGURED_OR_CONFLICTING";
    case LinkEvent::UartUnavailable: return "UART_INITIALIZATION_FAILED";
  }
  return "UNKNOWN";
}

void serviceUsbReports() {
  if (Config::DIAGNOSTIC_LEVEL == 0) return;
  if (!Serial) { usbOffset = 0; return; }
  if (usbLength == 0) {
    int length = 0;
    if (errorCount != 0) {
      const ErrorEvent& event = errorLog[errorHead];
      length = snprintf(usbLine, sizeof(usbLine), "ERROR ms=%lu code=%02u lost=%lu\n",
          (unsigned long)event.receivedMs, unsigned(event.code), (unsigned long)counters.errorLogLost);
      errorHead = (errorHead + 1) % Config::ERROR_LOG_SLOTS;
      --errorCount;
    } else if (linkCount != 0) {
      const LinkReport& report = linkLog[linkHead];
      length = snprintf(usbLine, sizeof(usbLine), "LINK ms=%lu %s\n",
                        (unsigned long)report.receivedMs, linkName(report.event));
      linkHead = (linkHead + 1) % Config::LINK_LOG_SLOTS;
      --linkCount;
    } else if (
      Config::DIAGNOSTIC_LEVEL >= 2 &&
      uint32_t(millis() - lastStatusMs) >= Config::DIAGNOSTIC_PERIOD_MS
    ) {
      const uint32_t now = millis();
      lastStatusMs = now;

      length = snprintf(
          usbLine,
          sizeof(usbLine),

          "wear_rx=%lu palm_rx=%lu uart_rx=%lu uart_tx=%lu wear_tx=%lu palm_tx=%lu "
          "bad=%lu crc=%lu reserved=%lu dir=%lu no_palm=%lu sta_lookup_fail=%lu "
          "replace=%lu stale=%lu err=%lu log_lost=%lu "
          "fwd_lost=%lu link_lost=%lu timeout=%lu "
          "wifi_retry=%lu wear_sock_fail=%lu palm_sock_fail=%lu loop_us=%lu "
          "nano_ready_pin=%d teensy_ready=%d nano_ready=%d "
          "pending_arm=%d pending_finger=%d pending_arm_sens=%d pending_palm_sens=%d err_q=%d "
          "uart_init=%d uart_tx_active=%d "
          "uart_rx_recent=%d uart_tx_recent=%d "
          "wear_known=%d wear_rx_recent=%d wear_tx_recent=%d "
          "palm_known=%d palm_rx_recent=%d palm_tx_recent=%d "
          "sta_num=%d uart_rx_queued=%d "
          "buf_full=%lu fifo_ovf=%lu frame_err=%lu "
          "parity_err=%lu break_err=%lu\n",

          (unsigned long)counters.wearableUdpRx,
          (unsigned long)counters.palmUdpRx,
          (unsigned long)counters.uartAccepted,
          (unsigned long)counters.uartFramesSent,
          (unsigned long)counters.wearableUdpTx,
          (unsigned long)counters.palmUdpTx,

          (unsigned long)counters.invalid,
          (unsigned long)counters.crcErrors,
          (unsigned long)counters.unsupported,
          (unsigned long)counters.wrongDirection,
          (unsigned long)counters.noPalm,
          (unsigned long)counters.stationLookupFailures,

          (unsigned long)counters.replaced,
          (unsigned long)counters.staleDropped,
          (unsigned long)counters.errorEvents,
          (unsigned long)counters.errorLogLost,
          (unsigned long)counters.errorForwardLost,
          (unsigned long)counters.linkLogLost,
          (unsigned long)counters.uartTimeouts,

          (unsigned long)counters.wifiRetries,
          (unsigned long)counters.wearableSockFails,
          (unsigned long)counters.palmSockFails,
          (unsigned long)counters.maxLoopUs,

          Config::NANO_READY,
          digitalRead(Config::TEENSY_READY),
          readyPinOkay ? digitalRead(Config::NANO_READY) : 0,

          int(toTeensyArm.pending),
          int(toPalmFingers.pending),
          int(toWearableArmSensor.pending),
          int(toWearablePalmSensor.pending),
          int(toWearableErrors.count),

          int(uartInitialized),
          int(uartTxActive),

          int(seenUart && uint32_t(now - lastUartMs) < Config::LINK_ACTIVITY_MS),
          int(seenUartTx && uint32_t(now - lastUartTxMs) < Config::LINK_ACTIVITY_MS),

          int(wearableChan.peerKnown),
          int(wearableChan.peerKnown && uint32_t(now - wearableChan.lastRxMs) < Config::LINK_ACTIVITY_MS),
          int(wearableChan.peerKnown && wearableChan.seenTx && uint32_t(now - wearableChan.lastTxMs) < Config::LINK_ACTIVITY_MS),

          int(palmChan.peerKnown),
          int(palmChan.peerKnown && uint32_t(now - palmChan.lastRxMs) < Config::LINK_ACTIVITY_MS),
          int(palmChan.peerKnown && palmChan.seenTx && uint32_t(now - palmChan.lastTxMs) < Config::LINK_ACTIVITY_MS),

          int(WiFi.softAPgetStationNum()),
          uartInitialized ? Serial0.available() : 0,

          (unsigned long)uartHardwareCounters.bufferFull.load(std::memory_order_relaxed),
          (unsigned long)uartHardwareCounters.fifoOverflow.load(std::memory_order_relaxed),
          (unsigned long)uartHardwareCounters.frameErrors.load(std::memory_order_relaxed),
          (unsigned long)uartHardwareCounters.parityErrors.load(std::memory_order_relaxed),
          (unsigned long)uartHardwareCounters.breakErrors.load(std::memory_order_relaxed)
      );
    }
    if (length > 0 && size_t(length) < sizeof(usbLine)) usbLength = size_t(length);
  }
  if (usbLength == 0) return;
  int capacity = Serial.availableForWrite();
  if (capacity <= 0) return;
  size_t count = usbLength - usbOffset;
  if (count > size_t(capacity)) count = size_t(capacity);
  if (count > Config::USB_BYTES_PER_PASS) count = Config::USB_BYTES_PER_PASS;
  usbOffset += Serial.write(reinterpret_cast<const uint8_t*>(usbLine + usbOffset), count);
  if (usbOffset == usbLength) usbOffset = usbLength = 0;
}

bool readyPinIsUsable() {
  if (Config::NANO_READY < 0 || Config::NANO_READY == Config::TEENSY_READY ||
      Config::NANO_READY == Config::LED_RED || Config::NANO_READY == Config::LED_GREEN ||
      Config::NANO_READY == Config::LED_BLUE || Config::NANO_READY == D0 || Config::NANO_READY == D1)
    return false;
  for (uint8_t i = 0; i < 4; ++i) {
    if (Config::NANO_READY == Config::DISPLAY_ONES[i] ||
        Config::NANO_READY == Config::DISPLAY_TENS[i]) return false;
  }
  return true;
}

void onUartReceiveError(hardwareSerial_error_t error) {
  switch (error) {
    case UART_BUFFER_FULL_ERROR:
      uartHardwareCounters.bufferFull.fetch_add(1, std::memory_order_relaxed);
      break;
    case UART_FIFO_OVF_ERROR:
      uartHardwareCounters.fifoOverflow.fetch_add(1, std::memory_order_relaxed);
      break;
    case UART_FRAME_ERROR:
      uartHardwareCounters.frameErrors.fetch_add(1, std::memory_order_relaxed);
      break;
    case UART_PARITY_ERROR:
      uartHardwareCounters.parityErrors.fetch_add(1, std::memory_order_relaxed);
      break;
    case UART_BREAK_ERROR:
      uartHardwareCounters.breakErrors.fetch_add(1, std::memory_order_relaxed);
      break;
    default:
      break;
  }
}

void setup() {
  readyPinOkay = readyPinIsUsable();
  if (readyPinOkay) {
    digitalWrite(Config::NANO_READY, LOW);
    pinMode(Config::NANO_READY, OUTPUT);
  }
  pinMode(Config::TEENSY_READY, INPUT_PULLDOWN);
  pinMode(Config::LED_RED, OUTPUT);
  pinMode(Config::LED_GREEN, OUTPUT);
  pinMode(Config::LED_BLUE, OUTPUT);
  digitalWrite(Config::LED_RED, HIGH);
  digitalWrite(Config::LED_GREEN, HIGH);
  digitalWrite(Config::LED_BLUE, HIGH);
  if (Config::DISPLAY_ENABLED) {
    for (uint8_t i = 0; i < 4; ++i) {
      pinMode(Config::DISPLAY_ONES[i], OUTPUT);
      pinMode(Config::DISPLAY_TENS[i], OUTPUT);
    }
    showCode(0, 0);
  }
  if (Config::DIAGNOSTIC_LEVEL > 0) {
    Serial.begin(Config::USB_BAUD);
    Serial.setTxTimeoutMs(0);
  }
  if (!readyPinOkay) logLink(LinkEvent::ReadyUnconfigured);
  WiFi.onEvent(onWifiEvent);
  size_t rxSize = Serial0.setRxBufferSize(Config::UART_RX_BYTES);
  size_t txSize = Serial0.setTxBufferSize(Config::UART_TX_BYTES);
  Serial0.begin(Config::UART_BAUD);
  uartInitialized = rxSize >= Config::UART_RX_BYTES && txSize >= Config::UART_TX_BYTES &&
                    uart_is_driver_installed(UART_NUM_0);
  if (!uartInitialized) {
    logLink(LinkEvent::UartUnavailable);
  } else {
    Serial0.onReceiveError(onUartReceiveError);
  }
  serviceWifi();
  updateNanoReady();
}

void loop() {
  uint32_t startUs = micros();
  updateNanoReady();
  serviceWifi();
  serviceUartRx();
  serviceUartTx();
  serviceUdpRx(palmChan);
  serviceUdpRx(wearableChan);
  serviceUartTx();
  serviceUartRx();
  servicePalmUdpTx();
  serviceWearableUdpTx();
  serviceDisplayAndLeds();
  serviceUsbReports();
  updateNanoReady();
  uint32_t elapsedUs = uint32_t(micros() - startUs);
  if (elapsedUs > counters.maxLoopUs) counters.maxLoopUs = elapsedUs;
}
