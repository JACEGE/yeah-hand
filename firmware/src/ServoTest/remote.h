// SPDX-License-Identifier: GPL-3.0-or-later
/*
The link between ServoTest and the computer. Wi-Fi by default; Bluetooth with
  arduino-cli compile --build-property compiler.cpp.extra_flags=-DREMOTE_BLUETOOTH ...
Both offer the same functions, so the rest of the sketch does not know which one is used.

Wi-Fi: WebSocket server on port 81. The board joins a network (yeahhand.local) or opens its own
hotspot (192.168.4.1). Name, password and access token come over USB from tools/wifi_setup.py and stay in the flash of the board, never in this file.
A client first sends "AUTH <token>". Then it has to send "PING" all the time (answer "PONG"): a movement stops when
the client that started it has been silent for LINK_TIMEOUT_MS.
*/
#pragma once
#include <Arduino.h>

#ifdef REMOTE_BLUETOOTH
#include "BluetoothSerial.h"

class Remote : public Print {
 public:
  static const bool LOG_AT_START = false;  // readable in a Bluetooth terminal

  void begin() {
    bt.begin("YeahHand-Test");
    bt.setTimeout(50);
  }
  bool available() { return bt.available(); }
  bool hasClient() { return bt.hasClient(); }
  bool connected() { return bt.hasClient(); }
  String readLine() { return bt.readStringUntil('\n'); }
  void dropInput() {
    delay(50);  // rest of the line
    while (bt.available()) bt.read();
  }
  size_t write(uint8_t c) override { return bt.write(c); }
  size_t write(const uint8_t *data, size_t size) override { return bt.write(data, size); }

 private:
  BluetoothSerial bt;
};

#else
#include <ESPmDNS.h>
#include <Preferences.h>
#include <WebSocketsServer.h>
#include <WiFi.h>

const unsigned long LINK_TIMEOUT_MS = 1500;
const unsigned long CLIENT_TIMEOUT_MS = 5000;
const int LINE_MAX_LEN = 160;
const int COMMAND_MAX_LEN = 32;
const int MIN_TOKEN_LEN = 16;

/// The network runs in a task of its own on the other core. A slow network can therefore never
/// delay the current and stall checks: the two sides only exchange lines through queues.
class Remote : public Print {
 public:
  static const bool LOG_AT_START = true;

  Remote() : server(81) {}

  void begin() {
    Serial.setRxBufferSize(512);
    Serial.begin(115200);
    commands = xQueueCreate(8, COMMAND_MAX_LEN);
    lines = xQueueCreate(40, LINE_MAX_LEN);
    xTaskCreatePinnedToCore([](void *self) { static_cast<Remote *>(self)->run(); }, "remote", 8192, this, 1, nullptr, 0);
  }

  bool available() { return uxQueueMessagesWaiting(commands) > 0; }

  /// Is the client that sent the last command still there?
  bool hasClient() {
    int n = commander;
    return n >= 0 && allowed[n] && millis() - lastSeen[n] < LINK_TIMEOUT_MS;
  }

  /// Is anybody there who wants to see values?
  bool connected() {
    for (int n = 0; n < WEBSOCKETS_SERVER_CLIENT_MAX; n++)
      if (allowed[n]) return true;
    return false;
  }

  String readLine() {
    char text[COMMAND_MAX_LEN] = "";
    xQueueReceive(commands, text, 0);
    return text;
  }

  void dropInput() {
    delay(50);
    xQueueReset(commands);
  }

  /// Collects a line and hands it to the network task. Measured values are dropped if it is slow.
  size_t write(uint8_t c) override {
    if (c == '\r') return 1;
    if (c != '\n') {
      if (length < LINE_MAX_LEN - 1) line[length++] = c;
      return 1;
    }
    line[length] = 0;
    length = 0;
    bool isData = strncmp(line, "DATA ", 5) == 0;
    if (!isData || uxQueueSpacesAvailable(lines) > 20) xQueueSend(lines, line, isData ? 0 : pdMS_TO_TICKS(50));
    return 1;
  }
  size_t write(const uint8_t *data, size_t size) override {
    for (size_t i = 0; i < size; i++) write(data[i]);
    return size;
  }

 private:
  WebSocketsServer server;
  Preferences store;
  QueueHandle_t commands, lines;
  String token, setup;
  bool online = false;
  bool hotspot = false;
  volatile bool allowed[WEBSOCKETS_SERVER_CLIENT_MAX] = {};
  bool occupied[WEBSOCKETS_SERVER_CLIENT_MAX] = {};  // connected, with or without token
  volatile unsigned long lastSeen[WEBSOCKETS_SERVER_CLIENT_MAX] = {};
  volatile int commander = -1;
  char line[LINE_MAX_LEN];
  int length = 0;

  void run() {
    store.begin("wifi");
    WiFi.persistent(false);
    WiFi.setAutoReconnect(true);
    WiFi.setHostname("yeahhand");
    connect();
    server.onEvent([this](uint8_t n, WStype_t type, uint8_t *data, size_t size) { onEvent(n, type, data, size); });
    server.begin();
    char text[LINE_MAX_LEN];
    while (true) {
      readSetup();
      watchNetwork();
      server.loop();
      dropSilentClients();
      for (int i = 0; i < 10 && xQueueReceive(lines, text, 0); i++) broadcast(text);
      delay(2);
    }
  }

  void connect() {
    token = store.getString("token", "");
    String ssid = store.getString("ssid", "");
    if (ssid.isEmpty()) {
      Serial.println("WIFI not set up");
      return;
    }
    String password = store.getString("password", "");
    hotspot = store.getBool("hotspot", false);
    WiFi.disconnect();
    WiFi.softAPdisconnect();
    WiFi.mode(hotspot ? WIFI_AP : WIFI_STA);
    WiFi.setSleep(false);
    if (!hotspot) {
      WiFi.begin(ssid.c_str(), password.c_str());
    } else if (!WiFi.softAP(ssid.c_str(), password.c_str())) {
      hotspot = false;
      Serial.println("WIFI hotspot failed");
    }
  }

  String address() { return (hotspot ? WiFi.softAPIP() : WiFi.localIP()).toString(); }

  void watchNetwork() {
    bool now = hotspot || WiFi.status() == WL_CONNECTED;
    if (now == online) return;
    online = now;
    if (now) {
      MDNS.end();
      MDNS.begin("yeahhand");
      Serial.printf("WIFI connected %s\n", address().c_str());
    } else {
      Serial.println("WIFI lost");
    }
  }

  /// USB: "WIFI <network>\t<password>\t<token>" stores the access, "SPOT <name>\t..." the same for an
  /// own hotspot, "STATUS" shows the address.
  void readSetup() {
    while (Serial.available()) {
      char c = Serial.read();
      if (c != '\n') {
        if (c != '\r' && setup.length() < 200) setup += c;
        continue;
      }
      int a = setup.indexOf('\t');
      int b = setup.indexOf('\t', a + 1);
      if ((setup.startsWith("WIFI ") || setup.startsWith("SPOT ")) && a > 5 && b > a && (int)setup.length() - b - 1 >= MIN_TOKEN_LEN) {
        store.putBool("hotspot", setup.startsWith("SPOT "));
        store.putString("ssid", setup.substring(5, a));
        store.putString("password", setup.substring(a + 1, b));
        store.putString("token", setup.substring(b + 1));
        server.disconnect();  // the old token is not valid any more
        online = false;
        Serial.println("WIFI stored");
        connect();
      } else if (setup == "STATUS") {
        Serial.printf("STATUS wifi=%s ip=%s\n", !online ? "off" : hotspot ? "hotspot" : "connected", address().c_str());
      } else {
        Serial.println("ERR");
      }
      setup = "";
    }
  }

  /// A computer that changed its network never says goodbye. Its connection would keep one of the few places.
  void dropSilentClients() {
    for (int n = 0; n < WEBSOCKETS_SERVER_CLIENT_MAX; n++) {
      if (!occupied[n] || millis() - lastSeen[n] < CLIENT_TIMEOUT_MS) continue;
      allowed[n] = false;
      occupied[n] = false;
      server.disconnect(n);
    }
  }

  void broadcast(const char *text) {
    for (int n = 0; n < WEBSOCKETS_SERVER_CLIENT_MAX; n++)
      if (allowed[n]) server.sendTXT(n, text);
  }

  void onEvent(uint8_t n, WStype_t type, uint8_t *data, size_t size) {
    if (n >= WEBSOCKETS_SERVER_CLIENT_MAX) return;
    if (type == WStype_CONNECTED || type == WStype_DISCONNECTED) {
      allowed[n] = false;
      occupied[n] = type == WStype_CONNECTED;
      lastSeen[n] = millis();
    }
    if (type != WStype_TEXT) return;
    const char *text = reinterpret_cast<const char *>(data);
    if (!allowed[n]) {
      if (token.length() >= MIN_TOKEN_LEN && strncmp(text, "AUTH ", 5) == 0 && token == text + 5) {
        lastSeen[n] = millis();
        allowed[n] = true;
        server.sendTXT(n, "OK AUTH");
      } else {
        server.sendTXT(n, "ERR AUTH");
        server.disconnect(n);
      }
      return;
    }
    lastSeen[n] = millis();
    if (size == 0) return;
    if (strcmp(text, "PING") == 0) {
      server.sendTXT(n, "PONG");  // tells the client that the board still has power
      return;
    }
    char command[COMMAND_MAX_LEN];
    strlcpy(command, text, sizeof(command));
    commander = n;
    // If the queue is full, it is not empty: that stops a movement as well.
    xQueueSend(commands, command, 0);
    char echo[COMMAND_MAX_LEN + 2];
    snprintf(echo, sizeof(echo), "> %s", command);
    broadcast(echo);
  }
};
#endif
