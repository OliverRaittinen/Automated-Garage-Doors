#ifndef GARAGE_DOOR_PASSWORD_REMOTEXY_ARDUINO_BLE_STREAM_H
#define GARAGE_DOOR_PASSWORD_REMOTEXY_ARDUINO_BLE_STREAM_H

/*
  Adapted from RemoteXY 4.1.11.

  The MIT License (MIT)
  Copyright (c) 2014-2025 Evgenii Shemanuev

  Permission is hereby granted, free of charge, to any person obtaining a copy
  of this software and associated documentation files (the "Software"), to deal
  in the Software without restriction, including without limitation the rights
  to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
  copies of the Software, and to permit persons to whom the Software is
  furnished to do so, subject to the following conditions:

  The above copyright notice and this permission notice shall be included in
  all copies or substantial portions of the Software.

  THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
  IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
  FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
  AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
  LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
  OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
  SOFTWARE.
*/

#include <ArduinoBLE.h>
#include <RemoteXY.h>

// Adapted from RemoteXY 4.1.11's MIT-licensed ArduinoBLE stream. That stream
// does not expose a way to discard its receive ring at a raw BLE peer boundary.
// This Uno R4 adapter adds resetForLinkBoundary(), which also drops queued
// replies so bytes belonging to one central cannot reach the next one. Keep
// the project pinned to RemoteXY 4.1.11 when updating this adapter.

constexpr uint16_t kPasswordRemoteXYCharacteristicSize = 20u;
constexpr uint16_t kPasswordRemoteXYReceiveBufferSize = 1024u;

constexpr uint16_t kPasswordRemoteXYSendBufferSize =
    kPasswordRemoteXYCharacteristicSize;

class PasswordRemoteXYArduinoBleStream;

namespace password_remotexy_transport_detail {
static PasswordRemoteXYArduinoBleStream* activeStream = nullptr;
static void onBleWritten(BLEDevice central, BLECharacteristic characteristic);
}  // namespace password_remotexy_transport_detail

class PasswordRemoteXYArduinoBleStream : public CRemoteXYStream {
 public:
  explicit PasswordRemoteXYArduinoBleStream(const char* bleDeviceName)
      : failed_(false),
        physicalConnected_(false),
        service_(nullptr),
        rxCharacteristic_(nullptr),
        txCharacteristic_(nullptr),
        txDescriptor_(nullptr),
        receiveBufferStart_(0u),
        receiveBufferPush_(0u),
        receiveBufferCount_(0u),
        sendBufferPush_(0u),
        sendBufferPop_(0u),
        sendBufferCount_(0u),
        sendEnded_(false) {
    using namespace password_remotexy_transport_detail;
    activeStream = this;

    if (!BLE.begin()) {
      failed_ = true;
      return;
    }

    BLE.setLocalName(bleDeviceName);
    BLE.setDeviceName(bleDeviceName);

    service_ = new BLEService(
        "6E400001-B5A3-F393-E0A9-E50E24DCCA9E");
    rxCharacteristic_ = new BLECharacteristic(
        "6E400002-B5A3-F393-E0A9-E50E24DCCA9E",
        BLEWriteWithoutResponse, kPasswordRemoteXYCharacteristicSize);
    txCharacteristic_ = new BLECharacteristic(
        "6E400003-B5A3-F393-E0A9-E50E24DCCA9E",
        BLENotify, kPasswordRemoteXYCharacteristicSize);
    const uint8_t descriptorValue[2] = {0u, 0u};
    txDescriptor_ = new BLEDescriptor(
        "2902", descriptorValue, sizeof(descriptorValue));

    if (service_ == nullptr || rxCharacteristic_ == nullptr ||
        txCharacteristic_ == nullptr || txDescriptor_ == nullptr) {
      failed_ = true;
      return;
    }

    BLE.setAdvertisedService(*service_);
    txCharacteristic_->addDescriptor(*txDescriptor_);
    service_->addCharacteristic(*rxCharacteristic_);
    service_->addCharacteristic(*txCharacteristic_);
    rxCharacteristic_->setEventHandler(
        BLEWritten, password_remotexy_transport_detail::onBleWritten);
    BLE.addService(*service_);
    rxCharacteristic_->writeValue(static_cast<uint8_t>(0u));
    txCharacteristic_->writeValue(static_cast<uint8_t>(0u));
    BLE.advertise();
  }

  void resetForLinkBoundary(bool rawConnected) {
    receiveBufferStart_ = 0u;
    receiveBufferPush_ = 0u;
    receiveBufferCount_ = 0u;
    resetSendBuffer();
    physicalConnected_ = rawConnected;
  }

  void write(uint8_t byte) override {
    // A packet left in CRemoteXYWire can finish dispatching in the same engine
    // call that observes a disconnect. Drop that reply instead of allowing the
    // stock full-buffer loop to wait forever with no central attached.
    if (failed_ || !physicalConnected_) return;

    sendEnded_ = false;
    BLE.poll();
    if (sendBufferCount_ >= kPasswordRemoteXYSendBufferSize) {
      flushOnePacket();
      if (sendBufferCount_ >= kPasswordRemoteXYSendBufferSize) return;
    }
    sendBuffer_[sendBufferPush_++] = byte;
    if (sendBufferPush_ >= kPasswordRemoteXYSendBufferSize) {
      sendBufferPush_ = 0u;
    }
    ++sendBufferCount_;
  }

  void flush() override {
    flushOnePacket();
    sendEnded_ = true;
  }

  void handler() override {
    if (failed_) return;

    const bool rawConnected = BLE.connected();
    if (rawConnected) {
      if (!physicalConnected_) {
        resetForLinkBoundary(true);
      }
      if ((sendEnded_ && sendBufferCount_ > 0u) ||
          sendBufferCount_ >= kPasswordRemoteXYCharacteristicSize) {
        flushOnePacket();
      }
    } else if (physicalConnected_) {
      physicalConnected_ = false;
    }

    BLE.poll();
    while (receiveBufferCount_ > 0u) {
      const uint8_t byte = receiveBuffer_[receiveBufferStart_++];
      if (receiveBufferStart_ >= kPasswordRemoteXYReceiveBufferSize) {
        receiveBufferStart_ = 0u;
      }
      --receiveBufferCount_;
      notifyReadByteListener(byte);
    }
  }

  void onBleWritten() {
    if (failed_ || rxCharacteristic_ == nullptr) return;

    uint8_t packet[kPasswordRemoteXYCharacteristicSize];
    const uint8_t count = rxCharacteristic_->readValue(
        packet, kPasswordRemoteXYCharacteristicSize);
    for (uint8_t index = 0u; index < count; ++index) {
      receiveBuffer_[receiveBufferPush_++] = packet[index];
      if (receiveBufferPush_ >= kPasswordRemoteXYReceiveBufferSize) {
        receiveBufferPush_ = 0u;
      }
      if (receiveBufferCount_ < kPasswordRemoteXYReceiveBufferSize) {
        ++receiveBufferCount_;
      } else {
        ++receiveBufferStart_;
        if (receiveBufferStart_ >= kPasswordRemoteXYReceiveBufferSize) {
          receiveBufferStart_ = 0u;
        }
      }
    }
  }

 private:
  void resetSendBuffer() {
    sendBufferPush_ = 0u;
    sendBufferPop_ = 0u;
    sendBufferCount_ = 0u;
    sendEnded_ = false;
  }

  void flushOnePacket() {
    if (!physicalConnected_ || sendBufferCount_ == 0u ||
        txCharacteristic_ == nullptr) {
      return;
    }

    uint8_t packet[kPasswordRemoteXYCharacteristicSize];
    const uint16_t count =
        sendBufferCount_ <= kPasswordRemoteXYCharacteristicSize
            ? sendBufferCount_ : kPasswordRemoteXYCharacteristicSize;
    for (uint16_t index = 0u; index < count; ++index) {
      packet[index] = sendBuffer_[sendBufferPop_++];
      if (sendBufferPop_ >= kPasswordRemoteXYSendBufferSize) {
        sendBufferPop_ = 0u;
      }
    }
    sendBufferCount_ -= count;
    txCharacteristic_->writeValue(packet, count);
    BLE.poll();
  }

  bool failed_;
  bool physicalConnected_;
  BLEService* service_;
  BLECharacteristic* rxCharacteristic_;
  BLECharacteristic* txCharacteristic_;
  BLEDescriptor* txDescriptor_;

  uint8_t receiveBuffer_[kPasswordRemoteXYReceiveBufferSize];
  uint16_t receiveBufferStart_;
  uint16_t receiveBufferPush_;
  uint16_t receiveBufferCount_;

  uint8_t sendBuffer_[kPasswordRemoteXYSendBufferSize];
  uint16_t sendBufferPush_;
  uint16_t sendBufferPop_;
  uint16_t sendBufferCount_;
  bool sendEnded_;
};

namespace password_remotexy_transport_detail {
static void onBleWritten(BLEDevice central, BLECharacteristic characteristic) {
  (void)central;
  (void)characteristic;
  if (activeStream != nullptr) activeStream->onBleWritten();
}
}  // namespace password_remotexy_transport_detail

#endif
