//reads the signal of the safety sensor for obstruction.
#include "hc_sr04_reader.h"
#include <Arduino.h>

HcSr04Reader::HcSr04Reader(uint8_t triggerPin, uint8_t echoPin)
    : triggerPin_(triggerPin), echoPin_(echoPin) {}

void HcSr04Reader::begin() {
  pinMode(triggerPin_, OUTPUT);
  digitalWrite(triggerPin_, LOW);
  pinMode(echoPin_, INPUT);
  measurement_.begin(micros());
  attachInterruptParam(digitalPinToInterrupt(echoPin_), captureEcho,
      CHANGE, this);
}

void HcSr04Reader::update(uint32_t nowUs, uint32_t nowMs) {
  // Copy a complete result atomically so the two edges cannot be mixed with
  // another measurement. Preserve the caller's interrupt state.
  const uint32_t interruptState = __get_PRIMASK();
  __disable_irq();
  const HcSr04EchoPulse pulse{
      echoReady_, widthUs_, fellAtUs_, measuredAtMs_};
  echoReady_ = false;
  if (measurement_.echoTimedOut(nowUs)) captureArmed_ = false;
  __set_PRIMASK(interruptState);

  // A completed echo is checked against its captured time before checking
  // whether the main loop has arrived after the timeout.
  measurement_.update(nowUs, nowMs, pulse);
  if (!measurement_.measurementDue(nowUs)) return;

  digitalWrite(triggerPin_, LOW);
  delayMicroseconds(kHcSr04TriggerLowUs);
  digitalWrite(triggerPin_, HIGH);
  delayMicroseconds(kHcSr04TriggerPulseUs);

  __disable_irq();
  sawRise_ = false;
  echoReady_ = false;
  captureArmed_ = true;
  digitalWrite(triggerPin_, LOW);
  measurement_.triggered(micros());
  __set_PRIMASK(interruptState);
}

DistanceSample HcSr04Reader::latest(uint32_t nowMs) const {
  return measurement_.latest(nowMs);
}

void HcSr04Reader::captureEcho(void* context) {
  auto* reader = static_cast<HcSr04Reader*>(context);
  if (!reader->captureArmed_) return;

  const uint32_t nowUs = micros();
  if (digitalRead(reader->echoPin_) == HIGH) {
    reader->riseUs_ = nowUs;
    reader->sawRise_ = true;
  } else if (reader->sawRise_) {
    reader->widthUs_ = nowUs - reader->riseUs_;
    reader->fellAtUs_ = nowUs;
    reader->measuredAtMs_ = millis();
    reader->echoReady_ = true;
    reader->captureArmed_ = false;
  }
}
