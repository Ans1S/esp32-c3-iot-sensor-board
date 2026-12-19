#include <cassert>
#include "environmental_sensor.h"
void testRadioTick() { ++testMillis; }
bool railEnabled = false, expired = false;
std::vector<bool> railTransitions;
unsigned failedConversions = 0, conversions = 0;
bool ccsResetSucceeded = true;
sensor::EnvironmentalReading conversion() {
  sensor::EnvironmentalReading reading{};
  reading.valid = ++conversions > failedConversions;
  return reading;
}
uint8_t startedAddress = 0;
using Type = lil::protocol::EnvironmentalSensorType;
Type startedType = Type::kAutoDetect;
namespace sensor {
void PowerController::sensorPower(bool enabled) { railEnabled = enabled; railTransitions.push_back(enabled); }
void beginMeasurementBudget(uint32_t) { expired = false; }
void endMeasurementBudget() {}
bool measurementBudgetExpired() { return expired; }
void measurementWaitUs(uint32_t us) { delay((us + 999) / 1000); }
bool Bme280Driver::begin(uint8_t address) { startedAddress = address; startedType = Type::kBme280; return true; }
EnvironmentalReading Bme280Driver::read() { return conversion(); }
bool Bme680Driver::begin(uint8_t address, float, bool isBme688) { startedAddress = address; startedType = isBme688 ? Type::kBme688 : Type::kBme680; return true; }
EnvironmentalReading Bme680Driver::read() { return conversion(); }
EnvironmentalReading Bme680Driver::readMaintenance() { return conversion(); }
void Bme680Driver::prepareForDeepSleep(uint32_t, const Bme680Driver*) {}
uint32_t Bme680Driver::recommendedSleepSeconds(uint32_t fallback) const { return fallback; }
bool Bme680Driver::clearInactiveState() { return !Preferences::failClear; }
bool Bme680Driver::clearPersistentState() { return !Preferences::failClear; }
bool Lsm6dsoxDriver::begin(uint8_t address) { startedAddress = address; startedType = Type::kLsm6dsox; return true; }
EnvironmentalReading Lsm6dsoxDriver::read(bool) { return {}; }
bool PrecisionSensors::begin(Type type, uint8_t address) { startedAddress = address; startedType = type; return true; }
EnvironmentalReading PrecisionSensors::read(bool) { return {}; }
bool PrecisionSensors::probe(Type type, uint8_t& address) {
  const uint8_t probeAddress = type == Type::kTmp117 ? 0x48 : 0x57;
  if (!Wire.hasDevice(probeAddress)) return false;
  address = probeAddress; return true;
}
void ExtendedSensors::clearCcs811Baseline() {}
bool ExtendedSensors::resetCcs811() { return ccsResetSucceeded; }
bool ExtendedSensors::setCcs811Interval(uint32_t) { return true; }
bool ExtendedSensors::begin(Type type, uint8_t address) { startedAddress = address; startedType = type; return true; }
EnvironmentalReading ExtendedSensors::read() { return conversion(); }
EnvironmentalReading ExtendedSensors::readContinuous() { return conversion(); }
bool ExtendedSensors::probe(Type type, uint8_t& address) {
  const uint8_t probeAddress = type == Type::kAs7341 ? 0x39 : type == Type::kVl53l1x ? 0x29 : 0x5A;
  if (!Wire.hasDevice(probeAddress)) return false;
  address = probeAddress; return true;
}
}
int main() {
  sensor::PowerController power;
  sensor::EnvironmentalSensor sensor;
  Wire.devices = {{0x76,0x61},{0x77,0x60}};
  const uint32_t fastStartMs = millis();
  assert(sensor.begin(power,Type::kBme280,0));
  assert(millis() - fastStartMs == 12 && Wire.clocks.size() == 1);
  assert(startedAddress == 0x77 && startedType == Type::kBme280);
  sensor.end(); assert(!railEnabled);
  assert(sensor.begin(power,Type::kAutoDetect,0));
  assert(startedAddress == 0x76 && startedType == Type::kBme680);
  sensor.end();
  Wire.devices = {{0x76,0x61}};
  for (int variant : {-1, 2, 255, 1, 0}) {
    Wire.variants[0x76] = variant;
    const bool expected = variant == 0 || variant == 1;
    assert(sensor.begin(power,Type::kAutoDetect,0) == expected);
    if (expected) assert(startedType == (variant == 1 ? Type::kBme688 : Type::kBme680));
    sensor.end();
  }
  struct Module { uint8_t address, chipId, variant; Type type; };
  const Module modules[] = {
    {0x76,0x58,0,Type::kBmp280}, {0x77,0x60,0,Type::kBme280},
    {0x76,0x61,0,Type::kBme680}, {0x77,0x61,1,Type::kBme688},
    {0x6b,0x6c,0,Type::kLsm6dsox}, {0x48,1,0,Type::kTmp117},
    {0x57,1,0,Type::kMax30102}, {0x39,1,0,Type::kAs7341},
    {0x29,1,0,Type::kVl53l1x}, {0x5a,0x81,0,Type::kCcs811}
  };
  for (const auto& module : modules) {
    Wire.devices = {{module.address,module.chipId}};
    Wire.variants[module.address] = module.variant;
    startedType = Type::kAutoDetect;
    assert(sensor.begin(power,Type::kAutoDetect,0,sensor::EnvironmentalSensor::StartMode::PairedWake));
    assert(sensor.detectedType() == module.type);
    if (lil::protocol::isLiveSensor(module.type)) assert(startedType == Type::kAutoDetect);
    sensor.end();
    const auto transitions = railTransitions.size();
    sensor.end();
    assert(!railEnabled && railTransitions.size() == transitions);
    assert(sensor.begin(power,Type::kAutoDetect,0) && sensor.detectedType() == module.type);
    sensor.end();
  }
  Wire.devices = {{0x57,0x15}};
  startedType = Type::kAutoDetect;
  assert(sensor.begin(power,Type::kAutoDetect,0,sensor::EnvironmentalSensor::StartMode::Discovery));
  assert(sensor.detectedType() == Type::kMax30102 && startedType == Type::kAutoDetect);
  sensor.end();
  Wire.variants.clear();
  // A slow selected module must be retried even if a different chip responds.
  Wire.clocks.clear();
  Wire.devices = {{0x76,0x60},{0x48,0x01}};
  Wire.readyOnBeginCount = {{0x48,2}};
  assert(sensor.begin(power,Type::kTmp117,0));
  assert(Wire.clocks.size() == 2 && startedType == Type::kTmp117 &&
      sensor.detectedType() == Type::kTmp117);
  Wire.readyOnBeginCount.clear();
  // begin() must shut down an active previous driver before changing types.
  railTransitions.clear();
  const uint32_t transitionStartMs = millis();
  Wire.devices = {{0x57,0x15}};
  assert(sensor.begin(power,Type::kMax30102,0));
  assert(railTransitions == std::vector<bool>({false,true}));
  assert(millis() - transitionStartMs == 112 && startedType == Type::kMax30102);
  sensor.end();
  Wire.devices = {{0x76,0x60},{0x77,0x61}};
  assert(sensor.begin(power,Type::kBme680,0));
  assert(startedAddress == 0x77 && startedType == Type::kBme680);
  sensor.end();
  Wire.devices = {{0x76,0x61}};
  assert(!sensor.begin(power,Type::kBme280,0));
  assert(sensor.detectedType() == Type::kBme680 && !railEnabled);
  sensor.end();
  Wire.devices.clear();
  assert(!sensor.begin(power,Type::kBme280,0));
  assert(!railEnabled && sensor.detectedType() == Type::kAutoDetect &&
      sensor.read().sensorType == Type::kBme280);
  sensor.end();
  Wire.devices = {{0x57,0x15}};
  assert(sensor.begin(power,Type::kMax30102,0));
  assert(Wire.clocks.back() == 100000);
  sensor.end(); assert(!railEnabled && padMode[4] == INPUT && padMode[5] == INPUT);
  Wire.devices = {{0x76,0x61}};
  Wire.failNextBegin = true;
  assert(sensor.begin(power,Type::kBme680,0));
  assert(sensor.detectedType() == Type::kBme680 && railEnabled);
  sensor.end();
  Wire.beginFails = true;
  assert(!sensor.begin(power,Type::kMax30102,0) && !railEnabled);
  assert(padMode[4] == INPUT && padMode[5] == INPUT);
  Wire.beginFails = false;
  assert(sensor.begin(power,Type::kDisabled,0) && !railEnabled && sensor.read().valid);
  sensor.end();
  Wire.devices = {{0x5A,0x81}};
  assert(sensor.begin(power,Type::kCcs811,0));
  ccsResetSucceeded = false;
  assert(!sensor.clearIaqState(true));  // Explicit reset requires the running module.
  assert(sensor.clearIaqState());       // Unpairing/replacement only clears stored state.
  sensor.end();
  for (auto type : {Type::kBme280, Type::kBme680}) {
    Wire.devices = {{0x77, uint8_t(type == Type::kBme280 ? 0x60 : 0x61)}};
    for (unsigned failures : {0U, 1U, 2U}) {
      conversions = 0;
      failedConversions = failures;
      assert(sensor.begin(power,type,0));
      railTransitions.clear();
      assert(sensor.readForReport(0).valid == (failures < 2));
      assert(conversions == (failures ? 2U : 1U));
      assert(railTransitions == (failures ? std::vector<bool>{false,true} : std::vector<bool>{}));
      sensor.end();
    }
    Wire.failNextBegin = true;
    conversions = 0; failedConversions = 1;
    assert(sensor.begin(power,type,0));
    assert(!sensor.readForReport(0).valid && conversions == 1);
    sensor.end();
  }
  Preferences::failClear = true;
  assert(!sensor.clearIaqState());
  Preferences::failClear = false;
  assert(sensor.clearIaqState());
  puts("Environmental production dispatch: Bosch fast startup/address selection, bounded mismatch recovery, active type changes, MAX30102 standard bus and rail shutdown passed");
}
