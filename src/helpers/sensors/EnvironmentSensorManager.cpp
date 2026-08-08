#include "EnvironmentSensorManager.h"

#include <Wire.h>

#if ENV_PIN_SDA && ENV_PIN_SCL
#define TELEM_WIRE &Wire1  // Use Wire1 as the I2C bus for Environment Sensors
#else
#define TELEM_WIRE &Wire  // Use default I2C bus for Environment Sensors
#endif

// ============================================================
// Sensor library includes and static driver instances
// ============================================================

#if ENV_INCLUDE_BME680_BSEC
#ifndef TELEM_BME680_ADDRESS
#define TELEM_BME680_ADDRESS 0x76
#endif
#define TELEM_BME680_SEALEVELPRESSURE_HPA (1013.25)
#include <bsec.h>
#include <Adafruit_LittleFS.h>
#include <InternalFileSystem.h>
static const uint8_t bsec_config_iaq[] = {
#include "config/generic_33v_3s_28d/bsec_iaq.txt" // 3.3v, LP, 28 day background calibration window
};
static Bsec     bsec_iaq;
static float    bsec_temperature     = 0;
static float    bsec_humidity        = 0;
static float    bsec_pressure_hpa    = 0;
static float    bsec_iaq_val         = 0;
static uint8_t  bsec_accuracy        = 0;
static bool     bsec_active          = false;
static bool     bsec_data_ready      = false;
static bool     bsec_first_save_done = false;
static uint32_t bsec_last_save_ms    = 0;
#define BSEC_STATE_FILE "/bsec_state.bin"
#define BSEC_SAVE_INTERVAL_MS (8UL * 60 * 60 * 1000) // 8 hour state-save interval
#endif

#if ENV_INCLUDE_BME680
#ifndef TELEM_BME680_ADDRESS
#define TELEM_BME680_ADDRESS 0x76
#endif
#define TELEM_BME680_SEALEVELPRESSURE_HPA (1013.25)
#include <Adafruit_BME680.h>
static Adafruit_BME680 BME680(TELEM_WIRE);
#endif

#ifdef ENV_INCLUDE_BMP085
#define TELEM_BMP085_SEALEVELPRESSURE_HPA (1013.25)
#include <Adafruit_BMP085.h>
static Adafruit_BMP085 BMP085;
#endif

#if ENV_INCLUDE_AHTX0
#ifndef TELEM_AHTX_ADDRESS
#define TELEM_AHTX_ADDRESS      0x38      // AHT10, AHT20 temperature and humidity sensor I2C address
#endif
#include <Adafruit_AHTX0.h>
static Adafruit_AHTX0 AHTX0;
#endif

#if ENV_INCLUDE_BME280
#ifndef TELEM_BME280_ADDRESS
#define TELEM_BME280_ADDRESS    0x76      // BME280 environmental sensor I2C address
#endif
#define TELEM_BME280_SEALEVELPRESSURE_HPA (1013.25)    // Atmospheric pressure at sea level
#include <Adafruit_BME280.h>
static Adafruit_BME280 BME280;
#endif

#if ENV_INCLUDE_BMP280
#ifndef TELEM_BMP280_ADDRESS
#define TELEM_BMP280_ADDRESS    0x76      // BMP280 environmental sensor I2C address
#endif
#define TELEM_BMP280_SEALEVELPRESSURE_HPA (1013.25)    // Atmospheric pressure at sea level
#include <Adafruit_BMP280.h>
static Adafruit_BMP280 BMP280(TELEM_WIRE);
#endif

#if ENV_INCLUDE_SHTC3
#include <Adafruit_SHTC3.h>
static Adafruit_SHTC3 SHTC3;
#endif

#if ENV_INCLUDE_SHT4X
#ifndef TELEM_SHT4X_ADDRESS
#define TELEM_SHT4X_ADDRESS 0x44
#endif
#include <SensirionI2cSht4x.h>
static SensirionI2cSht4x SHT4X;
#endif

#if ENV_INCLUDE_LPS22HB
#include <Arduino_LPS22HB.h>
LPS22HBClass LPS22HB(*TELEM_WIRE);
#endif

#if ENV_INCLUDE_INA3221
#ifndef TELEM_INA3221_ADDRESS
#define TELEM_INA3221_ADDRESS     0x42    // INA3221 3 channel current sensor I2C address
#endif
#ifndef TELEM_INA3221_SHUNT_VALUE
#define TELEM_INA3221_SHUNT_VALUE 0.100 // most variants will have a 0.1 ohm shunts
#endif
#ifndef TELEM_INA3221_NUM_CHANNELS
#define TELEM_INA3221_NUM_CHANNELS 3
#endif
#include <Adafruit_INA3221.h>
static Adafruit_INA3221 INA3221;
#endif

#if ENV_INCLUDE_INA219
#ifndef TELEM_INA219_ADDRESS
#define TELEM_INA219_ADDRESS    0x40      // INA219 single channel current sensor I2C address
#endif
#include <Adafruit_INA219.h>
static Adafruit_INA219 INA219(TELEM_INA219_ADDRESS);
#endif

#if ENV_INCLUDE_INA260
#ifndef TELEM_INA260_ADDRESS
#define TELEM_INA260_ADDRESS    0x41      // INA260 single channel current sensor I2C address
#endif
#include <Adafruit_INA260.h>
static Adafruit_INA260 INA260;
#endif

#if ENV_INCLUDE_INA226
#ifndef TELEM_INA226_ADDRESS
#define TELEM_INA226_ADDRESS     0x44
#endif
#define TELEM_INA226_SHUNT_VALUE 0.100
#define TELEM_INA226_MAX_AMP     0.8
#include <INA226.h>
static INA226 INA226(TELEM_INA226_ADDRESS, TELEM_WIRE);
#endif

#if ENV_INCLUDE_MLX90614
#ifndef TELEM_MLX90614_ADDRESS
#define TELEM_MLX90614_ADDRESS 0x5A      // MLX90614 IR temperature sensor I2C address
#endif
#include <Adafruit_MLX90614.h>
static Adafruit_MLX90614 MLX90614;
#endif

#if ENV_INCLUDE_VL53L0X
#ifndef TELEM_VL53L0X_ADDRESS
#define TELEM_VL53L0X_ADDRESS 0x29      // VL53L0X time-of-flight distance sensor I2C address
#endif
#include <Adafruit_VL53L0X.h>
static Adafruit_VL53L0X VL53L0X;
#endif

#if ENV_INCLUDE_RAK12035
#ifndef TELEM_RAK12035_ADDRESS
#define TELEM_RAK12035_ADDRESS 0x20      // RAK12035 Soil Moisture sensor I2C address
#endif
#include "RAK12035_SoilMoisture.h"
static RAK12035_SoilMoisture RAK12035;
#endif

#if ENV_INCLUDE_VEML7700
#ifndef TELEM_VEML7700_ADDRESS
#define TELEM_VEML7700_ADDRESS 0x10
#endif
#include "Adafruit_VEML7700.h"
static Adafruit_VEML7700 VEML7700;
#endif

#if ENV_INCLUDE_RAK12005
// RAK12005 rain detector. Assumed present if enabled.
// TODO: enable/disable and set pin via CLI.
// For RAK4631 on RAK19007, TELEM_RAK12005_PIN=WB_IO6
#ifndef TELEM_RAK12005_PIN
#error "ENV_INCLUDE_RAK12005=1 requires -D TELEM_RAK12005_PIN=<pin>"
#endif
#ifndef TELEM_RAK12005_POLL_INTERVAL
#define TELEM_RAK12005_POLL_INTERVAL 1000
#endif
#ifndef TELEM_RAK12005_DEBOUNCE_SAMPLES
#define TELEM_RAK12005_DEBOUNCE_SAMPLES 5
#endif
#if TELEM_RAK12005_DEBOUNCE_SAMPLES < 1 || TELEM_RAK12005_DEBOUNCE_SAMPLES > 8
#error "TELEM_RAK12005_DEBOUNCE_SAMPLES must be >= 1 and <= 8"
#endif

static bool rak12005_present = false;
static uint8_t rak12005_samples = 0; // rolling shift register: bit 0 = newest
static uint8_t rak12005_count = 0; // samples accumulated
static uint8_t rak12005_state = 0; // latest debounced value
#endif

#if ENV_INCLUDE_BMI160
#ifndef TELEM_BMI160_ADDRESS
#define TELEM_BMI160_ADDRESS 0x68
#endif
#include <BMI160Gen.h>
// the library defines a global sensor variable as BMI160
#endif

#if ENV_INCLUDE_GPS && defined(RAK_BOARD) && !defined(RAK_WISMESH_TAG)
#define RAK_WISBLOCK_GPS
#endif

#ifdef RAK_WISBLOCK_GPS
static uint32_t gpsResetPin = 0;
static bool i2cGPSFlag = false;
static bool serialGPSFlag = false;
#ifndef TELEM_RAK12500_ADDRESS
#define TELEM_RAK12500_ADDRESS   0x42     //RAK12500 Ublox GPS via i2c
#endif
#include <SparkFun_u-blox_GNSS_Arduino_Library.h>
static SFE_UBLOX_GNSS ublox_GNSS;

class RAK12500LocationProvider : public LocationProvider {
  long _lat = 0;
  long _lng = 0;
  long _alt = 0;
  int _sats = 0;
  long _epoch = 0;
  bool _fix = false;
public:
  long getLatitude() override { return _lat; }
  long getLongitude() override { return _lng; }
  long getAltitude() override { return _alt; }
  long satellitesCount() override { return _sats; }
  bool isValid() override { return _fix; }
  long getTimestamp() override { return _epoch; }
  void sendSentence(const char * sentence) override { }
  void reset() override { }
  void begin() override { }
  void stop() override { }
  void loop() override {
    if (ublox_GNSS.getGnssFixOk(8)) {
      _fix = true;
      _lat = ublox_GNSS.getLatitude(2) / 10;
      _lng = ublox_GNSS.getLongitude(2) / 10;
      _alt = ublox_GNSS.getAltitude(2);
      _sats = ublox_GNSS.getSIV(2);
    } else {
      _fix = false;
    }
    _epoch = ublox_GNSS.getUnixEpoch(2);
  }
  bool isEnabled() override { return true; }
};

static RAK12500LocationProvider RAK12500_provider;
#endif

// ============================================================
// I2C bus scanner
// Probes every valid address and records which ones ACK.
// This runs before any sensor library is touched, so a missing
// or misbehaving device cannot stall or crash the boot sequence.
// ============================================================

static void scanI2CBus(TwoWire* wire, bool found[128]) {
  for (uint8_t addr = 0x08; addr < 0x78; addr++) {
    wire->beginTransmission(addr);
    found[addr] = (wire->endTransmission() == 0);
  }
}

// ============================================================
// Per-sensor init and query functions
//
// init(wire, address) — called only when the address was seen
//   on the bus. Returns 0 on failure, or the number of
//   telemetry channels the sensor will consume (1 for all
//   single-output sensors; INA3221 returns one per enabled
//   hardware channel; MLX90614 and RAK12035+calibration
//   return 2).
//
// query(channel, sub_channel, lpp) — called once per active
//   sensor entry during querySensors(). sub_channel is always
//   0 for single-output sensors.
// ============================================================

#if ENV_INCLUDE_AHTX0
static uint8_t init_ahtx0(TwoWire* wire, uint8_t addr) {
  return AHTX0.begin(wire, 0, addr) ? 1 : 0;
}

static void query_ahtx0(uint8_t ch, uint8_t, CayenneLPP& lpp) {
  sensors_event_t humidity, temp;
  AHTX0.getEvent(&humidity, &temp);
  lpp.addTemperature(ch, temp.temperature);
  lpp.addRelativeHumidity(ch, humidity.relative_humidity);
}
#endif

#if ENV_INCLUDE_BME680
static uint8_t init_bme680(TwoWire*, uint8_t addr) {
  // Wire was set in the static constructor; begin() takes address only.
  return BME680.begin(addr) ? 1 : 0;
}

static void query_bme680(uint8_t ch, uint8_t, CayenneLPP& lpp) {
  if (BME680.performReading()) {
    lpp.addTemperature(ch, BME680.temperature);
    lpp.addRelativeHumidity(ch, BME680.humidity);
    const float pressure_hpa = BME680.pressure / 100.0f;
    lpp.addBarometricPressure(ch, pressure_hpa);
    lpp.addAltitude(ch, 44330.0f * (1.0f - powf(pressure_hpa / (float)TELEM_BME680_SEALEVELPRESSURE_HPA, 0.1903f)));
    lpp.addGenericSensor(ch, BME680.gas_resistance);
  }
}
#endif

#if ENV_INCLUDE_BME280
static uint8_t init_bme280(TwoWire* wire, uint8_t addr) {
  if (!BME280.begin(addr, wire)) return 0;
  BME280.setSampling(Adafruit_BME280::MODE_FORCED,
                     Adafruit_BME280::SAMPLING_X1,
                     Adafruit_BME280::SAMPLING_X1,
                     Adafruit_BME280::SAMPLING_X1,
                     Adafruit_BME280::FILTER_OFF,
                     Adafruit_BME280::STANDBY_MS_1000);
  return 1;
}

static void query_bme280(uint8_t ch, uint8_t, CayenneLPP& lpp) {
  if (BME280.takeForcedMeasurement()) {
    lpp.addTemperature(ch, BME280.readTemperature());
    lpp.addRelativeHumidity(ch, BME280.readHumidity());
    lpp.addBarometricPressure(ch, BME280.readPressure() / 100);
    lpp.addAltitude(ch, BME280.readAltitude(TELEM_BME280_SEALEVELPRESSURE_HPA));
  }
}
#endif

#if ENV_INCLUDE_BMP280
static uint8_t init_bmp280(TwoWire*, uint8_t addr) {
  // BMP280 static instance was constructed with TELEM_WIRE; begin() uses it.
  return BMP280.begin(addr) ? 1 : 0;
}

static void query_bmp280(uint8_t ch, uint8_t, CayenneLPP& lpp) {
  lpp.addTemperature(ch, BMP280.readTemperature());
  lpp.addBarometricPressure(ch, BMP280.readPressure() / 100);
  lpp.addAltitude(ch, BMP280.readAltitude(TELEM_BMP280_SEALEVELPRESSURE_HPA));
}
#endif

#if ENV_INCLUDE_SHTC3
static uint8_t init_shtc3(TwoWire* wire, uint8_t) {
  // Adafruit_SHTC3::begin() does not accept an address (fixed at 0x70).
  return SHTC3.begin(wire) ? 1 : 0;
}

static void query_shtc3(uint8_t ch, uint8_t, CayenneLPP& lpp) {
  sensors_event_t humidity, temp;
  SHTC3.getEvent(&humidity, &temp);
  lpp.addTemperature(ch, temp.temperature);
  lpp.addRelativeHumidity(ch, humidity.relative_humidity);
}
#endif

#if ENV_INCLUDE_SHT4X
static uint8_t init_sht4x(TwoWire* wire, uint8_t addr) {
  // SensirionI2cSht4x::begin() does not probe the hardware; use serialNumber()
  // as the actual presence check since it performs a real I2C transaction.
  SHT4X.begin(*wire, addr);
  uint32_t serial = 0;
  return (SHT4X.serialNumber(serial) == 0) ? 1 : 0;
}

static void query_sht4x(uint8_t ch, uint8_t, CayenneLPP& lpp) {
  float temperature, humidity;
  if (SHT4X.measureLowestPrecision(temperature, humidity) == 0) {
    lpp.addTemperature(ch, temperature);
    lpp.addRelativeHumidity(ch, humidity);
  }
}
#endif

#if ENV_INCLUDE_LPS22HB
static uint8_t init_lps22hb(TwoWire*, uint8_t) {
  // LPS22HBClass is constructed with the wire reference; begin() uses it.
  return LPS22HB.begin() ? 1 : 0;
}

static void query_lps22hb(uint8_t ch, uint8_t, CayenneLPP& lpp) {
  lpp.addTemperature(ch, LPS22HB.readTemperature());
  lpp.addBarometricPressure(ch, LPS22HB.readPressure() * 10); // convert kPa to hPa
}
#endif

// Opt-in low-power mode for INA-family current/voltage sensors.
// If enabled, each sensor is kept in shutdown and a single-shot conversion
// is triggered per query. Trades a few ms of query latency for 0.3 to 2 mA of
// continuous quiescent draw depending on the chip.
#ifndef ENV_INA_LOW_POWER
#define ENV_INA_LOW_POWER 0
#endif

// Conversion-ready poll timeout (ms).
#ifndef ENV_INA_TRIGGER_TIMEOUT_MS
#define ENV_INA_TRIGGER_TIMEOUT_MS 100
#endif

#if ENV_INCLUDE_INA3221
static uint8_t init_ina3221(TwoWire* wire, uint8_t addr) {
  if (!INA3221.begin(addr, wire)) return 0;
  for (int i = 0; i < TELEM_INA3221_NUM_CHANNELS; i++) {
    INA3221.setShuntResistance(i, TELEM_INA3221_SHUNT_VALUE);
  }
  // Each enabled hardware channel becomes its own telemetry channel.
  uint8_t enabled = 0;
  for (int i = 0; i < TELEM_INA3221_NUM_CHANNELS; i++) {
    if (INA3221.isChannelEnabled(i)) enabled++;
  }
#if ENV_INA_LOW_POWER
  INA3221.setMode(INA3221_MODE_POWER_DOWN);
#endif
  return enabled > 0 ? enabled : 1;
}

static void query_ina3221(uint8_t ch, uint8_t sub_ch, CayenneLPP& lpp) {
#if ENV_INA_LOW_POWER
  // INA3221 triggered mode runs one conversion for all enabled channels,
  // then returns to power down.
  INA3221.setMode(INA3221_MODE_SHUNT_BUS_TRIG);
  unsigned long deadline = millis() + ENV_INA_TRIGGER_TIMEOUT_MS;
  while (!(INA3221.getFlags() & INA3221_CONV_READY) && (long)(millis() - deadline) < 0)
    ;

  if (!(INA3221.getFlags() & INA3221_CONV_READY))
    return;
#endif

  // sub_ch is the index of the nth enabled hardware channel.
  uint8_t seen = 0;
  for (int i = 0; i < TELEM_INA3221_NUM_CHANNELS; i++) {
    if (INA3221.isChannelEnabled(i)) {
      if (seen == sub_ch) {
        float v = INA3221.getBusVoltage(i);
        float c = INA3221.getCurrentAmps(i);
        lpp.addVoltage(ch, v);
        lpp.addCurrent(ch, c);
        lpp.addPower(ch, v * c);
        return;
      }
      seen++;
    }
  }
}
#endif

#if ENV_INCLUDE_INA219
static uint8_t init_ina219(TwoWire* wire, uint8_t) {
  // INA219 static instance was constructed with the address; begin() uses it.
  if (!INA219.begin(wire))
    return 0;

#if ENV_INA_LOW_POWER
  INA219.powerSave(true);
#endif
  return 1;
}

static void query_ina219(uint8_t ch, uint8_t, CayenneLPP& lpp) {
#if ENV_INA_LOW_POWER
  // No good API for this in the Adafruit driver.
  // The default calibration is 2ms * 4 samples, add some headroom.
  // Switch to robtillaart for better control.
  INA219.powerSave(false);
  delay(20);
#endif
  lpp.addVoltage(ch, INA219.getBusVoltage_V());
  lpp.addCurrent(ch, INA219.getCurrent_mA() / 1000.0f);
  lpp.addPower(ch, INA219.getPower_mW() / 1000.0f);
#if ENV_INA_LOW_POWER
  INA219.powerSave(true);
#endif
}
#endif

#if ENV_INCLUDE_INA260
static uint8_t init_ina260(TwoWire* wire, uint8_t addr) {
  if (!INA260.begin(addr, wire))
    return 0;

#if ENV_INA_LOW_POWER
  INA260.setMode(INA260_MODE_SHUTDOWN);
#endif
  return 1;
}

static void query_ina260(uint8_t ch, uint8_t, CayenneLPP& lpp) {
#if ENV_INA_LOW_POWER
  INA260.setMode(INA260_MODE_TRIGGERED);
  unsigned long deadline = millis() + ENV_INA_TRIGGER_TIMEOUT_MS;
  while (!INA260.conversionReady() && (long)(millis() - deadline) < 0)
    ;

  if (!INA260.conversionReady()) {
    INA260.setMode(INA260_MODE_SHUTDOWN);
    return;
  }
#endif
  lpp.addVoltage(ch, INA260.readBusVoltage() / 1000.0f);
  lpp.addCurrent(ch, INA260.readCurrent() / 1000.0f);
  lpp.addPower(ch, INA260.readPower() / 1000.0f);
#if ENV_INA_LOW_POWER
  INA260.setMode(INA260_MODE_SHUTDOWN);
#endif
}
#endif

#if ENV_INCLUDE_INA226
// Documented in the robtillaart INA226 header as the expected getDieID() value.
#define INA226_EXPECTED_DIE_ID  0x2260

static uint8_t init_ina226(TwoWire*, uint8_t) {
  // INA226 static instance was constructed with address and wire.
  if (!INA226.begin())
    return 0;

  // begin() doesn't check chip ID
  if (INA226.getDieID() != INA226_EXPECTED_DIE_ID)
    return 0;

  INA226.setMaxCurrentShunt(TELEM_INA226_MAX_AMP, TELEM_INA226_SHUNT_VALUE);
#if ENV_INA_LOW_POWER
  INA226.setAverage(INA226_16_SAMPLES); // ~35 ms per trigger
  INA226.shutDown();
#endif
  return 1;
}

static void query_ina226(uint8_t ch, uint8_t, CayenneLPP& lpp) {
#if ENV_INA_LOW_POWER
  INA226.setModeShuntBusTrigger();
  if (!INA226.waitConversionReady(ENV_INA_TRIGGER_TIMEOUT_MS)) {
    INA226.shutDown();
    return;
  }
#endif
  lpp.addVoltage(ch, INA226.getBusVoltage());
  lpp.addCurrent(ch, INA226.getCurrent_mA() / 1000.0f);
  lpp.addPower(ch, INA226.getPower_mW() / 1000.0f);
#if ENV_INA_LOW_POWER
  INA226.shutDown();
#endif
}
#endif

#if ENV_INCLUDE_MLX90614
static uint8_t init_mlx90614(TwoWire* wire, uint8_t addr) {
  return MLX90614.begin(addr, wire) ? 2 : 0;  // 2 channels: object temp, ambient temp
}

static void query_mlx90614(uint8_t ch, uint8_t sub_ch, CayenneLPP& lpp) {
  if (sub_ch == 0)
    lpp.addTemperature(ch, MLX90614.readObjectTempC());
  else
    lpp.addTemperature(ch, MLX90614.readAmbientTempC());
}
#endif

#if ENV_INCLUDE_VL53L0X
static uint8_t init_vl53l0x(TwoWire* wire, uint8_t addr) {
  return VL53L0X.begin(addr, false, wire) ? 1 : 0;
}

static void query_vl53l0x(uint8_t ch, uint8_t, CayenneLPP& lpp) {
  VL53L0X_RangingMeasurementData_t measure;
  VL53L0X.rangingTest(&measure, false);
  lpp.addDistance(ch, measure.RangeStatus != 4 ? measure.RangeMilliMeter / 1000.0f : 0.0f);
}
#endif

#ifdef ENV_INCLUDE_BMP085
static uint8_t init_bmp085(TwoWire* wire, uint8_t) {
  return BMP085.begin(0, wire) ? 1 : 0;  // mode 0 = ULTRALOWPOWER
}

static void query_bmp085(uint8_t ch, uint8_t, CayenneLPP& lpp) {
  lpp.addTemperature(ch, BMP085.readTemperature());
  lpp.addBarometricPressure(ch, BMP085.readPressure() / 100);
  lpp.addAltitude(ch, BMP085.readAltitude(TELEM_BMP085_SEALEVELPRESSURE_HPA * 100));
}
#endif

#if ENV_INCLUDE_RAK12035
static uint8_t init_rak12035(TwoWire* wire, uint8_t addr) {
  // RAK12035 requires setup() before begin().
  RAK12035.setup(*wire);
  if (!RAK12035.begin(addr)) return 0;
#ifdef ENABLE_RAK12035_CALIBRATION
  return 2;  // moisture channel + calibration channel
#else
  return 1;
#endif
}

static void query_rak12035(uint8_t ch, uint8_t sub_ch, CayenneLPP& lpp) {
  if (sub_ch == 0) {
    lpp.addTemperature(ch, RAK12035.get_sensor_temperature());
    lpp.addPercentage(ch, RAK12035.get_sensor_moisture());
  } else {
#ifdef ENABLE_RAK12035_CALIBRATION
    float cap = RAK12035.get_sensor_capacitance();
    float wet = RAK12035.get_humidity_full();
    float dry = RAK12035.get_humidity_zero();
    lpp.addFrequency(ch, cap);
    lpp.addTemperature(ch, wet);
    lpp.addPower(ch, dry);
    if (cap > dry) RAK12035.set_humidity_zero(cap);
    if (cap < wet) RAK12035.set_humidity_full(cap);
#endif
  }
}
#endif

#if ENV_INCLUDE_VEML7700

// minimum time between wake events
#ifndef ENV_VEML7700_MIN_WAKE_INTERVAL
#define ENV_VEML7700_MIN_WAKE_INTERVAL 1000
#endif

static bool veml7700_present = false;

// most recently integrated reading, updated in loop()
static float veml7700_last_lux = 0.0f;

// Sensitivity ladder for auto-tuning: ordered from most sensitive (fast saturation,
// best low-light resolution) to least sensitive (won't saturate even in direct sun).
// wait_ms covers a full integration window plus the ~2x-IT settling time the
// Adafruit lib documents.
struct Veml7700CfgTable {
  uint8_t  gain;
  uint8_t  it;
  uint16_t wait_ms;
};

static constexpr Veml7700CfgTable VEML7700_LADDER[] = {
  { VEML7700_GAIN_2,   VEML7700_IT_800MS, 1700 },
  { VEML7700_GAIN_2,   VEML7700_IT_400MS,  850 },
  { VEML7700_GAIN_2,   VEML7700_IT_200MS,  430 },
  { VEML7700_GAIN_2,   VEML7700_IT_100MS,  210 },
  { VEML7700_GAIN_1,   VEML7700_IT_100MS,  210 }, // baseline default
  { VEML7700_GAIN_1_4, VEML7700_IT_100MS,  210 },
  { VEML7700_GAIN_1_8, VEML7700_IT_100MS,  210 },
  { VEML7700_GAIN_1_8, VEML7700_IT_50MS,   110 },
  { VEML7700_GAIN_1_8, VEML7700_IT_25MS,    60 },
};

static constexpr uint8_t VEML7700_LADDER_LEN  = sizeof(VEML7700_LADDER) / sizeof(VEML7700_LADDER[0]);
static constexpr uint8_t VEML7700_LADDER_INIT = 4;  // index of baseline (gain=1, IT=100ms)

// ALS raw count thresholds for stepping. Hysteresis prevents oscillation between
// adjacent rungs when illumination is borderline.
static constexpr uint16_t VEML7700_ALS_HIGH = 58000; // ~88% of full scale -> step less sensitive
static constexpr uint16_t VEML7700_ALS_LOW  =   100; // ~0.15% of full scale -> step more sensitive

static uint8_t veml7700_cfg_idx = VEML7700_LADDER_INIT;

static void veml7700_apply_sensitivity() {
  const Veml7700CfgTable& cfg = VEML7700_LADDER[veml7700_cfg_idx];
  VEML7700.setGain(cfg.gain);
  VEML7700.setIntegrationTime(cfg.it, /*wait=*/false);
}

static uint16_t veml7700_wait_ms() {
  return VEML7700_LADDER[veml7700_cfg_idx].wait_ms;
}

// Step one rung toward higher/lower sensitivity based on the latest ALS count.
// Returns true if the ladder index changed (caller should re-apply settings).
static bool veml7700_auto_tune(uint16_t raw_als) {
  if (raw_als >= VEML7700_ALS_HIGH && veml7700_cfg_idx + 1 < VEML7700_LADDER_LEN) {
    veml7700_cfg_idx++;
    return true;
  }

  if (raw_als <= VEML7700_ALS_LOW && veml7700_cfg_idx > 0) {
    veml7700_cfg_idx--;
    return true;
  }

  return false;
}

// 16-bit normalized pseudo-float for luminosity (IEEE-754 style).
// Used by telemetry log. Layout:
//   bits 15..11 = biased exponent (0..31)
//   bits 10..0  = mantissa fraction (0..2047), with implicit leading 1
//   value (lux) = (1 + mantissa/2048) * 2^(exp - LUX_FP_EXP_BIAS)
// Relative precision: ~1 part in 2048 across the whole range (~9.8e-4 to ~4.2e6 lx):
// ~5e-4 lx at 1 lx, ~0.05 lx at 100 lx, ~5 lx at 10 klx.
// Encoded 0x0000 means no reading / sensor absent. Positive inputs
// below ~2^-10 lx underflow to it, which is well below the VEML7700 noise floor.
constexpr uint8_t LUX_FP_EXP_BIAS = 10;

static uint16_t encodeLuminosityFP(float lux) {
  if (lux <= 0.0f)
    return 0;

  int exp = 0;
  // frexpf decomposes lux = frac * 2^exp with frac in [0.5, 1.0). Renormalize
  // to the IEEE-style form value = (1 + mantissa_frac) * 2^exp_norm so the
  // leading bit becomes implicit.
  float frac = frexpf(lux, &exp);
  exp -= 1;
  frac *= 2.0f;  // now in [1.0, 2.0)
  int biased = exp + LUX_FP_EXP_BIAS;
  if (biased < 0)
    return 0;  // underflow -> "off"

  if (biased > 31)
    return (uint16_t)((31u << 11) | 2047u);  // saturate to max

  uint32_t mantissa = (uint32_t)((frac - 1.0f) * 2048.0f + 0.5f);
  // Rounding can push mantissa to exactly 2048; promote it into the next exp.
  if (mantissa >= 2048u) {
    mantissa = 0;
    biased++;
    if (biased > 31)
      return (uint16_t)((31u << 11) | 2047u);
  }

  return (uint16_t)(((uint16_t)biased << 11) | (uint16_t)mantissa);
}

static uint8_t init_veml7700(TwoWire* wire, uint8_t) {
  veml7700_present = VEML7700.begin(wire);
  if (veml7700_present) {
    veml7700_cfg_idx = VEML7700_LADDER_INIT;
    veml7700_apply_sensitivity();
    // Take one reading immediately. We don't auto-tune here — the lone seed
    // sample might not be representative; the loop converges within a few
    // poll intervals.
    veml7700_last_lux = VEML7700.readLux(VEML_LUX_NORMAL);
    VEML7700.enable(false); // shutdown, will wake in the main loop
  }
  return veml7700_present;
}

// return last-read value
static void query_veml7700(uint8_t ch, uint8_t /*subch*/, CayenneLPP& lpp) {
  uint32_t int_lux = veml7700_last_lux > 0.0f ? (uint32_t)(veml7700_last_lux + 0.5f) : 0u;
  if (int_lux > UINT16_MAX)
    int_lux = UINT16_MAX; // LPP_LUMINOSITY is 2 bytes
  lpp.addLuminosity(ch, int_lux);
}

uint16_t EnvironmentSensorManager::getCachedLuminosityFP() {
  return encodeLuminosityFP(veml7700_last_lux);
}
#else
uint16_t EnvironmentSensorManager::getCachedLuminosityFP() { return 0; }
#endif

#if ENV_INCLUDE_RAK12005
static bool init_rak12005() {
  pinMode(TELEM_RAK12005_PIN, INPUT);
  rak12005_samples = 0;
  rak12005_count = 0;
  rak12005_state = 0;
  return true;
}

static void query_rak12005(uint8_t ch, uint8_t, CayenneLPP& lpp) {
  lpp.addDigitalInput(ch, rak12005_state);
}
#endif

#if ENV_INCLUDE_BME680_BSEC
static void bsec_load_state() {
  using namespace Adafruit_LittleFS_Namespace;
  File f = InternalFS.open(BSEC_STATE_FILE, FILE_O_READ);
  if (!f) return;
  uint8_t state[BSEC_MAX_STATE_BLOB_SIZE];
  f.read(state, BSEC_MAX_STATE_BLOB_SIZE);
  f.close();
  bsec_iaq.setState(state);
}

static void bsec_save_state() {
  using namespace Adafruit_LittleFS_Namespace;
  uint8_t state[BSEC_MAX_STATE_BLOB_SIZE];
  bsec_iaq.getState(state);
  InternalFS.remove(BSEC_STATE_FILE);
  File f = InternalFS.open(BSEC_STATE_FILE, FILE_O_WRITE);
  if (!f) return;
  f.write(state, BSEC_MAX_STATE_BLOB_SIZE);
  f.close();
}

static uint8_t init_bme680_bsec(TwoWire* wire, uint8_t addr) {
  bsec_iaq.begin(addr, *wire);
  // bme68xStatus needs to be checked, it's set if the sensor doesn't report the expected ID
  if (bsec_iaq.bsecStatus != BSEC_OK || bsec_iaq.bme68xStatus != BME68X_OK) return 0;

  bsec_iaq.setConfig(bsec_config_iaq);
  if (bsec_iaq.bsecStatus != BSEC_OK) return 0;

  bsec_virtual_sensor_t outputs[] = {
    BSEC_OUTPUT_IAQ,
    BSEC_OUTPUT_SENSOR_HEAT_COMPENSATED_TEMPERATURE,
    BSEC_OUTPUT_SENSOR_HEAT_COMPENSATED_HUMIDITY,
    BSEC_OUTPUT_RAW_PRESSURE,
    BSEC_OUTPUT_STABILIZATION_STATUS,
    BSEC_OUTPUT_RUN_IN_STATUS,
  };
  bsec_iaq.updateSubscription(outputs, 6, BSEC_SAMPLE_RATE_LP);
  if (bsec_iaq.bsecStatus != BSEC_OK) return 0;

  bsec_load_state();
  bsec_active = true;
  return 1;
}

static void query_bme680_bsec(uint8_t ch, uint8_t, CayenneLPP& lpp) {
  if (!bsec_data_ready) return;
  lpp.addTemperature(ch, bsec_temperature);
  lpp.addRelativeHumidity(ch, bsec_humidity);
  lpp.addBarometricPressure(ch, bsec_pressure_hpa);
  lpp.addAltitude(ch, 44330.0f * (1.0f - powf(bsec_pressure_hpa / (float)TELEM_BME680_SEALEVELPRESSURE_HPA, 0.1903f)));
  lpp.addGenericSensor(ch, (uint16_t)bsec_iaq_val);
  lpp.addAnalogInput(ch, (float)bsec_accuracy);
}
#endif

#if ENV_INCLUDE_BMI160
constexpr int BMI160_ACCEL_RANGE = 2; // g
constexpr int BMI160_GYRO_RANGE = 250; // degrees/s

static uint8_t init_bmi160(TwoWire* wire, uint8_t) {
  if (!BMI160.begin(BMI160GenClass::I2C_MODE, *wire, TELEM_BMI160_ADDRESS, -1))
    return 0;

  // TODO: configurable ranges
  BMI160.setAccelerometerRange(BMI160_ACCEL_RANGE);
  BMI160.setGyroRange(BMI160_GYRO_RANGE);
  BMI160.setAccelerometerRate(25); // Hz
  BMI160.setGyroRate(25);

#if MESH_DEBUG
  // TODO: apply calibration
  float accel_offsets[3] = {
    BMI160.getAccelerometerOffset(X_AXIS), // mg
    BMI160.getAccelerometerOffset(Y_AXIS),
    BMI160.getAccelerometerOffset(Z_AXIS)
  };

  float gyro_offsets[3] = {
    BMI160.getGyroOffset(X_AXIS), // degrees/s
    BMI160.getGyroOffset(Y_AXIS),
    BMI160.getGyroOffset(Z_AXIS)
  };

  MESH_DEBUG_PRINTLN("Accel offset [%.2f, %.2f, %.2f], gyro offset [%.2f, %.2f, %.2f]",
    accel_offsets[0], accel_offsets[1], accel_offsets[2],
    gyro_offsets[0], gyro_offsets[1], gyro_offsets[2]);
#endif

  return 1;
}

static void query_bmi160(uint8_t ch, uint8_t, CayenneLPP& lpp) {
  int ax_raw, ay_raw, az_raw;
  int gx_raw, gy_raw, gz_raw;

  BMI160.readMotionSensor(ax_raw, ay_raw, az_raw, gx_raw, gy_raw, gz_raw);

  // These must match the ranges selected during initialization.
  constexpr float BMI160_ACCEL_SCALE = (float)BMI160_ACCEL_RANGE / 32768.0f; // raw -> g
  constexpr float BMI160_GYRO_SCALE  = (float)BMI160_GYRO_RANGE / 32768.0f; // raw -> degrees/s

  lpp.addAccelerometer(
    ch,
    ax_raw * BMI160_ACCEL_SCALE,
    ay_raw * BMI160_ACCEL_SCALE,
    az_raw * BMI160_ACCEL_SCALE
  );

  lpp.addGyrometer(
    ch,
    gx_raw * BMI160_GYRO_SCALE,
    gy_raw * BMI160_GYRO_SCALE,
    gz_raw * BMI160_GYRO_SCALE
  );
}
#endif

// ============================================================
// Sensor descriptor table
//
// Each entry maps an I2C address to a sensor's init and query
// functions. Only entries whose ENV_INCLUDE_* guard is defined
// are compiled in. The sentinel at the end keeps the array
// non-empty regardless of which sensors are enabled.
//
// Ordering here determines channel assignment at runtime:
// the first detected+initialized sensor gets channel 2, the
// next gets channel 3, and so on.
// ============================================================

struct SensorDef {
  uint8_t     address;
  const char* name;
  uint8_t   (*init)(TwoWire* wire, uint8_t address);
  void      (*query)(uint8_t channel, uint8_t sub_channel, CayenneLPP& telemetry);
};

static const SensorDef SENSOR_TABLE[] = {
#if ENV_INCLUDE_AHTX0
  { TELEM_AHTX_ADDRESS,    "AHT10/AHT20",  init_ahtx0,    query_ahtx0    },
#endif
#if ENV_INCLUDE_BME680
  { TELEM_BME680_ADDRESS,  "BME680",       init_bme680,   query_bme680   },
#endif
#if ENV_INCLUDE_BME680_BSEC
  { TELEM_BME680_ADDRESS,  "BME680+BSEC",  init_bme680_bsec, query_bme680_bsec },
#endif
#if ENV_INCLUDE_BME280
  { TELEM_BME280_ADDRESS,  "BME280",       init_bme280,   query_bme280   },
#endif
#if ENV_INCLUDE_BMP280
  { TELEM_BMP280_ADDRESS,  "BMP280",       init_bmp280,   query_bmp280   },
#endif
#if ENV_INCLUDE_SHTC3
  { 0x70,                  "SHTC3",        init_shtc3,    query_shtc3    },
#endif
#if ENV_INCLUDE_SHT4X
  { TELEM_SHT4X_ADDRESS,   "SHT4X",        init_sht4x,    query_sht4x    },
#endif
#if ENV_INCLUDE_LPS22HB
  { 0x5C,                  "LPS22HB",      init_lps22hb,  query_lps22hb  },
#endif
#if ENV_INCLUDE_INA3221
  { TELEM_INA3221_ADDRESS, "INA3221",      init_ina3221,  query_ina3221  },
#endif
#if ENV_INCLUDE_INA219
  { TELEM_INA219_ADDRESS,  "INA219",       init_ina219,   query_ina219   },
#endif
#if ENV_INCLUDE_INA260
  { TELEM_INA260_ADDRESS,  "INA260",       init_ina260,   query_ina260   },
#endif
#if ENV_INCLUDE_INA226
  { TELEM_INA226_ADDRESS,  "INA226",       init_ina226,   query_ina226   },
#endif
#if ENV_INCLUDE_MLX90614
  { TELEM_MLX90614_ADDRESS,"MLX90614",     init_mlx90614, query_mlx90614 },
#endif
#if ENV_INCLUDE_VL53L0X
  { TELEM_VL53L0X_ADDRESS, "VL53L0X",      init_vl53l0x,  query_vl53l0x  },
#endif
#ifdef ENV_INCLUDE_BMP085
  { 0x77,                  "BMP085",       init_bmp085,   query_bmp085   },
#endif
#if ENV_INCLUDE_RAK12035
  { TELEM_RAK12035_ADDRESS,"RAK12035",     init_rak12035, query_rak12035 },
#endif
#if ENV_INCLUDE_VEML7700
  { TELEM_VEML7700_ADDRESS,"VEML7700",     init_veml7700, query_veml7700 },
#endif
#if ENV_INCLUDE_BMI160
  { TELEM_BMI160_ADDRESS,  "BMI160",       init_bmi160,   query_bmi160 },
#endif
  { 0, nullptr, nullptr, nullptr }  // sentinel — keeps the array non-empty
};

static const size_t SENSOR_TABLE_SIZE = (sizeof(SENSOR_TABLE) / sizeof(SENSOR_TABLE[0])) - 1;

// ============================================================
// begin() — scan the I2C bus, then initialize only what was
// found. A sensor whose address does not ACK during the scan
// is never touched by a library call, preventing hangs or
// crashes caused by absent or misbehaving hardware.
// ============================================================

bool EnvironmentSensorManager::begin() {
  #if ENV_INCLUDE_GPS
  #ifdef RAK_WISBLOCK_GPS
  rakGPSInit();
  #else
  initBasicGPS();
  #endif
  #endif

  #if ENV_PIN_SDA && ENV_PIN_SCL
    #ifdef NRF52_PLATFORM
  Wire1.setPins(ENV_PIN_SDA, ENV_PIN_SCL);
  Wire1.setClock(100000);
  Wire1.begin();
    #else
  Wire1.begin(ENV_PIN_SDA, ENV_PIN_SCL, 100000);
    #endif
  MESH_DEBUG_PRINTLN("Second I2C initialized on pins SDA: %d SCL: %d", ENV_PIN_SDA, ENV_PIN_SCL);
  #endif

  // Scan the I2C bus before touching any sensor library.
  bool detected[128] = {};
  scanI2CBus(TELEM_WIRE, detected);

  // Walk the sensor table and initialize only detected devices.
  _active_sensor_count = 0;
  for (size_t i = 0; i < SENSOR_TABLE_SIZE && _active_sensor_count < MAX_ACTIVE_SENSORS; i++) {
    const SensorDef& def = SENSOR_TABLE[i];
    if (!detected[def.address]) {
      MESH_DEBUG_PRINTLN("%s not detected at I2C address %02X", def.name, def.address);
      continue;
    }
    uint8_t n = def.init(TELEM_WIRE, def.address);
    if (n == 0) {
      MESH_DEBUG_PRINTLN("%s found at %02X but failed to initialize", def.name, def.address);
      continue;
    }
    MESH_DEBUG_PRINTLN("Found %s at address: %02X", def.name, def.address);
    for (uint8_t sub = 0; sub < n && _active_sensor_count < MAX_ACTIVE_SENSORS; sub++) {
      _active_sensors[_active_sensor_count++] = { def.query, sub, def.name };
    }
  }

#if ENV_INCLUDE_RAK12005
  // Non-I2C sensor: register a channel after the scanned bus sensors so its
  // LPP channel slot is deterministic relative to detected hardware.
  if (_active_sensor_count < MAX_ACTIVE_SENSORS && init_rak12005()) {
    rak12005_present = true;
    MESH_DEBUG_PRINTLN("RAK12005 rain sensor configured on pin %d", TELEM_RAK12005_PIN);
    _active_sensors[_active_sensor_count++] = { query_rak12005, 0, "RAK12005" };
  }
#endif

  return true;
}

// ============================================================
// querySensors() — GPS stays on channel 1; each active sensor
// gets the next available channel in the order it was
// initialized.
// ============================================================

bool EnvironmentSensorManager::querySensors(uint8_t requester_permissions, CayenneLPP& telemetry) {
  next_available_channel = TELEM_CHANNEL_SELF + 1;

  if (requester_permissions & TELEM_PERM_LOCATION && gps_active) {
    telemetry.addGPS(TELEM_CHANNEL_SELF, node_lat, node_lon, node_altitude);
  }

  if (requester_permissions & TELEM_PERM_ENVIRONMENT) {
    for (int i = 0; i < _active_sensor_count; i++) {
      _active_sensors[i].query(next_available_channel, _active_sensors[i].sub_channel, telemetry);
      next_available_channel++;
    }
  }

  return true;
}


int EnvironmentSensorManager::getNumSettings() const {
  int settings = 0;
  #if ENV_INCLUDE_GPS
    if (gps_detected) settings++;  // only show GPS setting if GPS is detected
  #endif
  return settings;
}

const char* EnvironmentSensorManager::getSettingName(int i) const {
  int settings = 0;
  #if ENV_INCLUDE_GPS
    if (gps_detected && i == settings++) {
      return "gps";
    }
  #endif
  return NULL;
}

const char* EnvironmentSensorManager::getSettingValue(int i) const {
  int settings = 0;
  #if ENV_INCLUDE_GPS
    if (gps_detected && i == settings++) {
      return gps_active ? "1" : "0";
    }
  #endif
  return NULL;
}

bool EnvironmentSensorManager::setSettingValue(const char* name, const char* value) {
  #if ENV_INCLUDE_GPS
  if (gps_detected && strcmp(name, "gps") == 0) {
    if (strcmp(value, "0") == 0) {
      stop_gps();
    } else {
      start_gps();
    }
    return true;
  }
  if (strcmp(name, "gps_interval") == 0) {
    uint32_t interval_seconds = atoi(value);
    gps_update_interval_sec = interval_seconds > 0 ? interval_seconds : 1;
    return true;
  }
  #endif
  return false;  // not supported
}

// channel layout is the same as in querySensors()
const char* EnvironmentSensorManager::getChannelName(uint8_t channel) {
  if (channel <= TELEM_CHANNEL_SELF)
    return NULL;

  int idx = (int)channel - (TELEM_CHANNEL_SELF + 1);
  if (idx < 0 || idx >= _active_sensor_count)
    return NULL;

  return _active_sensors[idx].name;
}

#if ENV_INCLUDE_GPS
void EnvironmentSensorManager::initBasicGPS() {

  Serial1.setPins(PIN_GPS_TX, PIN_GPS_RX);

  #ifdef GPS_BAUD_RATE
  Serial1.begin(GPS_BAUD_RATE);
  #else
  Serial1.begin(9600);
  #endif

  // Try to detect if GPS is physically connected to determine if we should expose the setting
  _location->begin();
  _location->reset();

  #ifndef PIN_GPS_EN
    MESH_DEBUG_PRINTLN("No GPS wake/reset pin found for this board. Continuing on...");
  #endif

  // Give GPS a moment to power up and send data
  delay(1000);

  // We'll consider GPS detected if we see any data on Serial1
#ifdef ENV_SKIP_GPS_DETECT
  gps_detected = true;
#else
  gps_detected = (Serial1.available() > 0);
#endif

  if (gps_detected) {
    MESH_DEBUG_PRINTLN("GPS detected");
    #ifdef PERSISTANT_GPS
      gps_active = true;
      return;
    #endif
  } else {
    MESH_DEBUG_PRINTLN("No GPS detected");
  }
  _location->stop();
  gps_active = false; //Set GPS visibility off until setting is changed
}

// gps code for rak might be moved to MicroNMEALoactionProvider
// or make a new location provider ...
#ifdef RAK_WISBLOCK_GPS
void EnvironmentSensorManager::rakGPSInit(){

  Serial1.setPins(PIN_GPS_TX, PIN_GPS_RX);

  #ifdef GPS_BAUD_RATE
  Serial1.begin(GPS_BAUD_RATE);
  #else
  Serial1.begin(9600);
  #endif

  //search for the correct IO standby pin depending on socket used
  if(gpsIsAwake(WB_IO2)){
  }
  else if(gpsIsAwake(WB_IO4)){
  }
  else if(gpsIsAwake(WB_IO5)){
  }
  else{
    MESH_DEBUG_PRINTLN("No GPS found");
    gps_active = false;
    gps_detected = false;
    Serial1.end();
    return;
  }

  #ifndef FORCE_GPS_ALIVE // for use with repeaters, until GPS toggle is implimented
  //Now that GPS is found and set up, set to sleep for initial state
  stop_gps();
  #endif
}

bool EnvironmentSensorManager::gpsIsAwake(uint8_t ioPin){

  #if defined(ETHERNET_ENABLED) && defined(RAK_BOARD)
    if (ioPin == WB_IO2) {
      // WB_IO2 powers the Ethernet module on RAK baseboards.
      return false;
    }
  #endif

  //set initial waking state
  pinMode(ioPin,OUTPUT);
  digitalWrite(ioPin,LOW);
  delay(500);
  digitalWrite(ioPin,HIGH);
  delay(500);

  //Try to init RAK12500 on I2C
  if (ublox_GNSS.begin(Wire) == true){
    MESH_DEBUG_PRINTLN("RAK12500 GPS init correctly with pin %i",ioPin);
    ublox_GNSS.setI2COutput(COM_TYPE_UBX);
    ublox_GNSS.enableGNSS(true, SFE_UBLOX_GNSS_ID_GPS);
    ublox_GNSS.enableGNSS(true, SFE_UBLOX_GNSS_ID_GALILEO);
    ublox_GNSS.enableGNSS(true, SFE_UBLOX_GNSS_ID_GLONASS);
    ublox_GNSS.enableGNSS(true, SFE_UBLOX_GNSS_ID_SBAS);
    ublox_GNSS.enableGNSS(true, SFE_UBLOX_GNSS_ID_BEIDOU);
    ublox_GNSS.enableGNSS(true, SFE_UBLOX_GNSS_ID_IMES);
    ublox_GNSS.enableGNSS(true, SFE_UBLOX_GNSS_ID_QZSS);
    ublox_GNSS.setMeasurementRate(1000);
    ublox_GNSS.saveConfigSelective(VAL_CFG_SUBSEC_IOPORT);
    gpsResetPin = ioPin;
    i2cGPSFlag = true;
    gps_active = true;
    gps_detected = true;

    _location = &RAK12500_provider;
    return true;
  } else if (Serial1.available()) {
    MESH_DEBUG_PRINTLN("Serial GPS init correctly and is turned on");
#ifdef PIN_GPS_EN
    if(PIN_GPS_EN){
      gpsResetPin = PIN_GPS_EN;
    }
#endif
    serialGPSFlag = true;
    gps_active = true;
    gps_detected = true;
    return true;
  }

  pinMode(ioPin, INPUT);
  MESH_DEBUG_PRINTLN("GPS did not init with this IO pin... try the next");
  return false;
}
#endif

void EnvironmentSensorManager::start_gps() {
  gps_active = true;
  #ifdef RAK_WISBLOCK_GPS
    pinMode(gpsResetPin, OUTPUT);
    digitalWrite(gpsResetPin, HIGH);
    return;
  #endif

  _location->begin();
  _location->reset();

#ifndef PIN_GPS_EN
  MESH_DEBUG_PRINTLN("Start GPS is N/A on this board. Actual GPS state unchanged");
#endif
}

void EnvironmentSensorManager::stop_gps() {
  gps_active = false;
  #ifdef RAK_WISBLOCK_GPS
    pinMode(gpsResetPin, OUTPUT);
    digitalWrite(gpsResetPin, LOW);
    return;
  #endif

  _location->stop();

  #ifndef PIN_GPS_EN
  MESH_DEBUG_PRINTLN("Stop GPS is N/A on this board. Actual GPS state unchanged");
  #endif
}
#endif // ENV_INCLUDE_GPS

void EnvironmentSensorManager::loop() {
  #if ENV_INCLUDE_RAK12005
  if (rak12005_present) {
    static uint32_t rak12005_next_poll = 0;
    uint32_t now = millis();
    if ((int32_t)(now - rak12005_next_poll) >= 0) {
      int raw = digitalRead(TELEM_RAK12005_PIN);
      uint8_t wet = raw == HIGH;
      rak12005_samples = (uint8_t)((rak12005_samples << 1) | (wet & 1u));
      if (rak12005_count < TELEM_RAK12005_DEBOUNCE_SAMPLES)
        rak12005_count++;
      // Majority vote across the most recent samples. Until the buffer is
      // full we keep the previous debounced state to avoid a half-window
      // false reading at boot.
      if (rak12005_count >= TELEM_RAK12005_DEBOUNCE_SAMPLES) {
        uint8_t mask = (uint8_t)((1u << TELEM_RAK12005_DEBOUNCE_SAMPLES) - 1u);
        uint8_t ones = (uint8_t)__builtin_popcount(rak12005_samples & mask);
        rak12005_state = (uint8_t)((ones * 2u > TELEM_RAK12005_DEBOUNCE_SAMPLES) ? 1 : 0);
      }
      rak12005_next_poll = now + TELEM_RAK12005_POLL_INTERVAL;
    }
  }
  #endif

  #if ENV_INCLUDE_VEML7700
  if (veml7700_present) {
    // wake, integrate, read, sleep cycle
    static uint32_t veml7700_next_wake = 0;
    static uint32_t veml7700_next_sleep = 0;
    static bool veml7700_sleep_pending = false;

    uint32_t now = millis();
    if ((int32_t)(now - veml7700_next_wake) >= 0) {
      VEML7700.enable(true);
      // Per the Adafruit_VEML7700 lib's readWait(): the data register isn't
      // reliably updated until ~2x the integration time after wake.
      // veml7700_wait_ms() tracks the current ladder entry so longer integrations
      // (up to 800 ms) self-extend the window.
      uint32_t wait_ms = veml7700_wait_ms();
      // Wake interval floor: at least ENV_VEML7700_MIN_WAKE_INTERVAL, and at
      // least the integration window plus slack so the sensor finishes a
      // cycle before we try to wake it again.
      uint32_t interval = ENV_VEML7700_POLL_INTERVAL;
      if (interval < ENV_VEML7700_MIN_WAKE_INTERVAL)
        interval = ENV_VEML7700_MIN_WAKE_INTERVAL;

      if (interval < wait_ms + 50)
        interval = wait_ms + 50;

      veml7700_next_wake = now + interval;
      veml7700_next_sleep = now + wait_ms;
      veml7700_sleep_pending = true;
    }

    if (veml7700_sleep_pending && (int32_t)(millis() - veml7700_next_sleep) >= 0) {
      veml7700_last_lux = VEML7700.readLux(VEML_LUX_NORMAL_NOWAIT);
      // readALS reads the same data register readLux just used; no extra I2C
      // transaction kicks off another integration. Step the ladder once per
      // cycle so the NEXT integration uses better-suited settings.
      uint16_t raw_als = VEML7700.readALS(/*wait=*/false);
      if (veml7700_auto_tune(raw_als))
        veml7700_apply_sensitivity();
      VEML7700.enable(false);
      veml7700_sleep_pending = false;
    }
  }
  #endif

  #if ENV_INCLUDE_GPS
  static unsigned long next_gps_update = 0;
  if (gps_active) {
    _location->loop();
  }
  if ((long)(millis() - next_gps_update) > 0) {

    if(gps_active){
    #ifdef RAK_WISBLOCK_GPS
    if ((i2cGPSFlag || serialGPSFlag) && _location->isValid()) {
      node_lat = ((double)_location->getLatitude())/1000000.;
      node_lon = ((double)_location->getLongitude())/1000000.;
      MESH_DEBUG_PRINTLN("lat %f lon %f", node_lat, node_lon);
      node_altitude = ((double)_location->getAltitude()) / 1000.0;
      MESH_DEBUG_PRINTLN("lat %f lon %f alt %f", node_lat, node_lon, node_altitude);
    }
    #else
    if (_location->isValid()) {
      node_lat = ((double)_location->getLatitude())/1000000.;
      node_lon = ((double)_location->getLongitude())/1000000.;
      MESH_DEBUG_PRINTLN("lat %f lon %f", node_lat, node_lon);
      node_altitude = ((double)_location->getAltitude()) / 1000.0;
      MESH_DEBUG_PRINTLN("lat %f lon %f alt %f", node_lat, node_lon, node_altitude);
    }
    #endif
    }
    next_gps_update = millis() + (gps_update_interval_sec * 1000);
  }
  #endif // ENV_INCLUDE_GPS

  #if ENV_INCLUDE_BME680_BSEC
  if (bsec_active && bsec_iaq.run()) {
    uint8_t prev_accuracy = bsec_accuracy;
    bsec_temperature  = bsec_iaq.temperature;
    bsec_humidity     = bsec_iaq.humidity;
    bsec_pressure_hpa = bsec_iaq.pressure / 100.0f;
    bsec_iaq_val      = bsec_iaq.iaq;
    bsec_accuracy     = bsec_iaq.iaqAccuracy;
    bsec_data_ready   = true;

    if (bsec_accuracy == 3) {
      if (!bsec_first_save_done) {
        bsec_save_state();
        bsec_last_save_ms = millis();
        bsec_first_save_done = true;
      } else if ((millis() - bsec_last_save_ms) >= BSEC_SAVE_INTERVAL_MS) {
        bsec_save_state();
        bsec_last_save_ms = millis();
      }
    }
  }
  #endif  // ENV_INCLUDE_BME680_BSEC
}
