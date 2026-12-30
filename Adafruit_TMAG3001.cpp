/*!
 * @file Adafruit_TMAG3001.cpp
 *
 * @mainpage Adafruit TMAG3001 3-axis Hall-effect sensor library
 *
 * @section intro_sec Introduction
 *
 * This is a library for the TI TMAG3001 low-power linear 3D Hall-effect
 * magnetic sensor with I2C interface. Supports all TMAG3001 variants.
 *
 * Adafruit invests time and resources providing this open source code,
 * please support Adafruit and open-source hardware by purchasing
 * products from Adafruit!
 *
 * @section author Author
 *
 * Written by Limor Fried/Ladyada for Adafruit Industries.
 * Adapted from Adafruit_TMAG5273 for the TMAG3001.
 *
 * @section license License
 *
 * MIT license, all text above must be included in any redistribution
 */

#include "Adafruit_TMAG3001.h"

// Temperature conversion constants from datasheet
#define TMAG3001_TEMP_ADC_T0 17512 ///< ADC code at 25°C reference
#define TMAG3001_TEMP_SENS_T0 25.0 ///< Reference temperature in °C
#define TMAG3001_TEMP_ADC_RES 58.2 ///< Temperature ADC resolution (LSB/°C)

// Full scale in mT = 32768 / sensitivity (LSB/mT) from datasheet
#define TMAG3001_RANGE_40MT (32768.0 / 885.0)  ///< x1 variant, narrow
#define TMAG3001_RANGE_80MT (32768.0 / 446.0)  ///< x1 variant, wide
#define TMAG3001_RANGE_120MT (32768.0 / 273.0) ///< x2 variant, narrow
#define TMAG3001_RANGE_240MT (32768.0 / 137.0) ///< x2 variant, wide

/*!
 * @brief Constructor for the TMAG3001 sensor class
 */
Adafruit_TMAG3001::Adafruit_TMAG3001() {
  i2c_dev = NULL;
  _is_x2_variant = true; // Default, will be detected in begin()
  _sensorID = 3001;
  _range_xy = TMAG3001_RANGE_120MT;
  _range_z = TMAG3001_RANGE_120MT;
}

/*!
 * @brief Destructor for the TMAG3001 sensor class
 */
Adafruit_TMAG3001::~Adafruit_TMAG3001() {
  if (i2c_dev) {
    delete i2c_dev;
  }
}

/*!
 * @brief Initialize the sensor
 * @param addr I2C address (default 0x34)
 * @param theWire Pointer to Wire instance
 * @return True if initialization successful
 */
bool Adafruit_TMAG3001::begin(uint8_t addr, TwoWire* theWire) {
  if (i2c_dev) {
    delete i2c_dev;
  }
  i2c_dev = new Adafruit_I2CDevice(addr, theWire);

  if (!i2c_dev->begin()) {
    return false;
  }

  // Wait for power-up (270us typical)
  delay(1);

  // Verify manufacturer ID (should be 0x5449 = "TI")
  if (getManufacturerID() != 0x5449) {
    return false;
  }

  // Detect variant from DEVICE_ID register bits[3:2]
  uint8_t ver = (getDeviceID() >> 2) & 0x03;
  _is_x2_variant = (ver == 0x02);

  // Set default ranges based on variant
  if (_is_x2_variant) {
    _range_xy = TMAG3001_RANGE_120MT;
    _range_z = TMAG3001_RANGE_120MT;
  } else {
    _range_xy = TMAG3001_RANGE_40MT;
    _range_z = TMAG3001_RANGE_40MT;
  }

  // Default configuration: max performance, all features enabled
  if (!setMagneticChannels(TMAG3001_MAG_CH_XYZ)) {
    return false;
  }
  if (!setXYRangeWide(true)) {
    return false;
  }
  if (!setZRangeWide(true)) {
    return false;
  }
  if (!setConversionAverage(TMAG3001_CONV_AVG_32X)) {
    return false;
  }
  if (!setOperatingMode(TMAG3001_MODE_CONTINUOUS)) {
    return false;
  }
  if (!enableTemperature(true)) {
    return false;
  }
  if (!setLowNoiseMode(true)) {
    return false;
  }
  if (!setMagTempComp(TMAG3001_TEMPCO_NDFEB)) {
    return false;
  }
  if (!setAngleCalculation(TMAG3001_ANGLE_XY)) {
    return false;
  }
  if (!setInterruptMode(TMAG3001_INT_THROUGH_INT)) {
    return false;
  }
  if (!enableResultInterrupt(true)) {
    return false;
  }

  return true;
}

/*!
 * @brief Get the manufacturer ID
 * @return Manufacturer ID (0x5449 = "TI")
 */
uint16_t Adafruit_TMAG3001::getManufacturerID() {
  Adafruit_BusIO_Register reg = Adafruit_BusIO_Register(
      i2c_dev, TMAG3001_REG_MANUFACTURER_ID_LSB, 2, LSBFIRST);
  return reg.read();
}

/*!
 * @brief Get the device ID
 * @return Device ID (version bits[3:2]: 0=x1 variant, 2=x2 variant)
 */
uint8_t Adafruit_TMAG3001::getDeviceID() {
  Adafruit_BusIO_Register reg =
      Adafruit_BusIO_Register(i2c_dev, TMAG3001_REG_DEVICE_ID, 1);
  return reg.read();
}

/*!
 * @brief Set which magnetic channels are enabled
 * @param channels Channel configuration
 * @return True on success
 */
bool Adafruit_TMAG3001::setMagneticChannels(tmag3001_mag_ch_en_t channels) {
  Adafruit_BusIO_Register reg =
      Adafruit_BusIO_Register(i2c_dev, TMAG3001_REG_SENSOR_CONFIG_1, 1);
  Adafruit_BusIO_RegisterBits mag_ch_en =
      Adafruit_BusIO_RegisterBits(&reg, 4, 4);
  return mag_ch_en.write(channels);
}

/*!
 * @brief Get which magnetic channels are enabled
 * @return Current channel configuration
 */
tmag3001_mag_ch_en_t Adafruit_TMAG3001::getMagneticChannels() {
  Adafruit_BusIO_Register reg =
      Adafruit_BusIO_Register(i2c_dev, TMAG3001_REG_SENSOR_CONFIG_1, 1);
  Adafruit_BusIO_RegisterBits mag_ch_en =
      Adafruit_BusIO_RegisterBits(&reg, 4, 4);
  return (tmag3001_mag_ch_en_t)mag_ch_en.read();
}

/*!
 * @brief Set the XY axis range
 * @param wide True for wide range (80mT/240mT), false for narrow (40mT/120mT)
 * @return True on success
 */
bool Adafruit_TMAG3001::setXYRangeWide(bool wide) {
  Adafruit_BusIO_Register reg =
      Adafruit_BusIO_Register(i2c_dev, TMAG3001_REG_SENSOR_CONFIG_2, 1);
  Adafruit_BusIO_RegisterBits x_y_range =
      Adafruit_BusIO_RegisterBits(&reg, 1, 1);

  if (!x_y_range.write(wide ? 1 : 0)) {
    return false;
  }

  // Update stored range
  if (_is_x2_variant) {
    _range_xy = wide ? TMAG3001_RANGE_240MT : TMAG3001_RANGE_120MT;
  } else {
    _range_xy = wide ? TMAG3001_RANGE_80MT : TMAG3001_RANGE_40MT;
  }
  return true;
}

/*!
 * @brief Get the XY axis range setting
 * @return True if wide range
 */
bool Adafruit_TMAG3001::getXYRangeWide() {
  Adafruit_BusIO_Register reg =
      Adafruit_BusIO_Register(i2c_dev, TMAG3001_REG_SENSOR_CONFIG_2, 1);
  Adafruit_BusIO_RegisterBits x_y_range =
      Adafruit_BusIO_RegisterBits(&reg, 1, 1);
  return x_y_range.read() == 1;
}

/*!
 * @brief Set the Z axis range
 * @param wide True for wide range (80mT/240mT), false for narrow (40mT/120mT)
 * @return True on success
 */
bool Adafruit_TMAG3001::setZRangeWide(bool wide) {
  Adafruit_BusIO_Register reg =
      Adafruit_BusIO_Register(i2c_dev, TMAG3001_REG_SENSOR_CONFIG_2, 1);
  Adafruit_BusIO_RegisterBits z_range = Adafruit_BusIO_RegisterBits(&reg, 1, 0);

  if (!z_range.write(wide ? 1 : 0)) {
    return false;
  }

  // Update stored range
  if (_is_x2_variant) {
    _range_z = wide ? TMAG3001_RANGE_240MT : TMAG3001_RANGE_120MT;
  } else {
    _range_z = wide ? TMAG3001_RANGE_80MT : TMAG3001_RANGE_40MT;
  }
  return true;
}

/*!
 * @brief Get the Z axis range setting
 * @return True if wide range
 */
bool Adafruit_TMAG3001::getZRangeWide() {
  Adafruit_BusIO_Register reg =
      Adafruit_BusIO_Register(i2c_dev, TMAG3001_REG_SENSOR_CONFIG_2, 1);
  Adafruit_BusIO_RegisterBits z_range = Adafruit_BusIO_RegisterBits(&reg, 1, 0);
  return z_range.read() == 1;
}

/*!
 * @brief Set the conversion averaging
 * @param avg Averaging setting (1x to 32x)
 * @return True on success
 */
bool Adafruit_TMAG3001::setConversionAverage(tmag3001_conv_avg_t avg) {
  Adafruit_BusIO_Register reg =
      Adafruit_BusIO_Register(i2c_dev, TMAG3001_REG_DEVICE_CONFIG_1, 1);
  Adafruit_BusIO_RegisterBits conv_avg =
      Adafruit_BusIO_RegisterBits(&reg, 3, 2);
  return conv_avg.write(avg);
}

/*!
 * @brief Get the conversion averaging setting
 * @return Current averaging setting
 */
tmag3001_conv_avg_t Adafruit_TMAG3001::getConversionAverage() {
  Adafruit_BusIO_Register reg =
      Adafruit_BusIO_Register(i2c_dev, TMAG3001_REG_DEVICE_CONFIG_1, 1);
  Adafruit_BusIO_RegisterBits conv_avg =
      Adafruit_BusIO_RegisterBits(&reg, 3, 2);
  return (tmag3001_conv_avg_t)conv_avg.read();
}

/*!
 * @brief Set the operating mode
 * @param mode Operating mode
 * @return True on success
 */
bool Adafruit_TMAG3001::setOperatingMode(tmag3001_operating_mode_t mode) {
  Adafruit_BusIO_Register reg =
      Adafruit_BusIO_Register(i2c_dev, TMAG3001_REG_DEVICE_CONFIG_2, 1);
  Adafruit_BusIO_RegisterBits operating_mode =
      Adafruit_BusIO_RegisterBits(&reg, 2, 0);

  // The ADDR pin is only sampled in standby and continuous modes, so the
  // address must be stored in the device before entering a sleep mode
  if (mode == TMAG3001_MODE_SLEEP || mode == TMAG3001_MODE_WAKEUP_SLEEP) {
    Adafruit_BusIO_Register addr_reg =
        Adafruit_BusIO_Register(i2c_dev, TMAG3001_REG_I2C_ADDRESS, 1);
    if (!addr_reg.write((i2c_dev->address() << 1) | 0x01)) {
      return false;
    }
  }
  return operating_mode.write(mode);
}

/*!
 * @brief Get the operating mode
 * @return Current operating mode
 */
tmag3001_operating_mode_t Adafruit_TMAG3001::getOperatingMode() {
  Adafruit_BusIO_Register reg =
      Adafruit_BusIO_Register(i2c_dev, TMAG3001_REG_DEVICE_CONFIG_2, 1);
  Adafruit_BusIO_RegisterBits operating_mode =
      Adafruit_BusIO_RegisterBits(&reg, 2, 0);
  return (tmag3001_operating_mode_t)operating_mode.read();
}

/*!
 * @brief Set the sleep time for wake-up and sleep mode
 * @param time Sleep time setting
 * @return True on success
 */
bool Adafruit_TMAG3001::setSleepTime(tmag3001_sleeptime_t time) {
  Adafruit_BusIO_Register reg =
      Adafruit_BusIO_Register(i2c_dev, TMAG3001_REG_SENSOR_CONFIG_1, 1);
  Adafruit_BusIO_RegisterBits sleeptime =
      Adafruit_BusIO_RegisterBits(&reg, 4, 0);
  return sleeptime.write(time);
}

/*!
 * @brief Get the sleep time setting
 * @return Current sleep time
 */
tmag3001_sleeptime_t Adafruit_TMAG3001::getSleepTime() {
  Adafruit_BusIO_Register reg =
      Adafruit_BusIO_Register(i2c_dev, TMAG3001_REG_SENSOR_CONFIG_1, 1);
  Adafruit_BusIO_RegisterBits sleeptime =
      Adafruit_BusIO_RegisterBits(&reg, 4, 0);
  return (tmag3001_sleeptime_t)sleeptime.read();
}

/*!
 * @brief Set low noise mode
 * @param enable True for low noise, false for low power
 * @return True on success
 */
bool Adafruit_TMAG3001::setLowNoiseMode(bool enable) {
  Adafruit_BusIO_Register reg =
      Adafruit_BusIO_Register(i2c_dev, TMAG3001_REG_DEVICE_CONFIG_2, 1);
  Adafruit_BusIO_RegisterBits lp_ln = Adafruit_BusIO_RegisterBits(&reg, 1, 4);
  return lp_ln.write(enable ? 1 : 0);
}

/*!
 * @brief Get low noise mode setting
 * @return True if low noise mode enabled
 */
bool Adafruit_TMAG3001::getLowNoiseMode() {
  Adafruit_BusIO_Register reg =
      Adafruit_BusIO_Register(i2c_dev, TMAG3001_REG_DEVICE_CONFIG_2, 1);
  Adafruit_BusIO_RegisterBits lp_ln = Adafruit_BusIO_RegisterBits(&reg, 1, 4);
  return lp_ln.read() == 1;
}

/*!
 * @brief Set the magnet temperature compensation
 * @param tempco Temperature coefficient setting
 * @return True on success
 */
bool Adafruit_TMAG3001::setMagTempComp(tmag3001_mag_tempco_t tempco) {
  Adafruit_BusIO_Register reg =
      Adafruit_BusIO_Register(i2c_dev, TMAG3001_REG_DEVICE_CONFIG_1, 1);
  Adafruit_BusIO_RegisterBits mag_tempco =
      Adafruit_BusIO_RegisterBits(&reg, 2, 5);
  return mag_tempco.write(tempco);
}

/*!
 * @brief Get the magnet temperature compensation setting
 * @return Current temperature compensation
 */
tmag3001_mag_tempco_t Adafruit_TMAG3001::getMagTempComp() {
  Adafruit_BusIO_Register reg =
      Adafruit_BusIO_Register(i2c_dev, TMAG3001_REG_DEVICE_CONFIG_1, 1);
  Adafruit_BusIO_RegisterBits mag_tempco =
      Adafruit_BusIO_RegisterBits(&reg, 2, 5);
  return (tmag3001_mag_tempco_t)mag_tempco.read();
}

/*!
 * @brief Set the angle calculation axis pair
 * @param angle Angle calculation setting
 * @return True on success
 */
bool Adafruit_TMAG3001::setAngleCalculation(tmag3001_angle_en_t angle) {
  Adafruit_BusIO_Register reg =
      Adafruit_BusIO_Register(i2c_dev, TMAG3001_REG_SENSOR_CONFIG_2, 1);
  Adafruit_BusIO_RegisterBits angle_en =
      Adafruit_BusIO_RegisterBits(&reg, 2, 2);
  return angle_en.write(angle);
}

/*!
 * @brief Get the angle calculation axis pair
 * @return Current angle calculation setting
 */
tmag3001_angle_en_t Adafruit_TMAG3001::getAngleCalculation() {
  Adafruit_BusIO_Register reg =
      Adafruit_BusIO_Register(i2c_dev, TMAG3001_REG_SENSOR_CONFIG_2, 1);
  Adafruit_BusIO_RegisterBits angle_en =
      Adafruit_BusIO_RegisterBits(&reg, 2, 2);
  return (tmag3001_angle_en_t)angle_en.read();
}

/*!
 * @brief Enable or disable the temperature channel
 * @param enable True to enable temperature measurement
 * @return True on success, false if asked to disable (not supported)
 */
bool Adafruit_TMAG3001::enableTemperature(bool enable) {
  // No enable bit on the TMAG3001: temperature is always converted while a
  // magnetic channel is enabled, so it cannot be disabled separately
  return enable;
}

/*!
 * @brief Check if temperature channel is enabled
 * @return True if enabled
 */
bool Adafruit_TMAG3001::temperatureEnabled() {
  return getMagneticChannels() != TMAG3001_MAG_CH_OFF;
}

/*!
 * @brief Read raw X-axis value
 * @return Raw 16-bit signed value
 */
int16_t Adafruit_TMAG3001::readX() {
  Adafruit_BusIO_Register reg =
      Adafruit_BusIO_Register(i2c_dev, TMAG3001_REG_X_MSB_RESULT, 2, MSBFIRST);
  return (int16_t)reg.read();
}

/*!
 * @brief Read raw Y-axis value
 * @return Raw 16-bit signed value
 */
int16_t Adafruit_TMAG3001::readY() {
  Adafruit_BusIO_Register reg =
      Adafruit_BusIO_Register(i2c_dev, TMAG3001_REG_Y_MSB_RESULT, 2, MSBFIRST);
  return (int16_t)reg.read();
}

/*!
 * @brief Read raw Z-axis value
 * @return Raw 16-bit signed value
 */
int16_t Adafruit_TMAG3001::readZ() {
  Adafruit_BusIO_Register reg =
      Adafruit_BusIO_Register(i2c_dev, TMAG3001_REG_Z_MSB_RESULT, 2, MSBFIRST);
  return (int16_t)reg.read();
}

/*!
 * @brief Convert raw value to microTesla
 * @param raw Raw 16-bit value
 * @param range_mT Full scale in milliTesla
 * @return Value in microTesla
 */
float Adafruit_TMAG3001::rawToMicroTesla(int16_t raw, float range_mT) {
  // Formula: B(mT) = (raw / 32768) * range
  // Then multiply by 1000 to get uT
  return (raw / 32768.0) * range_mT * 1000.0;
}

/*!
 * @brief Read X-axis magnetic field in microTesla
 * @return Magnetic field in uT
 */
float Adafruit_TMAG3001::readMagneticX() {
  return rawToMicroTesla(readX(), _range_xy);
}

/*!
 * @brief Read Y-axis magnetic field in microTesla
 * @return Magnetic field in uT
 */
float Adafruit_TMAG3001::readMagneticY() {
  return rawToMicroTesla(readY(), _range_xy);
}

/*!
 * @brief Read Z-axis magnetic field in microTesla
 * @return Magnetic field in uT
 */
float Adafruit_TMAG3001::readMagneticZ() {
  return rawToMicroTesla(readZ(), _range_z);
}

/*!
 * @brief Get the temperature reading
 * @return Temperature in degrees Celsius
 */
float Adafruit_TMAG3001::getTemperature() {
  Adafruit_BusIO_Register reg =
      Adafruit_BusIO_Register(i2c_dev, TMAG3001_REG_T_MSB_RESULT, 2, MSBFIRST);
  int16_t raw = (int16_t)reg.read();
  // Formula: T = 25.0 + (raw - 17512) / 58.2
  return TMAG3001_TEMP_SENS_T0 +
         ((raw - TMAG3001_TEMP_ADC_T0) / TMAG3001_TEMP_ADC_RES);
}

/*!
 * @brief Read the calculated angle
 * @return Angle in degrees (0-360)
 */
float Adafruit_TMAG3001::readAngle() {
  Adafruit_BusIO_Register reg = Adafruit_BusIO_Register(
      i2c_dev, TMAG3001_REG_ANGLE_RESULT_MSB, 2, MSBFIRST);
  uint16_t raw = reg.read() & 0x1FFF; // 13-bit value

  // Bits [12:4] = 9-bit integer (0-360°), bits [3:0] = 4-bit fraction (/16)
  return (float)(raw >> 4) + ((raw & 0x0F) / 16.0);
}

/*!
 * @brief Read the calculated magnitude
 * @return 8-bit magnitude value
 */
uint8_t Adafruit_TMAG3001::readMagnitude() {
  Adafruit_BusIO_Register reg =
      Adafruit_BusIO_Register(i2c_dev, TMAG3001_REG_MAGNITUDE_RESULT, 1);
  return reg.read();
}

/*!
 * @brief Read the calculated magnitude in milliTesla
 * @details Converts the 8-bit magnitude register using the current range
 *          setting. Magnitude is sqrt(ch1^2 + ch2^2) for the two axes
 *          selected by setAngleCalculation().
 * @return Magnitude in milliTesla
 */
float Adafruit_TMAG3001::readMagnitudeMT() {
  uint8_t raw = readMagnitude();
  // Magnitude uses the XY range for XY angle, or the appropriate range
  // for the selected axis pair. Use XY range as the base since angle
  // default is XY.
  tmag3001_angle_en_t angle_mode = getAngleCalculation();
  float range;
  if (angle_mode == TMAG3001_ANGLE_XZ) {
    // First axis X (XY range), second axis Z (Z range) — use max
    range = max(_range_xy, _range_z);
  } else if (angle_mode == TMAG3001_ANGLE_YZ) {
    // First axis Y (XY range), second axis Z (Z range) — use max
    range = max(_range_xy, _range_z);
  } else {
    // XY or OFF — both axes use XY range
    range = _range_xy;
  }
  return (float)raw * range / 128.0;
}

/*!
 * @brief Enable or disable CRC
 * @param enable True to enable CRC
 * @return True on success
 */
bool Adafruit_TMAG3001::enableCRC(bool enable) {
  Adafruit_BusIO_Register reg =
      Adafruit_BusIO_Register(i2c_dev, TMAG3001_REG_DEVICE_CONFIG_1, 1);
  Adafruit_BusIO_RegisterBits crc_en = Adafruit_BusIO_RegisterBits(&reg, 1, 7);
  return crc_en.write(enable ? 1 : 0);
}

/*!
 * @brief Check if CRC is enabled
 * @return True if CRC enabled
 */
bool Adafruit_TMAG3001::crcEnabled() {
  Adafruit_BusIO_Register reg =
      Adafruit_BusIO_Register(i2c_dev, TMAG3001_REG_DEVICE_CONFIG_1, 1);
  Adafruit_BusIO_RegisterBits crc_en = Adafruit_BusIO_RegisterBits(&reg, 1, 7);
  return crc_en.read() == 1;
}

/*!
 * @brief Set the interrupt mode
 * @param mode Interrupt mode setting
 * @return True on success
 */
bool Adafruit_TMAG3001::setInterruptMode(tmag3001_int_mode_t mode) {
  Adafruit_BusIO_Register reg =
      Adafruit_BusIO_Register(i2c_dev, TMAG3001_REG_INT_CONFIG_1, 1);
  Adafruit_BusIO_RegisterBits int_mode =
      Adafruit_BusIO_RegisterBits(&reg, 3, 2);
  return int_mode.write(mode);
}

/*!
 * @brief Get the interrupt mode
 * @return Current interrupt mode
 */
tmag3001_int_mode_t Adafruit_TMAG3001::getInterruptMode() {
  Adafruit_BusIO_Register reg =
      Adafruit_BusIO_Register(i2c_dev, TMAG3001_REG_INT_CONFIG_1, 1);
  Adafruit_BusIO_RegisterBits int_mode =
      Adafruit_BusIO_RegisterBits(&reg, 3, 2);
  return (tmag3001_int_mode_t)int_mode.read();
}

/*!
 * @brief Enable or disable result interrupt
 * @param enable True to enable
 * @return True on success
 */
bool Adafruit_TMAG3001::enableResultInterrupt(bool enable) {
  Adafruit_BusIO_Register reg =
      Adafruit_BusIO_Register(i2c_dev, TMAG3001_REG_INT_CONFIG_1, 1);
  Adafruit_BusIO_RegisterBits rslt_int =
      Adafruit_BusIO_RegisterBits(&reg, 1, 7);
  return rslt_int.write(enable ? 1 : 0);
}

/*!
 * @brief Enable or disable threshold interrupt
 * @details While enabled, the gain register (and the offset registers when
 *          angle calculation is off) act as high thresholds instead.
 * @param enable True to enable
 * @return True on success
 */
bool Adafruit_TMAG3001::enableThresholdInterrupt(bool enable) {
  // THR_SEL = 2 makes the device use the X/Y/Z threshold registers
  Adafruit_BusIO_Register cfg3 =
      Adafruit_BusIO_Register(i2c_dev, TMAG3001_REG_SENSOR_CONFIG_3, 1);
  Adafruit_BusIO_RegisterBits thr_sel =
      Adafruit_BusIO_RegisterBits(&cfg3, 2, 4);
  if (!thr_sel.write(enable ? 2 : 0)) {
    return false;
  }

  Adafruit_BusIO_Register reg =
      Adafruit_BusIO_Register(i2c_dev, TMAG3001_REG_INT_CONFIG_1, 1);
  Adafruit_BusIO_RegisterBits thrsld_int =
      Adafruit_BusIO_RegisterBits(&reg, 1, 6);
  return thrsld_int.write(enable ? 1 : 0);
}

/*!
 * @brief Set interrupt pin to pulsed or latched mode
 * @param pulsed True for pulsed (10us pulse), false for latched
 * @return True on success
 */
bool Adafruit_TMAG3001::setInterruptPulsed(bool pulsed) {
  Adafruit_BusIO_Register reg =
      Adafruit_BusIO_Register(i2c_dev, TMAG3001_REG_INT_CONFIG_1, 1);
  Adafruit_BusIO_RegisterBits int_state =
      Adafruit_BusIO_RegisterBits(&reg, 1, 5);
  return int_state.write(pulsed ? 1 : 0);
}

/*!
 * @brief Get interrupt pin mode
 * @return True if pulsed, false if latched
 */
bool Adafruit_TMAG3001::getInterruptPulsed() {
  Adafruit_BusIO_Register reg =
      Adafruit_BusIO_Register(i2c_dev, TMAG3001_REG_INT_CONFIG_1, 1);
  Adafruit_BusIO_RegisterBits int_state =
      Adafruit_BusIO_RegisterBits(&reg, 1, 5);
  return int_state.read() == 1;
}

/*!
 * @brief Set X-axis threshold
 * @param threshold Signed threshold value (-127 to 127). The device ignores
 *                  the sign for interrupts, it is used in unipolar switch mode
 * @return True on success
 */
bool Adafruit_TMAG3001::setXThreshold(int8_t threshold) {
  Adafruit_BusIO_Register reg =
      Adafruit_BusIO_Register(i2c_dev, TMAG3001_REG_X_THR_CONFIG, 1);
  // Thresholds are sign-magnitude: bit 7 = sign, bits 6:0 = magnitude
  uint8_t mag = min(abs((int)threshold), 127);
  return reg.write(threshold < 0 ? (0x80 | mag) : mag);
}

/*!
 * @brief Get X-axis threshold
 * @return Current X threshold
 */
int8_t Adafruit_TMAG3001::getXThreshold() {
  Adafruit_BusIO_Register reg =
      Adafruit_BusIO_Register(i2c_dev, TMAG3001_REG_X_THR_CONFIG, 1);
  uint8_t raw = reg.read();
  int8_t mag = raw & 0x7F;
  return (raw & 0x80) ? -mag : mag;
}

/*!
 * @brief Set Y-axis threshold
 * @param threshold Signed threshold value (-127 to 127). The device ignores
 *                  the sign for interrupts, it is used in unipolar switch mode
 * @return True on success
 */
bool Adafruit_TMAG3001::setYThreshold(int8_t threshold) {
  Adafruit_BusIO_Register reg =
      Adafruit_BusIO_Register(i2c_dev, TMAG3001_REG_Y_THR_CONFIG, 1);
  // Thresholds are sign-magnitude: bit 7 = sign, bits 6:0 = magnitude
  uint8_t mag = min(abs((int)threshold), 127);
  return reg.write(threshold < 0 ? (0x80 | mag) : mag);
}

/*!
 * @brief Get Y-axis threshold
 * @return Current Y threshold
 */
int8_t Adafruit_TMAG3001::getYThreshold() {
  Adafruit_BusIO_Register reg =
      Adafruit_BusIO_Register(i2c_dev, TMAG3001_REG_Y_THR_CONFIG, 1);
  uint8_t raw = reg.read();
  int8_t mag = raw & 0x7F;
  return (raw & 0x80) ? -mag : mag;
}

/*!
 * @brief Set Z-axis threshold
 * @param threshold Signed threshold value (-127 to 127). The device ignores
 *                  the sign for interrupts, it is used in unipolar switch mode
 * @return True on success
 */
bool Adafruit_TMAG3001::setZThreshold(int8_t threshold) {
  Adafruit_BusIO_Register reg =
      Adafruit_BusIO_Register(i2c_dev, TMAG3001_REG_Z_THR_CONFIG, 1);
  // Thresholds are sign-magnitude: bit 7 = sign, bits 6:0 = magnitude
  uint8_t mag = min(abs((int)threshold), 127);
  return reg.write(threshold < 0 ? (0x80 | mag) : mag);
}

/*!
 * @brief Get Z-axis threshold
 * @return Current Z threshold
 */
int8_t Adafruit_TMAG3001::getZThreshold() {
  Adafruit_BusIO_Register reg =
      Adafruit_BusIO_Register(i2c_dev, TMAG3001_REG_Z_THR_CONFIG, 1);
  uint8_t raw = reg.read();
  int8_t mag = raw & 0x7F;
  return (raw & 0x80) ? -mag : mag;
}

/*!
 * @brief Set temperature threshold
 * @param threshold Unused
 * @return Always false, not supported by the TMAG3001
 */
bool Adafruit_TMAG3001::setTemperatureThreshold(uint8_t threshold) {
  // The TMAG3001 has no temperature threshold, register 0x07 is now
  // Sensor_Config_3 and must not be written here
  (void)threshold;
  return false;
}

/*!
 * @brief Get temperature threshold
 * @return Always 0, not supported by the TMAG3001
 */
uint8_t Adafruit_TMAG3001::getTemperatureThreshold() {
  return 0;
}

/*!
 * @brief Set gain correction value
 * @param value Gain value (0-255, 0 means 1.0)
 * @return True on success
 */
bool Adafruit_TMAG3001::setGainValue(uint8_t value) {
  Adafruit_BusIO_Register reg =
      Adafruit_BusIO_Register(i2c_dev, TMAG3001_REG_MAG_GAIN_CONFIG, 1);
  return reg.write(value);
}

/*!
 * @brief Get gain correction value
 * @return Current gain value
 */
uint8_t Adafruit_TMAG3001::getGainValue() {
  Adafruit_BusIO_Register reg =
      Adafruit_BusIO_Register(i2c_dev, TMAG3001_REG_MAG_GAIN_CONFIG, 1);
  return reg.read();
}

/*!
 * @brief Set first axis offset correction
 * @param offset 8-bit signed offset
 * @return True on success
 */
bool Adafruit_TMAG3001::setOffset1(int8_t offset) {
  Adafruit_BusIO_Register reg =
      Adafruit_BusIO_Register(i2c_dev, TMAG3001_REG_MAG_OFFSET_CONFIG_1, 1);
  return reg.write((uint8_t)offset);
}

/*!
 * @brief Get first axis offset
 * @return Current offset value
 */
int8_t Adafruit_TMAG3001::getOffset1() {
  Adafruit_BusIO_Register reg =
      Adafruit_BusIO_Register(i2c_dev, TMAG3001_REG_MAG_OFFSET_CONFIG_1, 1);
  return (int8_t)reg.read();
}

/*!
 * @brief Set second axis offset correction
 * @param offset 8-bit signed offset
 * @return True on success
 */
bool Adafruit_TMAG3001::setOffset2(int8_t offset) {
  Adafruit_BusIO_Register reg =
      Adafruit_BusIO_Register(i2c_dev, TMAG3001_REG_MAG_OFFSET_CONFIG_2, 1);
  return reg.write((uint8_t)offset);
}

/*!
 * @brief Get second axis offset
 * @return Current offset value
 */
int8_t Adafruit_TMAG3001::getOffset2() {
  Adafruit_BusIO_Register reg =
      Adafruit_BusIO_Register(i2c_dev, TMAG3001_REG_MAG_OFFSET_CONFIG_2, 1);
  return (int8_t)reg.read();
}

/*!
 * @brief Get conversion status register
 * @return Status byte
 */
uint8_t Adafruit_TMAG3001::getConversionStatus() {
  Adafruit_BusIO_Register reg =
      Adafruit_BusIO_Register(i2c_dev, TMAG3001_REG_CONV_STATUS, 1);
  return reg.read();
}

/*!
 * @brief Get device status register
 * @return Status byte
 */
uint8_t Adafruit_TMAG3001::getDeviceStatus() {
  Adafruit_BusIO_Register reg =
      Adafruit_BusIO_Register(i2c_dev, TMAG3001_REG_DEVICE_STATUS, 1);
  return reg.read();
}

/*!
 * @brief Trigger a single conversion (for standby mode)
 * @return True on success
 */
bool Adafruit_TMAG3001::triggerConversion() {
  // Switch to continuous mode to trigger a fresh conversion, then back to
  // standby. The sensor latches new data in continuous mode and we can read
  // it after switching back.
  if (!setOperatingMode(TMAG3001_MODE_CONTINUOUS)) {
    return false;
  }
  delay(5); // Allow conversion to complete
  if (!setOperatingMode(TMAG3001_MODE_STANDBY)) {
    return false;
  }
  return true;
}

/*!
 * @brief Get sensor event data (Adafruit_Sensor interface)
 * @param event Pointer to event structure to fill
 * @return True on success
 */
bool Adafruit_TMAG3001::getEvent(sensors_event_t* event) {
  memset(event, 0, sizeof(sensors_event_t));

  event->version = sizeof(sensors_event_t);
  event->sensor_id = _sensorID;
  event->type = SENSOR_TYPE_MAGNETIC_FIELD;
  event->timestamp = millis();

  event->magnetic.x = readMagneticX();
  event->magnetic.y = readMagneticY();
  event->magnetic.z = readMagneticZ();

  return true;
}

/*!
 * @brief Get sensor details (Adafruit_Sensor interface)
 * @param sensor Pointer to sensor structure to fill
 */
void Adafruit_TMAG3001::getSensor(sensor_t* sensor) {
  memset(sensor, 0, sizeof(sensor_t));

  strncpy(sensor->name, "TMAG3001", sizeof(sensor->name) - 1);
  sensor->name[sizeof(sensor->name) - 1] = 0;
  sensor->version = 1;
  sensor->sensor_id = _sensorID;
  sensor->type = SENSOR_TYPE_MAGNETIC_FIELD;
  sensor->min_delay = 0;

  // Values in microTesla based on variant and range
  float max_range_uT = _range_xy * 1000.0; // Convert mT to uT
  sensor->max_value = max_range_uT;
  sensor->min_value = -max_range_uT;

  // Resolution: range / 32768 * 1000 uT
  sensor->resolution = (max_range_uT * 2.0) / 65536.0;
}
