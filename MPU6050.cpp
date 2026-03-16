/**
 * =====================================================================
 * MPU6050 6-Axis IMU Library - Motion & Temperature Detection
 * =====================================================================
 *
 * The MPU6050 is a 6-axis Inertial Measurement Unit (IMU) containing:
 * - 3-axis accelerometer (measures linear acceleration/tilt)
 * - 3-axis gyroscope (measures angular velocity/rotation)
 * - Temperature sensor
 *
 * For anti-theft detection, this library provides:
 * - Motion detection by comparing accelerometer readings over time
 * - Temperature monitoring for thermal anomaly detection
 * - Complementary filter to fuse accelerometer + gyroscope data
 *
 * Communication: I2C (address 0x68)
 * =====================================================================
 */

#include "MPU6050.h"

/**
 * Constructor: Initialize MPU6050 with default filter coefficients
 * @param w  Reference to I2C Wire object
 *
 * Default complementary filter weights:
 * - Gyroscope: 98% (fast response, but drifts over time)
 * - Accelerometer: 2% (stable but noisy)
 */
MPU6050::MPU6050(TwoWire &w){
	wire = &w;
	accCoef = 0.02f;   // Accelerometer weight (2%)
	gyroCoef = 0.98f;  // Gyroscope weight (98%)
}

/**
 * Constructor with custom filter coefficients
 * @param w   Reference to I2C Wire object
 * @param aC  Accelerometer coefficient (0-1)
 * @param gC  Gyroscope coefficient (0-1)
 * Note: aC + gC should equal 1.0 for optimal performance
 */
MPU6050::MPU6050(TwoWire &w, float aC, float gC){
	wire = &w;
	accCoef = aC;
	gyroCoef = gC;
}

void MPU6050::begin(){
	writeMPU6050(MPU6050_SMPLRT_DIV, 0x00);
	writeMPU6050(MPU6050_CONFIG, 0x00);
	writeMPU6050(MPU6050_GYRO_CONFIG, 0x08);
	writeMPU6050(MPU6050_ACCEL_CONFIG, 0x00);
	writeMPU6050(MPU6050_PWR_MGMT_1, 0x01);
	this->update();
	angleGyroX = 0;
	angleGyroY = 0;
  angleX = this->getAccAngleX();
  angleY = this->getAccAngleY();
  preInterval = millis();
}

void MPU6050::writeMPU6050(byte reg, byte data){
	wire->beginTransmission(MPU6050_ADDR);
	wire->write(reg);
	wire->write(data);
	wire->endTransmission();
}

byte MPU6050::readMPU6050(byte reg) {
	wire->beginTransmission(MPU6050_ADDR);
	wire->write(reg);
	wire->endTransmission(true);
	wire->requestFrom((uint8_t)MPU6050_ADDR, (size_t)2/*length*/);
	byte data =  wire->read();
	wire->read();
	return data;
}

void MPU6050::setGyroOffsets(float x, float y, float z){
	gyroXoffset = x;
	gyroYoffset = y;
	gyroZoffset = z;
}

/**
 * Calculate gyroscope offset calibration
 *
 * CRITICAL: Device MUST be completely stationary during this process!
 *
 * The gyroscope measures angular velocity. When stationary, it should
 * read 0°/s, but due to sensor imperfections it has a constant drift/bias.
 * This function measures that bias by taking 3000 samples and averaging.
 *
 * Process:
 * 1. Take 3000 samples over ~3-4 seconds
 * 2. Convert raw gyro values to degrees/second (divide by 65.5)
 * 3. Calculate average = drift offset for each axis
 * 4. Store offsets to be subtracted from all future readings
 *
 * Why 3000 samples? Provides excellent noise reduction and accuracy.
 * Why 65.5? Gyro sensitivity at ±500°/s range = 65.5 LSB/(°/s)
 *
 * @param console  If true, print progress to Serial monitor
 */
void MPU6050::calcGyroOffsets(bool console){
	float x = 0, y = 0, z = 0;  // Accumulators for X, Y, Z axes
	int16_t rx, ry, rz;         // Raw gyro readings

	delay(1000);  // Settling time

	if(console){
		Serial.println();
		Serial.println("========================================");
		Serial.println("calculate gyro offsets");
		Serial.print("DO NOT MOVE A MPU6050");
	}

	// Take 3000 samples to calculate offset
	for(int i = 0; i < 3000; i++){
		if(console && i % 1000 == 0){
			Serial.print(".");  // Progress indicator
		}

		// Read all sensor data (we only need gyro, but must read all)
		wire->beginTransmission(MPU6050_ADDR);
		wire->write(0x3B);  // Start at register 0x3B (ACCEL_XOUT_H)
		wire->endTransmission(false);
		wire->requestFrom((int)MPU6050_ADDR, 14, (int)true);

		// Skip accelerometer data (6 bytes) and temperature (2 bytes)
		wire->read() << 8 | wire->read();  // AccX
		wire->read() << 8 | wire->read();  // AccY
		wire->read() << 8 | wire->read();  // AccZ
		wire->read() << 8 | wire->read();  // Temp

		// Read gyroscope data (6 bytes total, 2 per axis)
		rx = wire->read() << 8 | wire->read();  // GyroX
		ry = wire->read() << 8 | wire->read();  // GyroY
		rz = wire->read() << 8 | wire->read();  // GyroZ

		// Convert to degrees/second and accumulate
		// Division by 65.5 = sensitivity at ±500°/s range
		x += ((float)rx) / 65.5;
		y += ((float)ry) / 65.5;
		z += ((float)rz) / 65.5;
	}

	// Calculate average offset for each axis
	gyroXoffset = x / 3000;
	gyroYoffset = y / 3000;
	gyroZoffset = z / 3000;

	if(console){
		Serial.println();
		Serial.println("Done!!!");
		Serial.print("X : ");Serial.println(gyroXoffset);
		Serial.print("Y : ");Serial.println(gyroYoffset);
		Serial.print("Z : ");Serial.println(gyroZoffset);
		Serial.println("Program will start after 3 seconds");
		Serial.print("========================================");
		delay(3000);
	}
}

void MPU6050::update(){
	wire->beginTransmission(MPU6050_ADDR);
	wire->write(0x3B);
	wire->endTransmission(false);
	wire->requestFrom((int)MPU6050_ADDR, 14, (int)true);

	rawAccX = wire->read() << 8 | wire->read();
	rawAccY = wire->read() << 8 | wire->read();
	rawAccZ = wire->read() << 8 | wire->read();
	rawTemp = wire->read() << 8 | wire->read();
	rawGyroX = wire->read() << 8 | wire->read();
	rawGyroY = wire->read() << 8 | wire->read();
	rawGyroZ = wire->read() << 8 | wire->read();

	temp = (rawTemp + 12412.0) / 340.0;

	accX = ((float)rawAccX) / 16384.0;
	accY = ((float)rawAccY) / 16384.0;
	accZ = ((float)rawAccZ) / 16384.0;

	angleAccX = atan2(accY, accZ + abs(accX)) * 360 / 2.0 / PI;
	angleAccY = atan2(accX, accZ + abs(accY)) * 360 / -2.0 / PI;

	gyroX = ((float)rawGyroX) / 65.5;
	gyroY = ((float)rawGyroY) / 65.5;
	gyroZ = ((float)rawGyroZ) / 65.5;

	gyroX -= gyroXoffset;
	gyroY -= gyroYoffset;
	gyroZ -= gyroZoffset;

	interval = (millis() - preInterval) * 0.001;

	angleGyroX += gyroX * interval;
	angleGyroY += gyroY * interval;
	angleGyroZ += gyroZ * interval;

	angleX = (gyroCoef * (angleX + gyroX * interval)) + (accCoef * angleAccX);
	angleY = (gyroCoef * (angleY + gyroY * interval)) + (accCoef * angleAccY);
	angleZ = angleGyroZ;

	preInterval = millis();

}
/**
 * Save current accelerometer position
 *
 * Stores the current X, Y, Z acceleration values for later comparison.
 * This is used to detect motion by comparing current vs. previous position.
 *
 * Called every 1 second in the main loop to establish a baseline for
 * motion detection.
 *
 * Units: g-force (1.0 = Earth's gravity = 9.81 m/s²)
 */
void MPU6050::savePosition()
{
	Old_accX = accX;  // Save current X-axis acceleration
	Old_accY = accY;  // Save current Y-axis acceleration
	Old_accZ = accZ;  // Save current Z-axis acceleration
}

/**
 * Evaluate motion alarm for anti-theft detection
 *
 * Compares current accelerometer readings with previously saved values.
 * If any axis has changed by more than 0.16 g, motion is detected.
 *
 * Motion detection threshold: 0.16 g (≈ 1.57 m/s²)
 * - Too low → false alarms from vibration/wind
 * - Too high → may miss actual tampering attempts
 * - 0.16 g is empirically chosen for smart meter anti-theft
 *
 * @return  true  = No motion (device is stable)
 *          false = Motion detected (potential theft/tampering)
 */
bool MPU6050::evaluateMotionAlarm()
{
	// Check if acceleration changed by more than 0.16 g on ANY axis
	if (abs(Old_accX - accX) > 0.16 ||
	    abs(Old_accY - accY) > 0.16 ||
	    abs(Old_accZ - accZ) > 0.16)
	{
		d = false;  // Motion detected!
	}
	else {
		d = true;   // No significant motion
	}
	return d;
}
