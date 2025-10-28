// UMKC_Baja_Racing_Vehicle_Testing.cpp : This file contains the 'main' function. Program execution begins and ends there.
//

#include <iostream>

///////////////////////////
// CONSTANTS & SETTINGS  //
///////////////////////////

// --- Sampling / reporting rates (tweak for your hardware limits)
CONST ACCEL_SAMPLE_HZ = 500         // per-axis for all accelerometers
CONST GYRO_SAMPLE_HZ = 500
CONST GPS_SAMPLE_HZ = 10
CONST RPM_SAMPLE_HZ = 100         // compute RPM every 10 ms
CONST LORAWAN_REPORT_HZ = 10          // send 10 times per second (adjust for duty-cycle)

// --- Sensor buses / pins (examples)
CONST I2C_BUS_1 = ...
CONST I2C_BUS_2 = ...
CONST SPI_BUS_1 = ...
CONST UART_GPS = ...
CONST PIN_HALL_EFFECT = D2                 // interrupt-capable pin

// --- Hall-effect RPM parameters
CONST PULSES_PER_REV = 2                   // depends on sensor/target wheel
CONST RPM_AVG_WINDOW_MS = 100             // moving window for smoothing

// --- Filters (simple first-order IIR; tune alpha)
CONST ACCEL_ALPHA = 0.2
CONST GYRO_ALPHA = 0.2
CONST SPEED_ALPHA = 0.3
CONST MAX_PAYLOAD_BYTES = 51               // LoRaWAN DR dependent

// --- LoRaWAN settings
CONST LORAWAN_APP_EUI = "..."
CONST LORAWAN_DEV_EUI = "..."
CONST LORAWAN_APP_KEY = "..."
CONST LORAWAN_PORT = 10
CONST LORAWAN_RETX_MAX = 3
CONST LORAWAN_MIN_INTERVAL_MS = 1000 / LORAWAN_REPORT_HZ

// --- Time base
FUNCTION nowMs()->uint32                 // wraps Arduino millis()

///////////////////////////
// DATA STRUCTURES       //
///////////////////////////

// Triply define a 3-axis vector
STRUCT Vec3 {
    float x; float y; float z
}

// Raw sensor snapshots
STRUCT SuspensionAccelSnapshot{
  Vec3 accelFrontLeftUnsprungSus
  Vec3 accelFrontLeftSprungSus
  Vec3 accelFrontRightUnsprungSus
  Vec3 accelFrontRightSprungSus
  Vec3 accelRearLeftUnsprungSus
  Vec3 accelRearLeftSprungSus
  Vec3 accelRearRightUnsprungSus
  Vec3 accelRearRightSprungSus
}

STRUCT BodyIMUSnapshot{
  Vec3 accelCGUnderSeat
  Vec3 gyroUnderSeat
  Vec3 gyroLeftFrame
  Vec3 gyroRightFrame
}

// GPS snapshot (minimal)
STRUCT GPSSnapshot{
  bool  fixValid
  float latitudeDeg
  float longitudeDeg
  float speedMps        // from GPS if available
  float hdop
  uint32 gpsUnixTime
}

// Derived & fused
STRUCT Derived{
  float vehicleSpeedMps   // filtered GPS speed
  float engineRPM
}

// One frame ready to transmit
STRUCT TelemetryFrame{
  uint32 tMs
  SuspensionAccelSnapshot susAccels
  BodyIMUSnapshot bodyIMU
  GPSSnapshot gps
  Derived derived
  uint16 crc16
}

///////////////////////////
// GLOBAL STATE          //
///////////////////////////

GLOBAL volatile uint32 hallPulseCount = 0
GLOBAL ringbuffer<uint32> hallTimestampsMs   // for RPM averaging
GLOBAL SuspensionAccelSnapshot accelRaw, accelFilt
GLOBAL BodyIMUSnapshot imuRaw, imuFilt
GLOBAL GPSSnapshot gpsLast
GLOBAL Derived derivedLast
GLOBAL uint32 lastAccelSampleMs = 0
GLOBAL uint32 lastGyroSampleMs = 0
GLOBAL uint32 lastGPSSampleMs = 0
GLOBAL uint32 lastRPMSampleMs = 0
GLOBAL uint32 lastLoRaSendMs = 0
GLOBAL bool lorawanJoined = false
GLOBAL uint8 txBuf[MAX_PAYLOAD_BYTES]
GLOBAL int   txLen = 0

// Optional: calibration offsets/scales loaded from EEPROM
STRUCT Calib{ Vec3 offset; Vec3 scale }
GLOBAL map<string, Calib> accelCalib, gyroCalib

///////////////////////////
// INTERRUPTS            //
///////////////////////////

// Count hall pulses with timestamp
ISR onHallEffectPulse() :
    hallPulseCount += 1
    hallTimestampsMs.push(nowMs())

    ///////////////////////////
    // SETUP                 //
    ///////////////////////////

    FUNCTION setup() :
    initSerial(115200)
    initI2C(I2C_BUS_1); initI2C(I2C_BUS_2)
    initSPI(SPI_BUS_1)
    initGPS(UART_GPS, baud = 9600)
    initHallEffect(PIN_HALL_EFFECT, RISING, onHallEffectPulse)
    loadCalibrationFromEEPROM(accelCalib, gyroCalib)

    initAllAccelerometers()     // wire up each device; verify WHO_AM_I; set ODR/range
    initAllGyros()              // set ODR/range
    initGPSModule()             // set update rate to GPS_SAMPLE_HZ if supported
    zeroHallBuffers()

    lorawanJoined = lorawanInitAndJoin()
    if !lorawanJoined:
scheduleJoinRetryBackoff()

///////////////////////////
// MAIN LOOP             //
///////////////////////////

FUNCTION loop() :
    tNow = nowMs()

    // 1) Service GPS UART frequently
    serviceGPSParser()

    // 2) Accelerometers @ ACCEL_SAMPLE_HZ
    if tNow - lastAccelSampleMs >= (1000 / ACCEL_SAMPLE_HZ) :
        accelRaw = readAllSuspensionAccelerometers()
        accelRaw.accelCGUnderSeat = readAccelCGUnderSeat()  // part of body IMU
        accelFilt = filterSuspensionAccelerometers(accelRaw, accelFilt)
        lastAccelSampleMs = tNow

        // 3) Gyros @ GYRO_SAMPLE_HZ
        if tNow - lastGyroSampleMs >= (1000 / GYRO_SAMPLE_HZ) :
            imuRaw.gyroUnderSeat = readGyroUnderSeat()
            imuRaw.gyroLeftFrame = readGyroLeftFrame()
            imuRaw.gyroRightFrame = readGyroRightFrame()
            imuRaw.accelCGUnderSeat = accelFilt.accelCGUnderSeat  // keep aligned
            imuFilt = filterBodyIMU(imuRaw, imuFilt)
            lastGyroSampleMs = tNow

            // 4) GPS @ GPS_SAMPLE_HZ (consume latest parsed fix)
            if tNow - lastGPSSampleMs >= (1000 / GPS_SAMPLE_HZ) :
                gpsLast = snapshotGPS()
                derivedLast.vehicleSpeedMps = filterSpeed(selectGPSspeedMps(gpsLast), derivedLast.vehicleSpeedMps)
                lastGPSSampleMs = tNow

                // 5) RPM @ RPM_SAMPLE_HZ
                if tNow - lastRPMSampleMs >= (1000 / RPM_SAMPLE_HZ) :
                    derivedLast.engineRPM = computeEngineRPM(hallTimestampsMs, PULSES_PER_REV, RPM_AVG_WINDOW_MS)
                    lastRPMSampleMs = tNow

                    // 6) LoRaWAN send @ LORAWAN_REPORT_HZ (respect duty-cycle)
                    if tNow - lastLoRaSendMs >= LORAWAN_MIN_INTERVAL_MS :
                        frame = buildTelemetryFrame(tNow, accelFilt, imuFilt, gpsLast, derivedLast)
                        txLen = encodeTelemetryFrameCBORorBinary(frame, txBuf, MAX_PAYLOAD_BYTES)
                        if txLen > 0 and lorawanJoined:
ok = lorawanSend(txBuf, txLen, LORAWAN_PORT, confirmed = true, retries = LORAWAN_RETX_MAX)
if !ok :
    handleTxFailureAndBackoff()
else if !lorawanJoined :
    lorawanJoined = lorawanRetryJoinIfDue()
    lastLoRaSendMs = tNow

    ///////////////////////////
    // SENSOR INIT & READS   //
    ///////////////////////////

    // Initialize each accelerometer (addresses/buses omitted for brevity)
    FUNCTION initAllAccelerometers() :
    initAccel("accelFrontLeftUnsprungSus")
    initAccel("accelFrontLeftSprungSus")
    initAccel("accelFrontRightUnsprungSus")
    initAccel("accelFrontRightSprungSus")
    initAccel("accelRearLeftUnsprungSus")
    initAccel("accelRearLeftSprungSus")
    initAccel("accelRearRightUnsprungSus")
    initAccel("accelRearRightSprungSus")
    initAccel("accelCGUnderSeat")

    FUNCTION initAllGyros() :
    initGyro("gyroUnderSeat")
    initGyro("gyroLeftFrame")
    initGyro("gyroRightFrame")

    FUNCTION readAllSuspensionAccelerometers()->SuspensionAccelSnapshot :
    s = SuspensionAccelSnapshot()
    s.accelFrontLeftUnsprungSus = readAccel("accelFrontLeftUnsprungSus")
    s.accelFrontLeftSprungSus = readAccel("accelFrontLeftSprungSus")
    s.accelFrontRightUnsprungSus = readAccel("accelFrontRightUnsprungSus")
    s.accelFrontRightSprungSus = readAccel("accelFrontRightSprungSus")
    s.accelRearLeftUnsprungSus = readAccel("accelRearLeftUnsprungSus")
    s.accelRearLeftSprungSus = readAccel("accelRearLeftSprungSus")
    s.accelRearRightUnsprungSus = readAccel("accelRearRightUnsprungSus")
    s.accelRearRightSprungSus = readAccel("accelRearRightSprungSus")
    return s

    FUNCTION readAccelCGUnderSeat()->Vec3:
return readAccel("accelCGUnderSeat")

FUNCTION readGyroUnderSeat()->Vec3 : return readGyro("gyroUnderSeat")
FUNCTION readGyroLeftFrame()->Vec3 : return readGyro("gyroLeftFrame")
FUNCTION readGyroRightFrame()->Vec3 : return readGyro("gyroRightFrame")

///////////////////////////
// FILTERS & CALIBRATION //
///////////////////////////

FUNCTION applyCalib(vec, calib:Calib)->Vec3:
return Vec3(
    (vec.x - calib.offset.x) * calib.scale.x,
    (vec.y - calib.offset.y) * calib.scale.y,
    (vec.z - calib.offset.z) * calib.scale.z
)

FUNCTION iirFilter(prev:Vec3, cur : Vec3, alpha : float)->Vec3:
return Vec3(
    prev.x + alpha * (cur.x - prev.x),
    prev.y + alpha * (cur.y - prev.y),
    prev.z + alpha * (cur.z - prev.z)
)

FUNCTION filterSuspensionAccelerometers(raw:SuspensionAccelSnapshot, prev : SuspensionAccelSnapshot)->SuspensionAccelSnapshot:
f = SuspensionAccelSnapshot()
FOR each fieldName in raw :
r = applyCalib(raw[fieldName], accelCalib[fieldName])
p = prev[fieldName]
f[fieldName] = iirFilter(p, r, ACCEL_ALPHA)
return f

FUNCTION filterBodyIMU(raw:BodyIMUSnapshot, prev : BodyIMUSnapshot)->BodyIMUSnapshot:
f = BodyIMUSnapshot()
// accel CG (already in accel module)
f.accelCGUnderSeat = iirFilter(prev.accelCGUnderSeat, applyCalib(raw.accelCGUnderSeat, accelCalib["accelCGUnderSeat"]), ACCEL_ALPHA)
// gyros
f.gyroUnderSeat = iirFilter(prev.gyroUnderSeat, applyCalib(raw.gyroUnderSeat, gyroCalib["gyroUnderSeat"]), GYRO_ALPHA)
f.gyroLeftFrame = iirFilter(prev.gyroLeftFrame, applyCalib(raw.gyroLeftFrame, gyroCalib["gyroLeftFrame"]), GYRO_ALPHA)
f.gyroRightFrame = iirFilter(prev.gyroRightFrame, applyCalib(raw.gyroRightFrame, gyroCalib["gyroRightFrame"]), GYRO_ALPHA)
return f

FUNCTION filterSpeed(speedMps:float, prevFiltered : float) -> float:
return prevFiltered + SPEED_ALPHA * (speedMps - prevFiltered)

///////////////////////////
// GPS HANDLING          //
///////////////////////////

FUNCTION initGPSModule() :
    // configure update rate, sentence set; request time-of-week if available

    FUNCTION serviceGPSParser() :
    // read UART_GPS bytes; feed NMEA parser; update internal parser state

    FUNCTION snapshotGPS()->GPSSnapshot :
    // return last fully parsed fix; if no new fix, return previous with fixValid=false if aged out

    FUNCTION selectGPSspeedMps(g : GPSSnapshot) -> float :
    if g.fixValid and g.speedMps > 0: return g.speedMps
    else return 0.0

        ///////////////////////////
        // HALL EFFECT / RPM     //
        ///////////////////////////

        FUNCTION zeroHallBuffers() :
        hallPulseCount = 0
        hallTimestampsMs.clear()

        FUNCTION computeEngineRPM(timestampsMsBuffer, pulsesPerRev, windowMs) -> float :
        // Remove timestamps older than now-window
        tNow = nowMs()
        while timestampsMsBuffer.notEmpty() and (tNow - timestampsMsBuffer.front()) > windowMs:
timestampsMsBuffer.popFront()
pulsesInWindow = timestampsMsBuffer.size()
if pulsesInWindow < 2 : return 0.0
    // Approximate frequency from count over window
    freqHz = pulsesInWindow / (windowMs / 1000.0)
    rpm = (freqHz / pulsesPerRev) * 60.0
    return rpm

    ///////////////////////////
    // FRAME BUILD & ENCODE  //
    ///////////////////////////

    FUNCTION buildTelemetryFrame(tMs, accels:SuspensionAccelSnapshot, imu : BodyIMUSnapshot, gps : GPSSnapshot, der : Derived)->TelemetryFrame:
frame = TelemetryFrame()
frame.tMs = tMs
frame.susAccels = accels
frame.bodyIMU = imu
frame.gps = gps
frame.derived = der
frame.crc16 = computeCRC16Over(frame without crc16)
return frame

FUNCTION encodeTelemetryFrameCBORorBinary(frame, outBuf, maxLen) -> int:
// Choose a compact binary schema: fixed-point int16 for accel/gyro (e.g., mg, mdps), int24 lat/lon delta, etc.
// Pack fields in a deterministic order; include version byte
// Return number of bytes written or 0 if overflow
// Example layout (illustrative):
// [ver][tMs(24)][flags][8*accels*xyz(i16)] [accelCG xyz(i16)] [3 gyros xyz(i16)] [lat(i32e7)][lon(i32e7)][spd(dm/s,i16)][hdop(i8)]
// [rpm(u16)] [crc16]
// Make sure <= maxLen; else drop least-critical fields (e.g., per-wheel sprung) or downsample

///////////////////////////
// LORAWAN               //
///////////////////////////

FUNCTION lorawanInitAndJoin() -> bool:
lorawanInitStack()
lorawanConfigureKeys(DEV_EUI = LORAWAN_DEV_EUI, APP_EUI = LORAWAN_APP_EUI, APP_KEY = LORAWAN_APP_KEY)
ok = lorawanJoinOTAA(timeoutMs = 15000)
return ok

FUNCTION lorawanRetryJoinIfDue() -> bool:
// exponential backoff scheduling handled internally; return true if joined now

FUNCTION lorawanSend(buf, len, port, confirmed, retries) -> bool :
    // enqueue frame; block or poll for completion
    // if confirmed, handle up to 'retries' on NACK/no-ACK
    // return success/failure

    FUNCTION handleTxFailureAndBackoff() :
    // optionally lower report rate or mark not joined and trigger rejoin

  ///////////////////////////
  // UTILITIES             //
  ///////////////////////////

    FUNCTION computeCRC16Over(obj)->uint16:
// iterate bytes of serialized obj, compute CRC-16-CCITT

FUNCTION loadCalibrationFromEEPROM(accelCalib, gyroCalib) :
    // if missing, use identity (offset=0, scale=1)

    FUNCTION scheduleJoinRetryBackoff() :
    // set timers/flags for retry in loop()



