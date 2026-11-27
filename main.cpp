/*
 * ============================================================================
 *  CIC-211: Object-Oriented Programming Using C++
 *  Option 1: Autonomous Landslide & Flash-Flood Early Warning Grid (ALF-EWG)
 *  Standard: ISO C++17
 * ============================================================================
 */

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <exception>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <sstream>
#include <string>
#include <vector>

namespace DisasterCore {

// Forward declarations across sub-namespaces
namespace Alerts {
enum class AlertLevel { NORMAL = 0, WATCH = 1, WARNING = 2, CRITICAL = 3 };
}

namespace Sensors {
class TelemetryAuditor;
class SensorStation;
}  // namespace Sensors

// ============================================================================
//  UNIT IV: Custom Exception Classes (derived from std::exception)
// ============================================================================
namespace Alerts {

class SensorFailureException : public std::exception {
private:
    std::string message_;

public:
    explicit SensorFailureException(const std::string& msg)
        : message_("SensorFailureException: " + msg) {}

    const char* what() const noexcept override {
        return message_.c_str();
    }
};

class TelemetryChecksumMismatch : public std::exception {
private:
    std::string message_;

public:
    explicit TelemetryChecksumMismatch(const std::string& msg)
        : message_("TelemetryChecksumMismatch: " + msg) {}

    const char* what() const noexcept override {
        return message_.c_str();
    }
};

class ThresholdOverflowException : public std::exception {
private:
    std::string message_;

public:
    explicit ThresholdOverflowException(const std::string& msg)
        : message_("ThresholdOverflowException: " + msg) {}

    const char* what() const noexcept override {
        return message_.c_str();
    }
};

inline std::string alertLevelToString(AlertLevel level) {
    switch (level) {
        case AlertLevel::NORMAL:
            return "NORMAL";
        case AlertLevel::WATCH:
            return "WATCH";
        case AlertLevel::WARNING:
            return "WARNING";
        case AlertLevel::CRITICAL:
            return "CRITICAL";
    }
    return "UNKNOWN";
}

inline int alertLevelToInt(AlertLevel level) {
    return static_cast<int>(level);
}

inline AlertLevel intToAlertLevel(int value) {
    if (value <= 0) return AlertLevel::NORMAL;
    if (value == 1) return AlertLevel::WATCH;
    if (value == 2) return AlertLevel::WARNING;
    return AlertLevel::CRITICAL;
}

inline std::string getCurrentTimestamp() {
    std::time_t now = std::time(nullptr);
    std::tm localTm{};
#if defined(_WIN32)
    localtime_s(&localTm, &now);
#else
    localtime_r(&now, &localTm);
#endif
    char buffer[32];
    std::strftime(buffer, sizeof(buffer), "%Y-%m-%d %H:%M:%S", &localTm);
    return std::string(buffer);
}

inline void copyFixedString(char* dest, std::size_t destSize, const std::string& src) {
    if (destSize == 0) return;
    std::size_t copyLen = std::min(src.size(), destSize - 1);
    if (copyLen > 0) {
        std::memcpy(dest, src.data(), copyLen);
    }
    dest[copyLen] = '\0';
}

}  // namespace Alerts

// ============================================================================
//  UNIT I: Core Foundations, Inline Math Utilities, Overloading & References
// ============================================================================
namespace Sensors {

struct GeoCoordinate {
    double latitudeDeg = 30.0;
    double longitudeDeg = 79.0;
    double elevationM = 1500.0;
};

struct TelemetryReading {
    double rainfallMmHr = 0.0;       // Rainfall intensity (mm/hr)
    double soilSaturationPct = 0.0;  // Volumetric soil saturation (%)
    double vibrationHz = 0.0;        // Geophone seismic frequency (Hz)
    double acousticTiltDeg = 0.0;    // Slope tiltmeter shift (degrees)
    double riverLevelM = 0.0;        // River sonar gauge height (m)
    long long sequenceId = 0;        // Reading sequence number
};

struct SoilVibrationInput {
    double soilSaturationPct = 0.0;
    double vibrationHz = 0.0;
};

// Inline mathematical utility functions for real-time risk calculations
inline double clampMetric(double value, double low, double high) {
    if (value < low) return low;
    if (value > high) return high;
    return value;
}

inline double degToRad(double degrees) {
    constexpr double kPi = 3.14159265358979323846;
    return degrees * (kPi / 180.0);
}

inline double calculateSaturationRatio(double moisturePct, double criticalMoisturePct = 85.0) {
    if (criticalMoisturePct <= 0.0) return 0.0;
    return clampMetric((moisturePct / criticalMoisturePct) * 100.0, 0.0, 100.0);
}

inline double exponentialFloodSurge(double currentLevelM, double dangerLevelM) {
    if (dangerLevelM <= 0.0) return 0.0;
    double ratio = clampMetric(currentLevelM / dangerLevelM, 0.0, 1.5);
    // Non-linear rise as river approaches and crosses danger level
    double raw = 100.0 * (std::exp(1.6 * ratio) - 1.0) / (std::exp(1.6) - 1.0);
    return clampMetric(raw, 0.0, 100.0);
}

inline unsigned int computePacketChecksum(const TelemetryReading& reading, const std::string& stationId) {
    unsigned int sum = 2166136261u;
    for (unsigned char ch : stationId) {
        sum ^= ch;
        sum *= 16777619u;
    }
    auto mixInt = [&sum](long long v) {
        unsigned long long uv = static_cast<unsigned long long>(v);
        sum ^= static_cast<unsigned int>(uv & 0xFFFFFFFFu);
        sum *= 16777619u;
    };
    mixInt(static_cast<long long>(std::llround(reading.rainfallMmHr * 100.0)));
    mixInt(static_cast<long long>(std::llround(reading.soilSaturationPct * 100.0)));
    mixInt(static_cast<long long>(std::llround(reading.vibrationHz * 100.0)));
    mixInt(static_cast<long long>(std::llround(reading.acousticTiltDeg * 100.0)));
    mixInt(static_cast<long long>(std::llround(reading.riverLevelM * 100.0)));
    mixInt(reading.sequenceId);
    return sum;
}

// Overloaded computeHazardIndex() #1: Rainfall rate + slope angle
inline double computeHazardIndex(double rainfallMmHr, double slopeAngleDeg) {
    double rainScore = clampMetric((rainfallMmHr / 120.0) * 100.0, 0.0, 100.0);
    double slopeSin = std::sin(degToRad(clampMetric(slopeAngleDeg, 0.0, 89.0)));
    double slopeScore = clampMetric(slopeSin * 115.0, 0.0, 100.0);
    return clampMetric(0.60 * rainScore + 0.40 * slopeScore, 0.0, 100.0);
}

// Overloaded computeHazardIndex() #2: Soil saturation + vibration frequency
inline double computeHazardIndex(const SoilVibrationInput& soilVib) {
    double satScore = calculateSaturationRatio(soilVib.soilSaturationPct, 90.0);
    double vibScore = clampMetric((soilVib.vibrationHz / 80.0) * 100.0, 0.0, 100.0);
    return clampMetric(0.55 * satScore + 0.45 * vibScore, 0.0, 100.0);
}

// Overloaded computeHazardIndex() #3: Composite telemetry + slope + river danger threshold
inline double computeHazardIndex(const TelemetryReading& reading,
                                 double slopeAngleDeg,
                                 double riverDangerLevelM) {
    // Physical sensor bounds validation using custom overflow exception
    if (reading.rainfallMmHr > 500.0 || reading.soilSaturationPct > 100.0 ||
        reading.vibrationHz > 500.0 || reading.acousticTiltDeg > 90.0 ||
        reading.riverLevelM > 60.0) {
        throw Alerts::ThresholdOverflowException(
            "Telemetry reading exceeds physical sensor calibration limits.");
    }

    double rainSlopeRisk = computeHazardIndex(reading.rainfallMmHr, slopeAngleDeg);
    double soilVibRisk = computeHazardIndex(
        SoilVibrationInput{reading.soilSaturationPct, reading.vibrationHz});
    double tiltRisk = clampMetric((reading.acousticTiltDeg / 12.0) * 100.0, 0.0, 100.0);
    double landslideRisk = clampMetric(
        0.40 * rainSlopeRisk + 0.40 * soilVibRisk + 0.20 * tiltRisk, 0.0, 100.0);

    double riverRisk = exponentialFloodSurge(reading.riverLevelM, riverDangerLevelM);
    double rainFloodContribution = clampMetric((reading.rainfallMmHr / 120.0) * 100.0, 0.0, 100.0);
    double flashFloodRisk = clampMetric(0.75 * riverRisk + 0.25 * rainFloodContribution, 0.0, 100.0);

    double peakRisk = std::max(landslideRisk, flashFloodRisk);
    double meanRisk = 0.5 * (landslideRisk + flashFloodRisk);
    return clampMetric(0.65 * peakRisk + 0.35 * meanRisk, 0.0, 100.0);
}

// Overloaded computeHazardIndex() #4: Standard telemetry reading with nominal terrain defaults
inline double computeHazardIndex(const TelemetryReading& reading) {
    return computeHazardIndex(reading, 30.0, 8.0);
}

inline Alerts::AlertLevel classifyHazard(double hazardIndex) {
    if (hazardIndex >= 75.0) return Alerts::AlertLevel::CRITICAL;
    if (hazardIndex >= 55.0) return Alerts::AlertLevel::WARNING;
    if (hazardIndex >= 35.0) return Alerts::AlertLevel::WATCH;
    return Alerts::AlertLevel::NORMAL;
}

// Call by reference: high-frequency telemetry update in-place
inline void updateTelemetryByRef(TelemetryReading& target,
                                 const TelemetryReading& incoming,
                                 int& updateCount) {
    target.rainfallMmHr = incoming.rainfallMmHr;
    target.soilSaturationPct = incoming.soilSaturationPct;
    target.vibrationHz = incoming.vibrationHz;
    target.acousticTiltDeg = incoming.acousticTiltDeg;
    target.riverLevelM = incoming.riverLevelM;
    ++updateCount;
    target.sequenceId = updateCount;
}

// Call by reference: geocoordinate datum/elevation calibration transform
inline void transformGeoCoordinates(GeoCoordinate& coord,
                                      double deltaLatDeg,
                                      double deltaLonDeg,
                                      double deltaElevM) {
    coord.latitudeDeg = clampMetric(coord.latitudeDeg + deltaLatDeg, -90.0, 90.0);
    coord.longitudeDeg = clampMetric(coord.longitudeDeg + deltaLonDeg, -180.0, 180.0);
    coord.elevationM += deltaElevM;
}

// Return by reference: exponentially weighted telemetry state accumulation
inline TelemetryReading& accumulateTelemetryState(TelemetryReading& accumulator,
                                                  const TelemetryReading& incoming,
                                                  double alpha = 0.7) {
    double a = clampMetric(alpha, 0.0, 1.0);
    double b = 1.0 - a;
    accumulator.rainfallMmHr = a * incoming.rainfallMmHr + b * accumulator.rainfallMmHr;
    accumulator.soilSaturationPct = a * incoming.soilSaturationPct + b * accumulator.soilSaturationPct;
    accumulator.vibrationHz = a * incoming.vibrationHz + b * accumulator.vibrationHz;
    accumulator.acousticTiltDeg = a * incoming.acousticTiltDeg + b * accumulator.acousticTiltDeg;
    accumulator.riverLevelM = a * incoming.riverLevelM + b * accumulator.riverLevelM;
    accumulator.sequenceId = incoming.sequenceId;
    return accumulator;
}

// ============================================================================
//  UNIT II: Dynamic Memory (TelemetryBuffer), Encapsulation, Static & Operators
// ============================================================================
class TelemetryBuffer {
private:
    TelemetryReading* samples_;
    std::size_t capacity_;
    std::size_t count_;

    void resize(std::size_t newCapacity) {
        TelemetryReading* newBlock = new TelemetryReading[newCapacity];
        for (std::size_t i = 0; i < count_; ++i) {
            newBlock[i] = samples_[i];
        }
        delete[] samples_;
        samples_ = newBlock;
        capacity_ = newCapacity;
    }

public:
    // Dynamic constructor
    explicit TelemetryBuffer(std::size_t initialCapacity = 8)
        : samples_(nullptr),
          capacity_(initialCapacity > 0 ? initialCapacity : 4),
          count_(0) {
        samples_ = new TelemetryReading[capacity_];
    }

    // Deep copy constructor
    TelemetryBuffer(const TelemetryBuffer& other)
        : samples_(new TelemetryReading[other.capacity_]),
          capacity_(other.capacity_),
          count_(other.count_) {
        for (std::size_t i = 0; i < count_; ++i) {
            samples_[i] = other.samples_[i];
        }
    }

    // Copy assignment operator (deep copy with self-assignment check)
    TelemetryBuffer& operator=(const TelemetryBuffer& other) {
        if (this == &other) {
            return *this;
        }
        TelemetryReading* newBlock = new TelemetryReading[other.capacity_];
        for (std::size_t i = 0; i < other.count_; ++i) {
            newBlock[i] = other.samples_[i];
        }
        delete[] samples_;
        samples_ = newBlock;
        capacity_ = other.capacity_;
        count_ = other.count_;
        return *this;
    }

    // Explicit destructor
    ~TelemetryBuffer() {
        delete[] samples_;
        samples_ = nullptr;
        capacity_ = 0;
        count_ = 0;
    }

    void pushReading(const TelemetryReading& reading) {
        if (count_ >= capacity_) {
            resize(capacity_ * 2);
        }
        samples_[count_++] = reading;
    }

    void clear() {
        count_ = 0;
    }

    std::size_t size() const { return count_; }
    std::size_t capacity() const { return capacity_; }
    bool empty() const { return count_ == 0; }

    const TelemetryReading& at(std::size_t index) const {
        if (index >= count_) {
            throw Alerts::SensorFailureException("TelemetryBuffer index out of bounds.");
        }
        return samples_[index];
    }

    TelemetryReading& latestMutable() {
        if (count_ == 0) {
            throw Alerts::SensorFailureException("TelemetryBuffer is empty.");
        }
        return samples_[count_ - 1];
    }

    const TelemetryReading& latest() const {
        if (count_ == 0) {
            throw Alerts::SensorFailureException("TelemetryBuffer is empty.");
        }
        return samples_[count_ - 1];
    }

    double averageHazard() const {
        if (count_ == 0) return 0.0;
        double sum = 0.0;
        for (std::size_t i = 0; i < count_; ++i) {
            sum += computeHazardIndex(samples_[i]);
        }
        return sum / static_cast<double>(count_);
    }
};

}  // namespace Sensors

namespace Alerts {

// ============================================================================
//  UNIT II: EarlyWarningSiren (Encapsulation & Static Global Alert Tracking)
// ============================================================================
class EarlyWarningSiren {
private:
    std::string sirenId_;
    std::string regionName_;
    bool active_;
    AlertLevel currentLevel_;
    int decibelRating_;
    std::string lastTriggerTime_;

    static AlertLevel globalAlertLevel_;
    static int activeSirenCount_;

public:
    EarlyWarningSiren()
        : sirenId_("SIREN-00"),
          regionName_("Unassigned"),
          active_(false),
          currentLevel_(AlertLevel::NORMAL),
          decibelRating_(115),
          lastTriggerTime_("Never") {}

    EarlyWarningSiren(const std::string& sirenId,
                      const std::string& regionName,
                      int decibelRating = 125)
        : sirenId_(sirenId),
          regionName_(regionName),
          active_(false),
          currentLevel_(AlertLevel::NORMAL),
          decibelRating_(decibelRating),
          lastTriggerTime_("Never") {}

    void activate(AlertLevel level) {
        if (!active_) {
            active_ = true;
            ++activeSirenCount_;
        }
        currentLevel_ = level;
        lastTriggerTime_ = getCurrentTimestamp();
        if (alertLevelToInt(level) > alertLevelToInt(globalAlertLevel_)) {
            globalAlertLevel_ = level;
        }
    }

    void deactivate() {
        if (active_) {
            active_ = false;
            if (activeSirenCount_ > 0) {
                --activeSirenCount_;
            }
        }
        currentLevel_ = AlertLevel::NORMAL;
    }

    const std::string& getSirenId() const { return sirenId_; }
    const std::string& getRegionName() const { return regionName_; }
    bool isActive() const { return active_; }
    AlertLevel getLevel() const { return currentLevel_; }
    int getDecibelRating() const { return decibelRating_; }
    const std::string& getLastTriggerTime() const { return lastTriggerTime_; }

    static AlertLevel getGlobalAlertLevel() { return globalAlertLevel_; }
    static int getActiveSirenCount() { return activeSirenCount_; }

    static void setGlobalAlertLevel(AlertLevel level) {
        globalAlertLevel_ = level;
    }

    static void recalculateGlobalAlertLevel(const std::map<std::string, EarlyWarningSiren>& sirens) {
        AlertLevel highest = AlertLevel::NORMAL;
        int activeCount = 0;
        for (const auto& entry : sirens) {
            if (entry.second.isActive()) {
                ++activeCount;
                if (alertLevelToInt(entry.second.getLevel()) > alertLevelToInt(highest)) {
                    highest = entry.second.getLevel();
                }
            }
        }
        activeSirenCount_ = activeCount;
        globalAlertLevel_ = highest;
    }
};

AlertLevel EarlyWarningSiren::globalAlertLevel_ = AlertLevel::NORMAL;
int EarlyWarningSiren::activeSirenCount_ = 0;

}  // namespace Alerts

namespace Sensors {

class RegionalZone;

// ============================================================================
//  UNIT II: SensorStation (Encapsulation, Static Count, Friend, Operators)
// ============================================================================
class SensorStation {
private:
    std::string stationId_;
    std::string locationName_;
    std::string regionName_;
    GeoCoordinate coordinates_;
    double slopeAngleDeg_;
    double riverDangerLevelM_;
    double hazardIndex_;
    Alerts::AlertLevel alertLevel_;
    bool active_;
    int telemetryUpdateCount_;
    TelemetryReading smoothedState_;
    TelemetryBuffer buffer_;

    // Private raw hardware metrics (NO public getters — inspected only by friend TelemetryAuditor)
    double rawAdcVoltage_;
    double sensorDriftOffset_;
    unsigned int internalChecksum_;
    int hardwareFaultCount_;

    static int activeStationCount_;

    void refreshHardwareMetrics() {
        if (buffer_.empty()) {
            internalChecksum_ = 0u;
            rawAdcVoltage_ = 3.30;
            return;
        }
        const TelemetryReading& latest = buffer_.latest();
        internalChecksum_ = computePacketChecksum(latest, stationId_);
        // Realistic transducer voltage mapping (0.5V to 4.9V) + slight thermal drift
        rawAdcVoltage_ = clampMetric(1.25 + (hazardIndex_ / 100.0) * 3.45, 0.5, 4.95);
        sensorDriftOffset_ = 0.015 * (static_cast<double>(telemetryUpdateCount_ % 7));
    }

public:
    // Default constructor (inactive until registered/populated)
    SensorStation()
        : stationId_("UNSET"),
          locationName_("Unknown"),
          regionName_("Unassigned"),
          coordinates_{30.0, 79.0, 1500.0},
          slopeAngleDeg_(25.0),
          riverDangerLevelM_(8.0),
          hazardIndex_(0.0),
          alertLevel_(Alerts::AlertLevel::NORMAL),
          active_(false),
          telemetryUpdateCount_(0),
          smoothedState_{},
          buffer_(8),
          rawAdcVoltage_(3.30),
          sensorDriftOffset_(0.0),
          internalChecksum_(0u),
          hardwareFaultCount_(0) {}

    // Parameterized constructor
    SensorStation(const std::string& stationId,
                  const std::string& locationName,
                  const std::string& regionName,
                  const GeoCoordinate& coordinates,
                  double slopeAngleDeg,
                  double riverDangerLevelM,
                  bool active = true)
        : stationId_(stationId),
          locationName_(locationName),
          regionName_(regionName),
          coordinates_(coordinates),
          slopeAngleDeg_(clampMetric(slopeAngleDeg, 0.0, 89.0)),
          riverDangerLevelM_(riverDangerLevelM > 0.5 ? riverDangerLevelM : 8.0),
          hazardIndex_(0.0),
          alertLevel_(Alerts::AlertLevel::NORMAL),
          active_(active),
          telemetryUpdateCount_(0),
          smoothedState_{},
          buffer_(8),
          rawAdcVoltage_(3.30),
          sensorDriftOffset_(0.02),
          internalChecksum_(0u),
          hardwareFaultCount_(0) {
        if (active_) {
            ++activeStationCount_;
        }
    }

    // Copy constructor (maintains accurate static activeStationCount_)
    SensorStation(const SensorStation& other)
        : stationId_(other.stationId_),
          locationName_(other.locationName_),
          regionName_(other.regionName_),
          coordinates_(other.coordinates_),
          slopeAngleDeg_(other.slopeAngleDeg_),
          riverDangerLevelM_(other.riverDangerLevelM_),
          hazardIndex_(other.hazardIndex_),
          alertLevel_(other.alertLevel_),
          active_(other.active_),
          telemetryUpdateCount_(other.telemetryUpdateCount_),
          smoothedState_(other.smoothedState_),
          buffer_(other.buffer_),
          rawAdcVoltage_(other.rawAdcVoltage_),
          sensorDriftOffset_(other.sensorDriftOffset_),
          internalChecksum_(other.internalChecksum_),
          hardwareFaultCount_(other.hardwareFaultCount_) {
        if (active_) {
            ++activeStationCount_;
        }
    }

    // Move constructor (transfers active ownership cleanly without double-counting)
    SensorStation(SensorStation&& other) noexcept
        : stationId_(std::move(other.stationId_)),
          locationName_(std::move(other.locationName_)),
          regionName_(std::move(other.regionName_)),
          coordinates_(other.coordinates_),
          slopeAngleDeg_(other.slopeAngleDeg_),
          riverDangerLevelM_(other.riverDangerLevelM_),
          hazardIndex_(other.hazardIndex_),
          alertLevel_(other.alertLevel_),
          active_(other.active_),
          telemetryUpdateCount_(other.telemetryUpdateCount_),
          smoothedState_(other.smoothedState_),
          buffer_(std::move(other.buffer_)),
          rawAdcVoltage_(other.rawAdcVoltage_),
          sensorDriftOffset_(other.sensorDriftOffset_),
          internalChecksum_(other.internalChecksum_),
          hardwareFaultCount_(other.hardwareFaultCount_) {
        other.active_ = false;
    }

    // Copy assignment
    SensorStation& operator=(const SensorStation& other) {
        if (this == &other) {
            return *this;
        }
        bool wasActive = active_;
        stationId_ = other.stationId_;
        locationName_ = other.locationName_;
        regionName_ = other.regionName_;
        coordinates_ = other.coordinates_;
        slopeAngleDeg_ = other.slopeAngleDeg_;
        riverDangerLevelM_ = other.riverDangerLevelM_;
        hazardIndex_ = other.hazardIndex_;
        alertLevel_ = other.alertLevel_;
        active_ = other.active_;
        telemetryUpdateCount_ = other.telemetryUpdateCount_;
        smoothedState_ = other.smoothedState_;
        buffer_ = other.buffer_;
        rawAdcVoltage_ = other.rawAdcVoltage_;
        sensorDriftOffset_ = other.sensorDriftOffset_;
        internalChecksum_ = other.internalChecksum_;
        hardwareFaultCount_ = other.hardwareFaultCount_;

        if (!wasActive && active_) {
            ++activeStationCount_;
        } else if (wasActive && !active_) {
            --activeStationCount_;
        }
        return *this;
    }

    // Move assignment
    SensorStation& operator=(SensorStation&& other) noexcept {
        if (this == &other) {
            return *this;
        }
        if (active_) {
            --activeStationCount_;
        }
        stationId_ = std::move(other.stationId_);
        locationName_ = std::move(other.locationName_);
        regionName_ = std::move(other.regionName_);
        coordinates_ = other.coordinates_;
        slopeAngleDeg_ = other.slopeAngleDeg_;
        riverDangerLevelM_ = other.riverDangerLevelM_;
        hazardIndex_ = other.hazardIndex_;
        alertLevel_ = other.alertLevel_;
        active_ = other.active_;
        telemetryUpdateCount_ = other.telemetryUpdateCount_;
        smoothedState_ = other.smoothedState_;
        buffer_ = std::move(other.buffer_);
        rawAdcVoltage_ = other.rawAdcVoltage_;
        sensorDriftOffset_ = other.sensorDriftOffset_;
        internalChecksum_ = other.internalChecksum_;
        hardwareFaultCount_ = other.hardwareFaultCount_;
        other.active_ = false;
        return *this;
    }

    ~SensorStation() {
        if (active_ && activeStationCount_ > 0) {
            --activeStationCount_;
        }
    }

    // Telemetry ingestion using call-by-reference and return-by-reference
    void recordTelemetry(const TelemetryReading& rawInput) {
        if (!active_) {
            ++hardwareFaultCount_;
            throw Alerts::SensorFailureException(
                "Cannot record telemetry on offline station " + stationId_);
        }
        if (rawInput.rainfallMmHr < 0.0 || rawInput.soilSaturationPct < 0.0 ||
            rawInput.vibrationHz < 0.0 || rawInput.acousticTiltDeg < 0.0 ||
            rawInput.riverLevelM < 0.0) {
            ++hardwareFaultCount_;
            throw Alerts::SensorFailureException(
                "Negative physical sensor reading detected at " + stationId_);
        }

        TelemetryReading stamped{};
        updateTelemetryByRef(stamped, rawInput, telemetryUpdateCount_);
        buffer_.pushReading(stamped);

        if (buffer_.size() == 1) {
            smoothedState_ = stamped;
        } else {
            accumulateTelemetryState(smoothedState_, stamped, 0.75);
        }

        hazardIndex_ = computeHazardIndex(stamped, slopeAngleDeg_, riverDangerLevelM_);
        alertLevel_ = classifyHazard(hazardIndex_);
        refreshHardwareMetrics();
    }

    // Recompute hazard using current latest reading
    double recalculateHazard() {
        if (buffer_.empty()) {
            hazardIndex_ = 0.0;
            alertLevel_ = Alerts::AlertLevel::NORMAL;
            return hazardIndex_;
        }
        hazardIndex_ = computeHazardIndex(buffer_.latest(), slopeAngleDeg_, riverDangerLevelM_);
        alertLevel_ = classifyHazard(hazardIndex_);
        refreshHardwareMetrics();
        return hazardIndex_;
    }

    void setActive(bool active) {
        if (active == active_) return;
        active_ = active;
        if (active_) {
            ++activeStationCount_;
        } else if (activeStationCount_ > 0) {
            --activeStationCount_;
        }
    }

    void injectSimulatedFault() { ++hardwareFaultCount_; }
    void clearFaults() { hardwareFaultCount_ = 0; }

    // Return-by-reference accessors (demonstrates Unit I return-by-reference & Unit II const correctness)
    GeoCoordinate& accessCoordinates() { return coordinates_; }
    const GeoCoordinate& accessCoordinates() const { return coordinates_; }
    TelemetryReading& accessSmoothedState() { return smoothedState_; }
    const TelemetryReading& accessSmoothedState() const { return smoothedState_; }

    // Const getters for public telemetry state
    const std::string& getStationId() const { return stationId_; }
    const std::string& getLocationName() const { return locationName_; }
    const std::string& getRegionName() const { return regionName_; }
    double getSlopeAngleDeg() const { return slopeAngleDeg_; }
    double getRiverDangerLevelM() const { return riverDangerLevelM_; }
    double getHazardIndex() const { return hazardIndex_; }
    Alerts::AlertLevel getAlertLevel() const { return alertLevel_; }
    bool isActive() const { return active_; }
    int getTelemetryUpdateCount() const { return telemetryUpdateCount_; }
    const TelemetryBuffer& getBuffer() const { return buffer_; }

    TelemetryReading getLatestReadingOrZero() const {
        if (buffer_.empty()) return TelemetryReading{};
        return buffer_.latest();
    }

    static int getActiveStationCount() { return activeStationCount_; }

    // Operator > : Compare hazard values to prioritize higher-risk stations
    bool operator>(const SensorStation& other) const {
        if (std::fabs(hazardIndex_ - other.hazardIndex_) > 1e-6) {
            return hazardIndex_ > other.hazardIndex_;
        }
        return Alerts::alertLevelToInt(alertLevel_) > Alerts::alertLevelToInt(other.alertLevel_);
    }

    // Friend class allowed to inspect private hardware metrics
    friend class TelemetryAuditor;

    // Stream insertion & extraction operators (display / serialize & deserialize)
    friend std::ostream& operator<<(std::ostream& os, const SensorStation& st);
    friend std::istream& operator>>(std::istream& is, SensorStation& st);
};

int SensorStation::activeStationCount_ = 0;

// Operator << : Display / serialize SensorStation state
inline std::ostream& operator<<(std::ostream& os, const SensorStation& st) {
    TelemetryReading r = st.getLatestReadingOrZero();
    os << "[" << st.stationId_ << "] " << st.locationName_
       << " (" << st.regionName_ << ")"
       << " | Lat:" << std::fixed << std::setprecision(3) << st.coordinates_.latitudeDeg
       << " Lon:" << st.coordinates_.longitudeDeg
       << " Elev:" << std::setprecision(1) << st.coordinates_.elevationM << "m"
       << " | Slope:" << st.slopeAngleDeg_ << "deg"
       << " | Rain:" << r.rainfallMmHr << "mm/h"
       << " Soil:" << r.soilSaturationPct << "%"
       << " Vib:" << r.vibrationHz << "Hz"
       << " Tilt:" << r.acousticTiltDeg << "deg"
       << " River:" << r.riverLevelM << "/" << st.riverDangerLevelM_ << "m"
       << " | Hazard:" << std::setprecision(2) << st.hazardIndex_
       << " [" << Alerts::alertLevelToString(st.alertLevel_) << "]"
       << (st.active_ ? " (ONLINE)" : " (OFFLINE)");
    return os;
}

// Operator >> : Read / deserialize a station record from an input stream
// Format (whitespace-separated tokens for clean stream extraction):
// stationId locationName regionName lat lon elev slopeDeg riverDangerM
inline std::istream& operator>>(std::istream& is, SensorStation& st) {
    std::string id, loc, reg;
    double lat = 0.0, lon = 0.0, elev = 0.0, slope = 0.0, danger = 8.0;
    if (is >> id >> loc >> reg >> lat >> lon >> elev >> slope >> danger) {
        st.stationId_ = id;
        st.locationName_ = loc;
        st.regionName_ = reg;
        st.coordinates_ = GeoCoordinate{
            clampMetric(lat, -90.0, 90.0),
            clampMetric(lon, -180.0, 180.0),
            elev};
        st.slopeAngleDeg_ = clampMetric(slope, 0.0, 89.0);
        st.riverDangerLevelM_ = (danger > 0.5) ? danger : 8.0;
        st.setActive(true);
    }
    return is;
}

// ============================================================================
//  UNIT II: RegionalZone + Operator + (Aggregating Sensor Clusters)
// ============================================================================
class RegionalZone {
private:
    std::string zoneName_;
    std::vector<SensorStation> stations_;

public:
    explicit RegionalZone(const std::string& zoneName = "Combined-Zone")
        : zoneName_(zoneName) {}

    void addStation(const SensorStation& st) {
        for (const auto& existing : stations_) {
            if (existing.getStationId() == st.getStationId()) {
                return;
            }
        }
        stations_.push_back(st);
    }

    const std::string& getZoneName() const { return zoneName_; }
    const std::vector<SensorStation>& getStations() const { return stations_; }
    std::size_t size() const { return stations_.size(); }

    double getMaxHazard() const {
        double maxH = 0.0;
        for (const auto& st : stations_) {
            maxH = std::max(maxH, st.getHazardIndex());
        }
        return maxH;
    }

    double getAverageHazard() const {
        if (stations_.empty()) return 0.0;
        double sum = 0.0;
        for (const auto& st : stations_) {
            sum += st.getHazardIndex();
        }
        return sum / static_cast<double>(stations_.size());
    }
};

// Overloaded + operators for aggregating sensor stations into regional zone vectors
inline RegionalZone operator+(const SensorStation& lhs, const SensorStation& rhs) {
    RegionalZone zone(lhs.getRegionName() + "+" + rhs.getRegionName());
    zone.addStation(lhs);
    zone.addStation(rhs);
    return zone;
}

inline RegionalZone operator+(const RegionalZone& zone, const SensorStation& station) {
    RegionalZone result(zone.getZoneName());
    for (const auto& st : zone.getStations()) {
        result.addStation(st);
    }
    result.addStation(station);
    return result;
}

inline RegionalZone operator+(const RegionalZone& lhs, const RegionalZone& rhs) {
    RegionalZone result(lhs.getZoneName() + " & " + rhs.getZoneName());
    for (const auto& st : lhs.getStations()) {
        result.addStation(st);
    }
    for (const auto& st : rhs.getStations()) {
        result.addStation(st);
    }
    return result;
}

// ============================================================================
//  UNIT I: Friend Class TelemetryAuditor
// ============================================================================
class TelemetryAuditor {
public:
    struct AuditSummary {
        std::string stationId;
        double rawAdcVoltage = 0.0;
        double driftOffset = 0.0;
        unsigned int storedChecksum = 0u;
        unsigned int recomputedChecksum = 0u;
        bool checksumValid = true;
        int hardwareFaults = 0;
        std::size_t bufferDepth = 0;
        std::size_t bufferCapacity = 0;
    };

    AuditSummary inspectStation(const SensorStation& st) const {
        AuditSummary summary;
        summary.stationId = st.stationId_;
        summary.rawAdcVoltage = st.rawAdcVoltage_;
        summary.driftOffset = st.sensorDriftOffset_;
        summary.storedChecksum = st.internalChecksum_;
        summary.hardwareFaults = st.hardwareFaultCount_;
        summary.bufferDepth = st.buffer_.size();
        summary.bufferCapacity = st.buffer_.capacity();

        if (!st.buffer_.empty()) {
            summary.recomputedChecksum =
                computePacketChecksum(st.buffer_.latest(), st.stationId_);
            summary.checksumValid =
                (summary.storedChecksum == summary.recomputedChecksum);
        } else {
            summary.recomputedChecksum = 0u;
            summary.checksumValid = (summary.storedChecksum == 0u);
        }
        return summary;
    }

    void printAuditReport(const std::vector<SensorStation>& stations, std::ostream& os) const {
        os << "\n==================== TELEMETRY AUDITOR REPORT ====================\n";
        os << std::left << std::setw(10) << "Station"
           << std::setw(12) << "ADC (V)"
           << std::setw(11) << "Drift"
           << std::setw(14) << "Checksum"
           << std::setw(10) << "Status"
           << std::setw(9) << "Faults"
           << "Buffer (Used/Cap)\n";
        os << std::string(78, '-') << "\n";

        for (const auto& st : stations) {
            AuditSummary s = inspectStation(st);
            std::ostringstream hexStream;
            hexStream << "0x" << std::hex << std::uppercase << s.storedChecksum;

            os << std::left << std::setw(10) << s.stationId
               << std::fixed << std::setprecision(2)
               << std::setw(12) << s.rawAdcVoltage
               << std::setprecision(3) << std::setw(11) << s.driftOffset
               << std::setw(14) << hexStream.str()
               << std::setw(10) << (s.checksumValid ? "OK" : "MISMATCH")
               << std::setw(9) << s.hardwareFaults
               << s.bufferDepth << "/" << s.bufferCapacity << "\n";
        }
        os << "==================================================================\n";
    }
};

// ============================================================================
//  UNIT III: Containership, Abstract Base Class, Diamond Inheritance & Polymorphism
// ============================================================================
class PowerSubsystem {
private:
    double batteryPercent_;
    double solarInputWatts_;
    bool lowPowerMode_;

public:
    PowerSubsystem(double batteryPercent = 92.0, double solarInputWatts = 18.5)
        : batteryPercent_(clampMetric(batteryPercent, 0.0, 100.0)),
          solarInputWatts_(solarInputWatts >= 0.0 ? solarInputWatts : 0.0),
          lowPowerMode_(batteryPercent_ < 25.0) {}

    void consumePower(double watts) {
        double drain = clampMetric(watts * 0.25, 0.0, 20.0);
        batteryPercent_ = clampMetric(batteryPercent_ - drain, 0.0, 100.0);
        lowPowerMode_ = (batteryPercent_ < 25.0);
    }

    void rechargeSolar(double watts) {
        solarInputWatts_ = watts >= 0.0 ? watts : 0.0;
        batteryPercent_ = clampMetric(batteryPercent_ + solarInputWatts_ * 0.15, 0.0, 100.0);
        lowPowerMode_ = (batteryPercent_ < 25.0);
    }

    double getBatteryPercent() const { return batteryPercent_; }
    double getSolarInputWatts() const { return solarInputWatts_; }
    bool isLowPowerMode() const { return lowPowerMode_; }
};

// Abstract Base Class
class BaseSensorNode {
protected:
    std::string nodeId_;
    std::string linkedStationId_;
    PowerSubsystem powerSubsystem_;  // Containership (composition)

public:
    BaseSensorNode(const std::string& nodeId,
                   const std::string& linkedStationId,
                   double batteryPct = 95.0,
                   double solarWatts = 20.0)
        : nodeId_(nodeId),
          linkedStationId_(linkedStationId),
          powerSubsystem_(batteryPct, solarWatts) {}

    virtual ~BaseSensorNode() = default;

    // Pure virtual functions
    virtual TelemetryReading readTelemetry() = 0;
    virtual Alerts::AlertLevel evaluateThreshold() const = 0;
    virtual std::string getNodeType() const = 0;

    const std::string& getNodeId() const { return nodeId_; }
    const std::string& getLinkedStationId() const { return linkedStationId_; }
    const PowerSubsystem& getPowerSubsystem() const { return powerSubsystem_; }
    PowerSubsystem& accessPowerSubsystem() { return powerSubsystem_; }
};

// Diamond Inheritance Root
class DisasterTelemetryDevice : public BaseSensorNode {
protected:
    std::string firmwareVersion_;
    TelemetryReading lastSample_;

public:
    DisasterTelemetryDevice(const std::string& nodeId,
                            const std::string& linkedStationId,
                            const std::string& firmwareVersion = "ALF-FW-2.4",
                            double batteryPct = 94.0,
                            double solarWatts = 22.0)
        : BaseSensorNode(nodeId, linkedStationId, batteryPct, solarWatts),
          firmwareVersion_(firmwareVersion),
          lastSample_{} {}

    virtual ~DisasterTelemetryDevice() override = default;

    const std::string& getFirmwareVersion() const { return firmwareVersion_; }
    const TelemetryReading& getLastSample() const { return lastSample_; }

    void seedLastSample(const TelemetryReading& sample) { lastSample_ = sample; }

    virtual std::string diagnosticsSummary() const {
        std::ostringstream oss;
        oss << nodeId_ << " (FW:" << firmwareVersion_
            << ", Bat:" << std::fixed << std::setprecision(1)
            << powerSubsystem_.getBatteryPercent() << "%)";
        return oss.str();
    }
};

// Intermediate Class 1 (Virtual Inheritance)
class SolarPoweredNode : virtual public DisasterTelemetryDevice {
protected:
    double panelPeakWatts_;
    double mpptEfficiency_;

public:
    SolarPoweredNode(const std::string& nodeId,
                     const std::string& linkedStationId,
                     double panelPeakWatts = 30.0,
                     double mpptEfficiency = 0.92)
        : DisasterTelemetryDevice(nodeId, linkedStationId),
          panelPeakWatts_(panelPeakWatts),
          mpptEfficiency_(mpptEfficiency) {}

    virtual ~SolarPoweredNode() override = default;

    void harvestSolarEnergy(double irradianceFactor) {
        double harvested = panelPeakWatts_ * mpptEfficiency_ * clampMetric(irradianceFactor, 0.0, 1.0);
        powerSubsystem_.rechargeSolar(harvested);
    }

    double getPanelPeakWatts() const { return panelPeakWatts_; }
};

// Intermediate Class 2 (Virtual Inheritance)
class WirelessLoRaTransceiver : virtual public DisasterTelemetryDevice {
protected:
    double frequencyMHz_;
    int rssiDbm_;

public:
    WirelessLoRaTransceiver(const std::string& nodeId,
                            const std::string& linkedStationId,
                            double frequencyMHz = 865.0,
                            int rssiDbm = -78)
        : DisasterTelemetryDevice(nodeId, linkedStationId),
          frequencyMHz_(frequencyMHz),
          rssiDbm_(rssiDbm) {}

    virtual ~WirelessLoRaTransceiver() override = default;

    bool transmitBurst() {
        powerSubsystem_.consumePower(4.5);
        return rssiDbm_ > -120;
    }

    double getFrequencyMHz() const { return frequencyMHz_; }
    int getRssiDbm() const { return rssiDbm_; }
};

// Diamond Leaf Class: Inherits cleanly via virtual inheritance without ambiguity
class AutonomousHybridProbe : public SolarPoweredNode, public WirelessLoRaTransceiver {
private:
    double slopeCalibrationDeg_;
    double riverDangerM_;

public:
    AutonomousHybridProbe(const std::string& nodeId,
                          const std::string& linkedStationId,
                          const TelemetryReading& initialSample,
                          double slopeCalibrationDeg,
                          double riverDangerM,
                          double panelPeakWatts = 35.0,
                          double frequencyMHz = 865.2)
        : DisasterTelemetryDevice(nodeId, linkedStationId, "HYBRID-3.1", 95.0, 24.0),
          SolarPoweredNode(nodeId, linkedStationId, panelPeakWatts, 0.94),
          WirelessLoRaTransceiver(nodeId, linkedStationId, frequencyMHz, -74),
          slopeCalibrationDeg_(slopeCalibrationDeg),
          riverDangerM_(riverDangerM) {
        lastSample_ = initialSample;
    }

    TelemetryReading readTelemetry() override {
        harvestSolarEnergy(0.75);
        transmitBurst();
        // Simulate subtle live environmental progression on sweep
        lastSample_.sequenceId += 1;
        lastSample_.rainfallMmHr = clampMetric(lastSample_.rainfallMmHr + 1.5, 0.0, 400.0);
        lastSample_.soilSaturationPct = clampMetric(lastSample_.soilSaturationPct + 0.6, 0.0, 100.0);
        return lastSample_;
    }

    Alerts::AlertLevel evaluateThreshold() const override {
        double h = computeHazardIndex(lastSample_, slopeCalibrationDeg_, riverDangerM_);
        return classifyHazard(h);
    }

    std::string getNodeType() const override {
        return "AutonomousHybridProbe (Solar+LoRa)";
    }
};

// Additional concrete polymorphic node type for heterogeneous sweep
class RiverSonarGaugeNode : public DisasterTelemetryDevice {
private:
    double dangerLevelM_;

public:
    RiverSonarGaugeNode(const std::string& nodeId,
                        const std::string& linkedStationId,
                        const TelemetryReading& initialSample,
                        double dangerLevelM)
        : DisasterTelemetryDevice(nodeId, linkedStationId, "SONAR-1.8", 88.0, 15.0),
          dangerLevelM_(dangerLevelM > 0.5 ? dangerLevelM : 8.0) {
        lastSample_ = initialSample;
    }

    TelemetryReading readTelemetry() override {
        powerSubsystem_.consumePower(2.0);
        lastSample_.sequenceId += 1;
        lastSample_.riverLevelM = clampMetric(lastSample_.riverLevelM + 0.15, 0.0, 50.0);
        return lastSample_;
    }

    Alerts::AlertLevel evaluateThreshold() const override {
        double floodScore = exponentialFloodSurge(lastSample_.riverLevelM, dangerLevelM_);
        return classifyHazard(floodScore);
    }

    std::string getNodeType() const override {
        return "RiverSonarGaugeNode";
    }
};

}  // namespace Sensors

// ============================================================================
//  UNIT IV: Incident Records, Alert Dispatch, Functor, Manipulator & Binary I/O
// ============================================================================
namespace Alerts {

struct IncidentRecord {
    std::string timestamp;
    std::string stationId;
    std::string regionName;
    AlertLevel severity = AlertLevel::NORMAL;
    double hazardIndex = 0.0;
    std::string description;
};

struct AlertDispatchRecord {
    std::string timestamp;
    std::string sirenId;
    std::string stationId;
    std::string regionName;
    AlertLevel level = AlertLevel::NORMAL;
    double hazardIndex = 0.0;
    std::string status;  // "ACTIVE" or "CLEARED"
};

// Custom Functor for priority-based evacuation routing
struct EvacuationPriorityFunctor {
    bool operator()(const Sensors::SensorStation& a, const Sensors::SensorStation& b) const {
        // Offline stations cannot drive active emergency routing ahead of active critical stations
        if (a.isActive() != b.isActive()) {
            return a.isActive();
        }
        int levelA = alertLevelToInt(a.getAlertLevel());
        int levelB = alertLevelToInt(b.getAlertLevel());
        if (levelA != levelB) {
            return levelA > levelB;
        }
        // Higher hazard index first
        if (std::fabs(a.getHazardIndex() - b.getHazardIndex()) > 1e-6) {
            return a.getHazardIndex() > b.getHazardIndex();
        }
        // Tie-breaker: steeper terrain slope poses faster landslide onset
        return a.getSlopeAngleDeg() > b.getSlopeAngleDeg();
    }
};

// Custom Stream Manipulators for neatly formatted tabular alert dispatch reports
inline std::ostream& alertTableDivider(std::ostream& os) {
    os << "+---------------------+------------+------------+----------------+-----------+----------+----------+\n";
    return os;
}

inline std::ostream& alertTableHeader(std::ostream& os) {
    os << "\n" << alertTableDivider
       << "| " << std::left << std::setw(19) << "Timestamp"
       << " | " << std::setw(10) << "Siren ID"
       << " | " << std::setw(10) << "Station"
       << " | " << std::setw(14) << "Region"
       << " | " << std::setw(9) << "Level"
       << " | " << std::setw(8) << "Hazard"
       << " | " << std::setw(8) << "Status" << " |\n"
       << alertTableDivider;
    return os;
}

// Fixed-size POD structures for safe binary persistence + seekg()/seekp() transactions
struct BinaryFileHeader {
    char magic[8];
    int version;
    int transactionStatus;  // 0 = CLEAN, 1 = IN_PROGRESS
    std::uint32_t stationCount;
    std::uint32_t incidentCount;
    std::uint32_t alertCount;
    std::uint32_t headerChecksum;
};

struct BinaryStationRecord {
    char stationId[16];
    char locationName[48];
    char regionName[32];
    double latitudeDeg;
    double longitudeDeg;
    double elevationM;
    double slopeAngleDeg;
    double riverDangerLevelM;
    double hazardIndex;
    int alertLevel;
    int active;
    int telemetryUpdateCount;
    Sensors::TelemetryReading latestReading;
    std::uint32_t recordChecksum;
};

struct BinaryIncidentRecord {
    char timestamp[24];
    char stationId[16];
    char regionName[32];
    int severity;
    double hazardIndex;
    char description[128];
};

struct BinaryAlertRecord {
    char timestamp[24];
    char sirenId[16];
    char stationId[16];
    char regionName[32];
    int level;
    double hazardIndex;
    char status[16];
};

inline std::uint32_t computeStationBinaryChecksum(const BinaryStationRecord& rec) {
    const unsigned char* bytes = reinterpret_cast<const unsigned char*>(&rec);
    std::size_t len = offsetof(BinaryStationRecord, recordChecksum);
    std::uint32_t hash = 2166136261u;
    for (std::size_t i = 0; i < len; ++i) {
        hash ^= bytes[i];
        hash *= 16777619u;
    }
    return hash;
}

inline std::uint32_t computeHeaderChecksum(const BinaryFileHeader& hdr) {
    const unsigned char* bytes = reinterpret_cast<const unsigned char*>(&hdr);
    std::size_t len = offsetof(BinaryFileHeader, headerChecksum);
    std::uint32_t hash = 2166136261u;
    for (std::size_t i = 0; i < len; ++i) {
        hash ^= bytes[i];
        hash *= 16777619u;
    }
    return hash;
}

}  // namespace Alerts
}  // namespace DisasterCore

// ============================================================================
//  System Controller: EarlyWarningGrid
// ============================================================================
class EarlyWarningGrid {
private:
    std::vector<DisasterCore::Sensors::SensorStation> stations_;
    std::map<std::string, DisasterCore::Alerts::EarlyWarningSiren> sirens_;
    std::vector<DisasterCore::Sensors::BaseSensorNode*> sensorNodes_;
    std::vector<DisasterCore::Alerts::IncidentRecord> incidentHistory_;
    std::vector<DisasterCore::Alerts::AlertDispatchRecord> alertRecords_;
    std::string defaultDataFile_ = "alf_ewg_state.bin";

    void clearPolymorphicNodes() {
        for (DisasterCore::Sensors::BaseSensorNode* node : sensorNodes_) {
            delete node;
        }
        sensorNodes_.clear();
    }

    int findStationIndexById(const std::string& stationId) const {
        for (std::size_t i = 0; i < stations_.size(); ++i) {
            if (stations_[i].getStationId() == stationId) {
                return static_cast<int>(i);
            }
        }
        return -1;
    }

    void ensureRegionSiren(const std::string& regionName) {
        if (sirens_.find(regionName) == sirens_.end()) {
            std::ostringstream id;
            id << "SIREN-" << std::setw(2) << std::setfill('0') << (sirens_.size() + 1);
            sirens_[regionName] = DisasterCore::Alerts::EarlyWarningSiren(id.str(), regionName, 128);
        }
    }

    void rebuildPolymorphicNodesFromStations() {
        clearPolymorphicNodes();
        for (std::size_t i = 0; i < stations_.size(); ++i) {
            const auto& st = stations_[i];
            auto reading = st.getLatestReadingOrZero();
            if (i % 2 == 0) {
                sensorNodes_.push_back(new DisasterCore::Sensors::AutonomousHybridProbe(
                    "NODE-" + st.getStationId(),
                    st.getStationId(),
                    reading,
                    st.getSlopeAngleDeg(),
                    st.getRiverDangerLevelM()));
            } else {
                sensorNodes_.push_back(new DisasterCore::Sensors::RiverSonarGaugeNode(
                    "SONAR-" + st.getStationId(),
                    st.getStationId(),
                    reading,
                    st.getRiverDangerLevelM()));
            }
        }
    }

    void logIncident(const std::string& stationId,
                     const std::string& regionName,
                     DisasterCore::Alerts::AlertLevel severity,
                     double hazardIndex,
                     const std::string& description) {
        DisasterCore::Alerts::IncidentRecord rec;
        rec.timestamp = DisasterCore::Alerts::getCurrentTimestamp();
        rec.stationId = stationId;
        rec.regionName = regionName;
        rec.severity = severity;
        rec.hazardIndex = hazardIndex;
        rec.description = description;
        incidentHistory_.push_back(rec);
    }

    void dispatchAlertForStation(const DisasterCore::Sensors::SensorStation& st,
                                 DisasterCore::Alerts::AlertLevel level) {
        ensureRegionSiren(st.getRegionName());
        auto& siren = sirens_[st.getRegionName()];
        siren.activate(level);

        DisasterCore::Alerts::AlertDispatchRecord dispatch;
        dispatch.timestamp = DisasterCore::Alerts::getCurrentTimestamp();
        dispatch.sirenId = siren.getSirenId();
        dispatch.stationId = st.getStationId();
        dispatch.regionName = st.getRegionName();
        dispatch.level = level;
        dispatch.hazardIndex = st.getHazardIndex();
        dispatch.status = "ACTIVE";
        alertRecords_.push_back(dispatch);
    }

public:
    EarlyWarningGrid() = default;

    // Non-copyable controller owning polymorphic node pointers
    EarlyWarningGrid(const EarlyWarningGrid&) = delete;
    EarlyWarningGrid& operator=(const EarlyWarningGrid&) = delete;

    ~EarlyWarningGrid() {
        clearPolymorphicNodes();
    }

    std::size_t getStationCount() const { return stations_.size(); }

    void registerStation(const DisasterCore::Sensors::SensorStation& station) {
        if (findStationIndexById(station.getStationId()) >= 0) {
            throw DisasterCore::Alerts::SensorFailureException(
                "Duplicate station ID: " + station.getStationId());
        }
        stations_.push_back(station);
        ensureRegionSiren(station.getRegionName());
        rebuildPolymorphicNodesFromStations();
    }

    void viewAllStations() const {
        if (stations_.empty()) {
            std::cout << "\nNo sensor stations registered yet. Use Option 1 or Option 14.\n";
            return;
        }
        std::cout << "\n================ REGISTERED SENSOR STATIONS ("
                  << DisasterCore::Sensors::SensorStation::getActiveStationCount()
                  << " active) ================\n";
        std::cout << "Global Emergency Alert Level: "
                  << DisasterCore::Alerts::alertLevelToString(
                         DisasterCore::Alerts::EarlyWarningSiren::getGlobalAlertLevel())
                  << " | Active Sirens: "
                  << DisasterCore::Alerts::EarlyWarningSiren::getActiveSirenCount() << "\n\n";

        std::for_each(stations_.begin(), stations_.end(),
                      [](const DisasterCore::Sensors::SensorStation& st) {
                          std::cout << "  " << st << "\n";
                      });
    }

    bool updateStationTelemetry(const std::string& stationId,
                                const DisasterCore::Sensors::TelemetryReading& reading) {
        int idx = findStationIndexById(stationId);
        if (idx < 0) return false;
        stations_[static_cast<std::size_t>(idx)].recordTelemetry(reading);
        rebuildPolymorphicNodesFromStations();
        return true;
    }

    void calibrateStationCoordinates(const std::string& stationId,
                                     double dLat,
                                     double dLon,
                                     double dElev) {
        int idx = findStationIndexById(stationId);
        if (idx < 0) {
            throw DisasterCore::Alerts::SensorFailureException("Station not found: " + stationId);
        }
        DisasterCore::Sensors::transformGeoCoordinates(
            stations_[static_cast<std::size_t>(idx)].accessCoordinates(),
            dLat, dLon, dElev);
    }

    void evaluateAllThresholds(std::ostream& os) {
        if (stations_.empty()) {
            os << "\nNo stations available for threshold evaluation.\n";
            return;
        }

        os << "\n---------------- THRESHOLD EVALUATION SUMMARY ----------------\n";
        for (const auto& st : stations_) {
            double h = st.getHazardIndex();
            auto lvl = st.getAlertLevel();
            os << "  " << std::left << std::setw(6) << st.getStationId()
               << " (" << std::setw(22) << st.getLocationName() << ") "
               << "Hazard=" << std::fixed << std::setprecision(2) << std::setw(6) << h
               << " -> " << DisasterCore::Alerts::alertLevelToString(lvl);

            if (lvl == DisasterCore::Alerts::AlertLevel::CRITICAL) {
                dispatchAlertForStation(st, lvl);
                logIncident(st.getStationId(), st.getRegionName(), lvl, h,
                            "Critical threshold breached; regional siren activated.");
                os << " [SIREN TRIGGERED & LOGGED]";
            } else if (lvl == DisasterCore::Alerts::AlertLevel::WARNING) {
                logIncident(st.getStationId(), st.getRegionName(), lvl, h,
                            "Warning threshold exceeded; elevated monitoring engaged.");
                os << " [WARNING LOGGED]";
            }
            os << "\n";
        }
        DisasterCore::Alerts::EarlyWarningSiren::recalculateGlobalAlertLevel(sirens_);
    }

    void setRegionSirenState(const std::string& regionName,
                             bool activate,
                             DisasterCore::Alerts::AlertLevel level) {
        auto it = sirens_.find(regionName);
        if (it == sirens_.end()) {
            throw DisasterCore::Alerts::SensorFailureException("Unknown region: " + regionName);
        }
        if (activate) {
            it->second.activate(level);
            DisasterCore::Alerts::AlertDispatchRecord dispatch;
            dispatch.timestamp = DisasterCore::Alerts::getCurrentTimestamp();
            dispatch.sirenId = it->second.getSirenId();
            dispatch.stationId = "MANUAL";
            dispatch.regionName = regionName;
            dispatch.level = level;
            dispatch.hazardIndex = 0.0;
            dispatch.status = "ACTIVE";
            alertRecords_.push_back(dispatch);
            logIncident("MANUAL", regionName, level, 0.0,
                        "Regional siren manually activated by operator.");
        } else {
            it->second.deactivate();
            for (auto& rec : alertRecords_) {
                if (rec.regionName == regionName && rec.status == "ACTIVE") {
                    rec.status = "CLEARED";
                }
            }
            logIncident("MANUAL", regionName, DisasterCore::Alerts::AlertLevel::NORMAL, 0.0,
                        "Regional siren deactivated by operator.");
        }
        DisasterCore::Alerts::EarlyWarningSiren::recalculateGlobalAlertLevel(sirens_);
    }

    std::vector<std::string> getRegionNames() const {
        std::vector<std::string> names;
        for (const auto& kv : sirens_) {
            names.push_back(kv.first);
        }
        return names;
    }

    void viewActiveAlertsAndEvacuationPlan(std::ostream& os) const {
        os << "\n================ REGIONAL SIREN STATUS ================\n";
        os << "Global Alert Level: "
           << DisasterCore::Alerts::alertLevelToString(
                  DisasterCore::Alerts::EarlyWarningSiren::getGlobalAlertLevel())
           << " | Active Sirens: "
           << DisasterCore::Alerts::EarlyWarningSiren::getActiveSirenCount() << "\n\n";

        if (sirens_.empty()) {
            os << "  No regional sirens configured.\n";
        } else {
            for (const auto& entry : sirens_) {
                const auto& s = entry.second;
                os << "  " << std::left << std::setw(10) << s.getSirenId()
                   << " Region: " << std::setw(18) << s.getRegionName()
                   << " State: " << std::setw(10) << (s.isActive() ? "ACTIVE" : "STANDBY")
                   << " Level: " << std::setw(10)
                   << DisasterCore::Alerts::alertLevelToString(s.getLevel())
                   << " Last Trigger: " << s.getLastTriggerTime() << "\n";
            }
        }

        // Custom Stream Manipulator used for tabular Alert Dispatch Report
        os << DisasterCore::Alerts::alertTableHeader;
        if (alertRecords_.empty()) {
            os << "| No alert dispatch records logged yet.                                                               |\n";
        } else {
            for (const auto& rec : alertRecords_) {
                os << "| " << std::left << std::setw(19) << rec.timestamp.substr(0, 19)
                   << " | " << std::setw(10) << rec.sirenId
                   << " | " << std::setw(10) << rec.stationId
                   << " | " << std::setw(14) << rec.regionName.substr(0, 14)
                   << " | " << std::setw(9) << DisasterCore::Alerts::alertLevelToString(rec.level)
                   << " | " << std::right << std::fixed << std::setprecision(2)
                   << std::setw(8) << rec.hazardIndex
                   << " | " << std::left << std::setw(8) << rec.status << " |\n";
            }
        }
        os << DisasterCore::Alerts::alertTableDivider;

        // Priority-based evacuation routing using custom functor + std::sort
        if (!stations_.empty()) {
            std::vector<DisasterCore::Sensors::SensorStation> routing = stations_;
            std::sort(routing.begin(), routing.end(),
                      DisasterCore::Alerts::EvacuationPriorityFunctor());

            os << "\n-------- EVACUATION ROUTING PRIORITY (Functor-Sorted) --------\n";
            int rank = 1;
            for (const auto& st : routing) {
                os << "  Priority #" << rank++ << ": " << st.getStationId()
                   << " (" << st.getLocationName() << ", " << st.getRegionName() << ")"
                   << " | Alert=" << DisasterCore::Alerts::alertLevelToString(st.getAlertLevel())
                   << " | Hazard=" << std::fixed << std::setprecision(2) << st.getHazardIndex() << "\n";
            }
        }
    }

    void sortStationsByHazardPriority(std::ostream& os) {
        if (stations_.empty()) {
            os << "\nNo stations to sort.\n";
            return;
        }
        // Uses overloaded SensorStation::operator>
        std::sort(stations_.begin(), stations_.end(),
                  std::greater<DisasterCore::Sensors::SensorStation>());

        os << "\nStations sorted by Hazard Priority (highest first using operator>):\n";
        for (std::size_t i = 0; i < stations_.size(); ++i) {
            os << "  #" << (i + 1) << " " << stations_[i] << "\n";
        }

        // Demonstrate overloaded operator+ aggregating clusters into RegionalZone
        if (stations_.size() >= 2) {
            DisasterCore::Sensors::RegionalZone topCluster = stations_[0] + stations_[1];
            if (stations_.size() >= 3) {
                topCluster = topCluster + stations_[2];
            }
            os << "\nAggregated High-Risk Cluster via operator+ [" << topCluster.getZoneName() << "]: "
               << topCluster.size() << " stations | Peak Hazard="
               << std::fixed << std::setprecision(2) << topCluster.getMaxHazard()
               << " | Mean Hazard=" << topCluster.getAverageHazard() << "\n";
        }
    }

    void performPolymorphicSweep(std::ostream& os) {
        if (sensorNodes_.empty()) {
            os << "\nNo sensor nodes active for sweep.\n";
            return;
        }
        os << "\n========== POLYMORPHIC SENSOR NETWORK SWEEP ==========\n";
        std::for_each(sensorNodes_.begin(), sensorNodes_.end(),
                      [&os, this](DisasterCore::Sensors::BaseSensorNode* node) {
                          auto reading = node->readTelemetry();
                          auto level = node->evaluateThreshold();
                          const auto& pwr = node->getPowerSubsystem();

                          os << "  [" << node->getNodeId() << "] Type: " << node->getNodeType()
                             << "\n     Linked Station: " << node->getLinkedStationId()
                             << " | Seq#" << reading.sequenceId
                             << " | Rain=" << std::fixed << std::setprecision(1) << reading.rainfallMmHr << "mm/h"
                             << " | River=" << reading.riverLevelM << "m"
                             << " | Battery=" << pwr.getBatteryPercent() << "%"
                             << " | Threshold=" << DisasterCore::Alerts::alertLevelToString(level) << "\n";

                          int idx = findStationIndexById(node->getLinkedStationId());
                          if (idx >= 0) {
                              stations_[static_cast<std::size_t>(idx)].recordTelemetry(reading);
                          }
                      });
        os << "======================================================\n";
    }

    void generateAuditReport(std::ostream& os) const {
        if (stations_.empty()) {
            os << "\nNo stations registered to audit.\n";
            return;
        }
        DisasterCore::Sensors::TelemetryAuditor auditor;
        auditor.printAuditReport(stations_, os);
    }

    void viewIncidentHistory(std::ostream& os) const {
        os << "\n================ INCIDENT HISTORY (" << incidentHistory_.size()
           << " records) ================\n";
        if (incidentHistory_.empty()) {
            os << "  No incidents recorded.\n";
            return;
        }
        for (std::size_t i = 0; i < incidentHistory_.size(); ++i) {
            const auto& rec = incidentHistory_[i];
            os << "  [" << (i + 1) << "] " << rec.timestamp
               << " | " << rec.stationId << " (" << rec.regionName << ")"
               << " | " << DisasterCore::Alerts::alertLevelToString(rec.severity)
               << " (" << std::fixed << std::setprecision(2) << rec.hazardIndex << ")"
               << " - " << rec.description << "\n";
        }
    }

    // Binary persistence using std::fstream
    void saveToBinaryFile(const std::string& filename) const {
        std::fstream file(filename, std::ios::binary | std::ios::out | std::ios::trunc);
        if (!file.is_open()) {
            throw DisasterCore::Alerts::SensorFailureException(
                "Unable to open binary file for writing: " + filename);
        }

        DisasterCore::Alerts::BinaryFileHeader hdr{};
        std::memcpy(hdr.magic, "ALFEWG17", 8);
        hdr.version = 1;
        hdr.transactionStatus = 0;
        hdr.stationCount = static_cast<std::uint32_t>(stations_.size());
        hdr.incidentCount = static_cast<std::uint32_t>(incidentHistory_.size());
        hdr.alertCount = static_cast<std::uint32_t>(alertRecords_.size());
        hdr.headerChecksum = DisasterCore::Alerts::computeHeaderChecksum(hdr);

        file.write(reinterpret_cast<const char*>(&hdr), sizeof(hdr));

        for (const auto& st : stations_) {
            DisasterCore::Alerts::BinaryStationRecord rec{};
            DisasterCore::Alerts::copyFixedString(rec.stationId, sizeof(rec.stationId), st.getStationId());
            DisasterCore::Alerts::copyFixedString(rec.locationName, sizeof(rec.locationName), st.getLocationName());
            DisasterCore::Alerts::copyFixedString(rec.regionName, sizeof(rec.regionName), st.getRegionName());
            const auto& c = st.accessCoordinates();
            rec.latitudeDeg = c.latitudeDeg;
            rec.longitudeDeg = c.longitudeDeg;
            rec.elevationM = c.elevationM;
            rec.slopeAngleDeg = st.getSlopeAngleDeg();
            rec.riverDangerLevelM = st.getRiverDangerLevelM();
            rec.hazardIndex = st.getHazardIndex();
            rec.alertLevel = DisasterCore::Alerts::alertLevelToInt(st.getAlertLevel());
            rec.active = st.isActive() ? 1 : 0;
            rec.telemetryUpdateCount = st.getTelemetryUpdateCount();
            rec.latestReading = st.getLatestReadingOrZero();
            rec.recordChecksum = DisasterCore::Alerts::computeStationBinaryChecksum(rec);
            file.write(reinterpret_cast<const char*>(&rec), sizeof(rec));
        }

        for (const auto& inc : incidentHistory_) {
            DisasterCore::Alerts::BinaryIncidentRecord rec{};
            DisasterCore::Alerts::copyFixedString(rec.timestamp, sizeof(rec.timestamp), inc.timestamp);
            DisasterCore::Alerts::copyFixedString(rec.stationId, sizeof(rec.stationId), inc.stationId);
            DisasterCore::Alerts::copyFixedString(rec.regionName, sizeof(rec.regionName), inc.regionName);
            rec.severity = DisasterCore::Alerts::alertLevelToInt(inc.severity);
            rec.hazardIndex = inc.hazardIndex;
            DisasterCore::Alerts::copyFixedString(rec.description, sizeof(rec.description), inc.description);
            file.write(reinterpret_cast<const char*>(&rec), sizeof(rec));
        }

        for (const auto& al : alertRecords_) {
            DisasterCore::Alerts::BinaryAlertRecord rec{};
            DisasterCore::Alerts::copyFixedString(rec.timestamp, sizeof(rec.timestamp), al.timestamp);
            DisasterCore::Alerts::copyFixedString(rec.sirenId, sizeof(rec.sirenId), al.sirenId);
            DisasterCore::Alerts::copyFixedString(rec.stationId, sizeof(rec.stationId), al.stationId);
            DisasterCore::Alerts::copyFixedString(rec.regionName, sizeof(rec.regionName), al.regionName);
            rec.level = DisasterCore::Alerts::alertLevelToInt(al.level);
            rec.hazardIndex = al.hazardIndex;
            DisasterCore::Alerts::copyFixedString(rec.status, sizeof(rec.status), al.status);
            file.write(reinterpret_cast<const char*>(&rec), sizeof(rec));
        }

        if (!file.good()) {
            throw DisasterCore::Alerts::SensorFailureException("Binary file write failed.");
        }
        file.close();
    }

    // Transactional in-place record update or rollback using seekg() and seekp()
    bool transactionalUpdateStationRecord(const std::string& filename,
                                          std::size_t stationIndex,
                                          const DisasterCore::Sensors::SensorStation& updatedStation,
                                          bool simulateChecksumCorruption = false) {
        std::fstream file(filename, std::ios::binary | std::ios::in | std::ios::out);
        if (!file.is_open()) {
            throw DisasterCore::Alerts::SensorFailureException(
                "Binary state file not found for transactional update: " + filename);
        }

        DisasterCore::Alerts::BinaryFileHeader hdr{};
        file.seekg(0, std::ios::beg);
        file.read(reinterpret_cast<char*>(&hdr), sizeof(hdr));
        if (!file.good() || std::memcmp(hdr.magic, "ALFEWG17", 8) != 0) {
            throw DisasterCore::Alerts::SensorFailureException("Invalid binary file header.");
        }
        if (stationIndex >= hdr.stationCount) {
            throw DisasterCore::Alerts::SensorFailureException("Station index out of range in binary file.");
        }

        std::streamoff recordOffset = static_cast<std::streamoff>(
            sizeof(DisasterCore::Alerts::BinaryFileHeader) +
            stationIndex * sizeof(DisasterCore::Alerts::BinaryStationRecord));

        // 1. Read original record via seekg() as rollback backup
        DisasterCore::Alerts::BinaryStationRecord backupRec{};
        file.seekg(recordOffset, std::ios::beg);
        file.read(reinterpret_cast<char*>(&backupRec), sizeof(backupRec));

        // 2. Mark transaction IN_PROGRESS via seekp(0)
        hdr.transactionStatus = 1;
        hdr.headerChecksum = DisasterCore::Alerts::computeHeaderChecksum(hdr);
        file.seekp(0, std::ios::beg);
        file.write(reinterpret_cast<const char*>(&hdr), sizeof(hdr));

        // 3. Prepare and write updated record at recordOffset via seekp()
        DisasterCore::Alerts::BinaryStationRecord newRec{};
        DisasterCore::Alerts::copyFixedString(newRec.stationId, sizeof(newRec.stationId), updatedStation.getStationId());
        DisasterCore::Alerts::copyFixedString(newRec.locationName, sizeof(newRec.locationName), updatedStation.getLocationName());
        DisasterCore::Alerts::copyFixedString(newRec.regionName, sizeof(newRec.regionName), updatedStation.getRegionName());
        const auto& c = updatedStation.accessCoordinates();
        newRec.latitudeDeg = c.latitudeDeg;
        newRec.longitudeDeg = c.longitudeDeg;
        newRec.elevationM = c.elevationM;
        newRec.slopeAngleDeg = updatedStation.getSlopeAngleDeg();
        newRec.riverDangerLevelM = updatedStation.getRiverDangerLevelM();
        newRec.hazardIndex = updatedStation.getHazardIndex();
        newRec.alertLevel = DisasterCore::Alerts::alertLevelToInt(updatedStation.getAlertLevel());
        newRec.active = updatedStation.isActive() ? 1 : 0;
        newRec.telemetryUpdateCount = updatedStation.getTelemetryUpdateCount();
        newRec.latestReading = updatedStation.getLatestReadingOrZero();
        newRec.recordChecksum = DisasterCore::Alerts::computeStationBinaryChecksum(newRec);
        if (simulateChecksumCorruption) {
            newRec.recordChecksum ^= 0xDEADBEEFu;
        }

        file.seekp(recordOffset, std::ios::beg);
        file.write(reinterpret_cast<const char*>(&newRec), sizeof(newRec));
        file.flush();

        // 4. Verify written record via seekg(); rollback on mismatch using seekp()
        DisasterCore::Alerts::BinaryStationRecord verifyRec{};
        file.seekg(recordOffset, std::ios::beg);
        file.read(reinterpret_cast<char*>(&verifyRec), sizeof(verifyRec));

        if (verifyRec.recordChecksum != DisasterCore::Alerts::computeStationBinaryChecksum(verifyRec)) {
            // Rollback to backup record and reset transaction status
            file.seekp(recordOffset, std::ios::beg);
            file.write(reinterpret_cast<const char*>(&backupRec), sizeof(backupRec));

            hdr.transactionStatus = 0;
            hdr.headerChecksum = DisasterCore::Alerts::computeHeaderChecksum(hdr);
            file.seekp(0, std::ios::beg);
            file.write(reinterpret_cast<const char*>(&hdr), sizeof(hdr));
            file.flush();
            return false;  // Rolled back cleanly
        }

        // 5. Commit transaction by marking CLEAN via seekp(0)
        hdr.transactionStatus = 0;
        hdr.headerChecksum = DisasterCore::Alerts::computeHeaderChecksum(hdr);
        file.seekp(0, std::ios::beg);
        file.write(reinterpret_cast<const char*>(&hdr), sizeof(hdr));
        file.flush();
        return true;
    }

    void loadFromBinaryFile(const std::string& filename) {
        std::fstream file(filename, std::ios::binary | std::ios::in);
        if (!file.is_open()) {
            throw DisasterCore::Alerts::SensorFailureException(
                "Saved binary file does not exist or cannot be opened: " + filename);
        }

        DisasterCore::Alerts::BinaryFileHeader hdr{};
        file.seekg(0, std::ios::beg);
        file.read(reinterpret_cast<char*>(&hdr), sizeof(hdr));
        if (!file.good() || std::memcmp(hdr.magic, "ALFEWG17", 8) != 0 || hdr.version != 1) {
            throw DisasterCore::Alerts::SensorFailureException(
                "Corrupted or unsupported binary file header.");
        }
        if (hdr.headerChecksum != DisasterCore::Alerts::computeHeaderChecksum(hdr)) {
            throw DisasterCore::Alerts::TelemetryChecksumMismatch(
                "Binary header checksum mismatch.");
        }

        std::vector<DisasterCore::Sensors::SensorStation> loadedStations;
        std::vector<DisasterCore::Alerts::IncidentRecord> loadedIncidents;
        std::vector<DisasterCore::Alerts::AlertDispatchRecord> loadedAlerts;

        for (std::uint32_t i = 0; i < hdr.stationCount; ++i) {
            DisasterCore::Alerts::BinaryStationRecord rec{};
            file.read(reinterpret_cast<char*>(&rec), sizeof(rec));
            if (!file.good()) {
                throw DisasterCore::Alerts::SensorFailureException("Truncated station record in binary file.");
            }
            if (rec.recordChecksum != DisasterCore::Alerts::computeStationBinaryChecksum(rec)) {
                throw DisasterCore::Alerts::TelemetryChecksumMismatch(
                    std::string("Checksum mismatch for station record ") + rec.stationId);
            }

            DisasterCore::Sensors::SensorStation st(
                rec.stationId,
                rec.locationName,
                rec.regionName,
                DisasterCore::Sensors::GeoCoordinate{rec.latitudeDeg, rec.longitudeDeg, rec.elevationM},
                rec.slopeAngleDeg,
                rec.riverDangerLevelM,
                rec.active != 0);

            if (rec.telemetryUpdateCount > 0 && st.isActive()) {
                st.recordTelemetry(rec.latestReading);
            }
            loadedStations.push_back(std::move(st));
        }

        for (std::uint32_t i = 0; i < hdr.incidentCount; ++i) {
            DisasterCore::Alerts::BinaryIncidentRecord rec{};
            file.read(reinterpret_cast<char*>(&rec), sizeof(rec));
            if (!file.good()) {
                throw DisasterCore::Alerts::SensorFailureException("Truncated incident record in binary file.");
            }
            DisasterCore::Alerts::IncidentRecord inc;
            inc.timestamp = rec.timestamp;
            inc.stationId = rec.stationId;
            inc.regionName = rec.regionName;
            inc.severity = DisasterCore::Alerts::intToAlertLevel(rec.severity);
            inc.hazardIndex = rec.hazardIndex;
            inc.description = rec.description;
            loadedIncidents.push_back(std::move(inc));
        }

        for (std::uint32_t i = 0; i < hdr.alertCount; ++i) {
            DisasterCore::Alerts::BinaryAlertRecord rec{};
            file.read(reinterpret_cast<char*>(&rec), sizeof(rec));
            if (!file.good()) {
                throw DisasterCore::Alerts::SensorFailureException("Truncated alert record in binary file.");
            }
            DisasterCore::Alerts::AlertDispatchRecord al;
            al.timestamp = rec.timestamp;
            al.sirenId = rec.sirenId;
            al.stationId = rec.stationId;
            al.regionName = rec.regionName;
            al.level = DisasterCore::Alerts::intToAlertLevel(rec.level);
            al.hazardIndex = rec.hazardIndex;
            al.status = rec.status;
            loadedAlerts.push_back(std::move(al));
        }

        // Commit loaded state cleanly
        stations_.clear();
        stations_ = std::move(loadedStations);
        incidentHistory_ = std::move(loadedIncidents);
        alertRecords_ = std::move(loadedAlerts);

        sirens_.clear();
        for (const auto& st : stations_) {
            ensureRegionSiren(st.getRegionName());
        }
        for (const auto& al : alertRecords_) {
            ensureRegionSiren(al.regionName);
            if (al.status == "ACTIVE") {
                sirens_[al.regionName].activate(al.level);
            }
        }
        DisasterCore::Alerts::EarlyWarningSiren::recalculateGlobalAlertLevel(sirens_);
        rebuildPolymorphicNodesFromStations();
    }

    void loadHimalayanSampleData(std::ostream& os) {
        stations_.clear();
        sirens_.clear();
        incidentHistory_.clear();
        alertRecords_.clear();
        clearPolymorphicNodes();

        using namespace DisasterCore::Sensors;

        // H01 — High rainfall and steep slope
        SensorStation h01("H01", "Joshimath Ridge", "Garhwal-West",
                          GeoCoordinate{30.555, 79.566, 1890.0}, 46.0, 8.0);
        h01.recordTelemetry(TelemetryReading{98.0, 74.0, 28.0, 4.5, 4.2, 0});

        // H02 — High soil saturation and seismic vibration
        SensorStation h02("H02", "Rudraprayag Fault", "Mandakini-Basin",
                          GeoCoordinate{30.285, 78.981, 895.0}, 34.0, 8.5);
        h02.recordTelemetry(TelemetryReading{45.0, 88.0, 66.0, 5.8, 5.1, 0});

        // H03 — Normal conditions
        SensorStation h03("H03", "Almora Baseline", "Kumaon-Central",
                          GeoCoordinate{29.597, 79.659, 1642.0}, 18.0, 7.5);
        h03.recordTelemetry(TelemetryReading{8.5, 32.0, 6.0, 0.4, 2.1, 0});

        // H04 — Rising river level
        SensorStation h04("H04", "Teesta Gorge", "Sikkim-North",
                          GeoCoordinate{27.492, 88.534, 710.0}, 29.0, 8.0);
        h04.recordTelemetry(TelemetryReading{62.0, 68.0, 19.0, 2.1, 7.4, 0});

        // H05 — Critical landslide-risk zone
        SensorStation h05("H05", "Chamoli Escarpment", "Alaknanda-Upper",
                          GeoCoordinate{30.402, 79.321, 2150.0}, 52.0, 8.0);
        h05.recordTelemetry(TelemetryReading{118.0, 94.0, 78.0, 11.5, 8.6, 0});

        registerStation(h01);
        registerStation(h02);
        registerStation(h03);
        registerStation(h04);
        registerStation(h05);

        os << "\nLoaded 5 Himalayan telemetry stations (H01-H05).\n";
        evaluateAllThresholds(os);
    }

    const std::string& getDefaultDataFile() const { return defaultDataFile_; }

    const std::vector<DisasterCore::Sensors::SensorStation>& getStations() const {
        return stations_;
    }

    // Built-in verification suite covering Units I-IV
    bool runSelfTests(std::ostream& os) {
        using namespace DisasterCore::Sensors;
        using namespace DisasterCore::Alerts;

        int passed = 0;
        int failed = 0;
        auto check = [&](const std::string& name, bool cond) {
            if (cond) {
                ++passed;
                os << "  [PASS] " << name << "\n";
            } else {
                ++failed;
                os << "  [FAIL] " << name << "\n";
            }
        };

        os << "\n==================== ALF-EWG SELF-TEST SUITE ====================\n";

        // 1. Unit I: Inline math & overloaded computeHazardIndex()
        double hRainSlope = computeHazardIndex(100.0, 45.0);
        double hSoilVib = computeHazardIndex(SoilVibrationInput{85.0, 60.0});
        double hFull = computeHazardIndex(TelemetryReading{100.0, 85.0, 60.0, 5.0, 6.0, 1});
        check("Unit I: Overloaded computeHazardIndex variants",
              hRainSlope > 50.0 && hSoilVib > 50.0 && hFull > 50.0);

        // 2. Unit I: Call-by-reference & return-by-reference
        TelemetryReading acc{10.0, 20.0, 5.0, 1.0, 2.0, 1};
        int updates = 1;
        TelemetryReading sample{50.0, 60.0, 25.0, 3.0, 4.0, 0};
        TelemetryReading target{};
        updateTelemetryByRef(target, sample, updates);
        TelemetryReading& refAcc = accumulateTelemetryState(acc, target, 0.5);
        GeoCoordinate gc{30.0, 79.0, 1500.0};
        transformGeoCoordinates(gc, 0.01, -0.02, 15.0);
        check("Unit I: Call-by-reference & return-by-reference",
              updates == 2 && (&refAcc == &acc) &&
                  std::fabs(acc.rainfallMmHr - 30.0) < 1e-6 &&
                  std::fabs(gc.elevationM - 1515.0) < 1e-6);

        // 3. Unit I & II: Deep copy in TelemetryBuffer + static count + Friend TelemetryAuditor
        int countBefore = SensorStation::getActiveStationCount();
        {
            TelemetryBuffer bufA(2);
            bufA.pushReading(TelemetryReading{10.0, 20.0, 5.0, 0.5, 1.0, 1});
            bufA.pushReading(TelemetryReading{20.0, 30.0, 8.0, 1.0, 2.0, 2});
            bufA.pushReading(TelemetryReading{30.0, 40.0, 12.0, 1.5, 3.0, 3});  // triggers dynamic resize
            TelemetryBuffer bufB(bufA);  // deep copy
            bufB.latestMutable().rainfallMmHr = 99.0;
            bool deepCopyOk = (bufA.size() == 3 && bufA.capacity() >= 4 &&
                               std::fabs(bufA.latest().rainfallMmHr - 30.0) < 1e-6);

            SensorStation st1("T01", "TestPeak", "ZoneA", GeoCoordinate{30.1, 79.1, 1800.0}, 40.0, 8.0);
            SensorStation st2("T02", "TestValley", "ZoneB", GeoCoordinate{30.2, 79.2, 1200.0}, 20.0, 8.0);
            st1.recordTelemetry(TelemetryReading{95.0, 88.0, 55.0, 6.0, 5.0, 0});
            st2.recordTelemetry(TelemetryReading{10.0, 25.0, 4.0, 0.2, 1.5, 0});

            TelemetryAuditor auditor;
            auto audit = auditor.inspectStation(st1);

            std::ostringstream oss;
            oss << st2;
            std::istringstream iss("T03 TestPass ZoneC 30.5 79.4 2000 35 7.5");
            SensorStation st3;
            iss >> st3;

            bool countBeforeZoneOk = (SensorStation::getActiveStationCount() == countBefore + 3);
            RegionalZone rz = st1 + st2;

            check("Unit II: Dynamic TelemetryBuffer deep copy", deepCopyOk);
            check("Unit II: Static count, operator+, operator>, <<, >>, Auditor",
                  countBeforeZoneOk &&
                      SensorStation::getActiveStationCount() == countBefore + 5 &&
                      (st1 > st2) && rz.size() == 2 && audit.checksumValid &&
                      audit.rawAdcVoltage > 1.0 && !oss.str().empty() &&
                      st3.getStationId() == "T03" && st3.isActive());
        }
        check("Unit II: Destructor restores activeStationCount_",
              SensorStation::getActiveStationCount() == countBefore);

        // 4. Unit III: Diamond virtual inheritance + containership + polymorphism
        {
            AutonomousHybridProbe* probe = new AutonomousHybridProbe(
                "NODE-D1", "H05", TelemetryReading{110.0, 90.0, 70.0, 9.0, 7.8, 0}, 45.0, 8.0);
            SolarPoweredNode* solarPtr = probe;
            WirelessLoRaTransceiver* loraPtr = probe;
            DisasterTelemetryDevice* devFromSolar = solarPtr;
            DisasterTelemetryDevice* devFromLora = loraPtr;
            bool singleRoot = (devFromSolar == devFromLora);

            std::vector<BaseSensorNode*> polyVec;
            polyVec.push_back(probe);
            polyVec.push_back(new RiverSonarGaugeNode(
                "SONAR-D2", "H04", TelemetryReading{40.0, 60.0, 12.0, 1.5, 7.6, 0}, 8.0));

            auto r0 = polyVec[0]->readTelemetry();
            auto lvl0 = polyVec[0]->evaluateThreshold();
            auto lvl1 = polyVec[1]->evaluateThreshold();
            bool polyOk = (r0.sequenceId == 1 && lvl0 == AlertLevel::CRITICAL &&
                           alertLevelToInt(lvl1) >= alertLevelToInt(AlertLevel::WARNING) &&
                           polyVec[0]->getPowerSubsystem().getBatteryPercent() > 0.0);

            for (BaseSensorNode* p : polyVec) {
                delete p;
            }
            check("Unit III: Virtual diamond inheritance + polymorphism + containership",
                  singleRoot && polyOk);
        }

        // 5. Unit IV: Custom exceptions
        bool caughtFailure = false, caughtChecksum = false, caughtOverflow = false;
        try {
            SensorStation offline("OFF", "Offline", "Z", GeoCoordinate{}, 20.0, 8.0, false);
            offline.recordTelemetry(TelemetryReading{10.0, 10.0, 5.0, 0.0, 1.0, 0});
        } catch (const SensorFailureException& e) {
            caughtFailure = (std::string(e.what()).find("SensorFailureException") != std::string::npos);
        }
        try {
            computeHazardIndex(TelemetryReading{650.0, 50.0, 10.0, 1.0, 2.0, 0}, 30.0, 8.0);
        } catch (const ThresholdOverflowException& e) {
            caughtOverflow = (std::string(e.what()).find("ThresholdOverflowException") != std::string::npos);
        }

        // 6. Unit IV: Binary persistence, seekg/seekp rollback, checksum exception, STL & manipulator
        const std::string tempFile = "alf_ewg_selftest_tmp.bin";
        bool binaryAndRollbackOk = false;
        {
            EarlyWarningGrid tempGrid;
            SensorStation s1("ST1", "Alpha", "North", GeoCoordinate{30.1, 79.1, 1500.0}, 35.0, 8.0);
            s1.recordTelemetry(TelemetryReading{85.0, 80.0, 45.0, 4.0, 6.5, 0});
            tempGrid.registerStation(s1);
            tempGrid.evaluateAllThresholds(ossNull());
            tempGrid.saveToBinaryFile(tempFile);

            // Simulate bad transaction -> must rollback cleanly via seekp/seekg
            SensorStation updated = s1;
            updated.recordTelemetry(TelemetryReading{120.0, 95.0, 80.0, 10.0, 9.0, 0});
            bool committedBad = tempGrid.transactionalUpdateStationRecord(tempFile, 0, updated, true);
            bool committedGood = tempGrid.transactionalUpdateStationRecord(tempFile, 0, updated, false);

            EarlyWarningGrid reloaded;
            reloaded.loadFromBinaryFile(tempFile);
            binaryAndRollbackOk = (!committedBad && committedGood &&
                                   reloaded.getStationCount() == 1 &&
                                   reloaded.getStations()[0].getHazardIndex() > 75.0);

            // Corrupt header byte to test TelemetryChecksumMismatch
            {
                std::fstream corrupter(tempFile, std::ios::binary | std::ios::in | std::ios::out);
                corrupter.seekp(static_cast<std::streamoff>(sizeof(BinaryFileHeader) + 20), std::ios::beg);
                char badByte = '\x7F';
                corrupter.write(&badByte, 1);
            }
            try {
                EarlyWarningGrid badGrid;
                badGrid.loadFromBinaryFile(tempFile);
            } catch (const TelemetryChecksumMismatch& e) {
                caughtChecksum = (std::string(e.what()).find("TelemetryChecksumMismatch") != std::string::npos);
            }
            std::remove(tempFile.c_str());
        }

        check("Unit IV: Custom exceptions (Failure, Overflow, ChecksumMismatch)",
              caughtFailure && caughtOverflow && caughtChecksum);
        check("Unit IV: Binary persistence + seekg/seekp rollback", binaryAndRollbackOk);

        // 7. Unit IV: Custom manipulator output check
        std::ostringstream manipOut;
        manipOut << alertTableHeader;
        check("Unit IV: Custom stream manipulator formatting",
              manipOut.str().find("Siren ID") != std::string::npos);

        os << "------------------------------------------------------------------\n";
        os << "Self-Test Summary: " << passed << " passed, " << failed << " failed.\n";
        os << "==================================================================\n";
        return failed == 0;
    }

private:
    static std::ostream& ossNull() {
        static std::ostringstream sink;
        sink.str("");
        sink.clear();
        return sink;
    }
};

// ============================================================================
//  Console Input Validation Helpers
// ============================================================================
namespace InputHelper {

inline void clearLine() {
    std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
}

inline bool readInt(const std::string& prompt, int minVal, int maxVal, int& outValue) {
    while (true) {
        std::cout << prompt;
        if (std::cin >> outValue) {
            clearLine();
            if (outValue >= minVal && outValue <= maxVal) {
                return true;
            }
            std::cout << "  Input out of range [" << minVal << ".." << maxVal << "]. Please try again.\n";
        } else {
            if (std::cin.eof()) return false;
            std::cin.clear();
            clearLine();
            std::cout << "  Invalid integer input. Please try again.\n";
        }
    }
}

inline bool readDouble(const std::string& prompt, double minVal, double maxVal, double& outValue) {
    while (true) {
        std::cout << prompt;
        if (std::cin >> outValue) {
            clearLine();
            if (outValue >= minVal && outValue <= maxVal) {
                return true;
            }
            std::cout << "  Value must be between " << minVal << " and " << maxVal << ".\n";
        } else {
            if (std::cin.eof()) return false;
            std::cin.clear();
            clearLine();
            std::cout << "  Invalid numeric input. Please try again.\n";
        }
    }
}

inline bool readNonEmptyString(const std::string& prompt, std::string& outStr) {
    while (true) {
        std::cout << prompt;
        if (!std::getline(std::cin, outStr)) {
            return false;
        }
        // Trim leading/trailing spaces
        std::size_t start = outStr.find_first_not_of(" \t\r\n");
        std::size_t end = outStr.find_last_not_of(" \t\r\n");
        if (start != std::string::npos) {
            outStr = outStr.substr(start, end - start + 1);
            return true;
        }
        std::cout << "  Input cannot be empty. Please try again.\n";
    }
}

}  // namespace InputHelper

// ============================================================================
//  Application Entry Point & Interactive Console Menu
// ============================================================================
static void printMainMenu() {
    std::cout << "\n==================================================================\n"
              << "  ALF-EWG: Autonomous Landslide & Flash-Flood Early Warning Grid  \n"
              << "  Active Stations: " << std::left << std::setw(4)
              << DisasterCore::Sensors::SensorStation::getActiveStationCount()
              << " | Global Alert: " << std::setw(10)
              << DisasterCore::Alerts::alertLevelToString(
                     DisasterCore::Alerts::EarlyWarningSiren::getGlobalAlertLevel())
              << " | Active Sirens: "
              << DisasterCore::Alerts::EarlyWarningSiren::getActiveSirenCount() << "\n"
              << "==================================================================\n"
              << "  1.  Register a new sensor station\n"
              << "  2.  View all registered stations\n"
              << "  3.  Enter or update sensor telemetry\n"
              << "  4.  Calculate hazard index (Overloaded models & calibration)\n"
              << "  5.  Evaluate early-warning thresholds\n"
              << "  6.  Trigger or deactivate regional siren alerts\n"
              << "  7.  View active alerts & evacuation priority routing\n"
              << "  8.  Sort stations by hazard priority & aggregate zone (+)\n"
              << "  9.  Perform a sensor network sweep using polymorphism\n"
              << " 10.  Generate a telemetry audit report (TelemetryAuditor)\n"
              << " 11.  View incident history\n"
              << " 12.  Save system state to binary file\n"
              << " 13.  Load previously saved system state\n"
              << " 14.  Load sample Himalayan demonstration data (H01-H05)\n"
              << " 15.  Run built-in self-tests\n"
              << "  0.  Exit\n"
              << "------------------------------------------------------------------\n";
}

int main() {
    EarlyWarningGrid grid;
    bool running = true;

    std::cout << "Welcome to ALF-EWG (CIC-211 OOP C++ Project).\n"
              << "Tip: Choose Option 14 to load realistic Himalayan sample data, or Option 13 to load saved state.\n";

    while (running) {
        printMainMenu();
        int choice = -1;
        if (!InputHelper::readInt("Select an option (0-15): ", 0, 15, choice)) {
            break;
        }

        try {
            switch (choice) {
                case 1: {
                    std::cout << "\n--- Register New Sensor Station ---\n";
                    std::cout << "Input mode: (1) Interactive prompts, (2) Stream extraction (>>): ";
                    int mode = 1;
                    if (!InputHelper::readInt("", 1, 2, mode)) break;

                    if (mode == 2) {
                        std::cout << "Enter single line: <ID> <Location_NoSpaces> <Region_NoSpaces> "
                                  << "<Lat> <Lon> <ElevM> <SlopeDeg> <RiverDangerM>\n"
                                  << "Example: H06 Pithoragarh_Ridge Kumaon_East 29.58 80.21 1650 38 7.5\n> ";
                        std::string line;
                        if (!std::getline(std::cin, line)) break;
                        std::istringstream iss(line);
                        DisasterCore::Sensors::SensorStation st;
                        if (!(iss >> st)) {
                            std::cout << "Invalid stream format. Registration cancelled.\n";
                            break;
                        }
                        grid.registerStation(st);
                        std::cout << "Registered via operator>>: " << st << "\n";
                    } else {
                        std::string id, loc, reg;
                        double lat = 0.0, lon = 0.0, elev = 0.0, slope = 0.0, danger = 8.0;
                        if (!InputHelper::readNonEmptyString("Station ID (e.g. H06): ", id)) break;
                        if (!InputHelper::readNonEmptyString("Location name: ", loc)) break;
                        if (!InputHelper::readNonEmptyString("Region name: ", reg)) break;
                        if (!InputHelper::readDouble("Latitude (-90 to 90): ", -90.0, 90.0, lat)) break;
                        if (!InputHelper::readDouble("Longitude (-180 to 180): ", -180.0, 180.0, lon)) break;
                        if (!InputHelper::readDouble("Elevation (meters, 0-8850): ", 0.0, 8850.0, elev)) break;
                        if (!InputHelper::readDouble("Terrain slope angle (deg, 0-89): ", 0.0, 89.0, slope)) break;
                        if (!InputHelper::readDouble("River flood danger level (m, 1-40): ", 1.0, 40.0, danger)) break;

                        DisasterCore::Sensors::SensorStation st(
                            id, loc, reg,
                            DisasterCore::Sensors::GeoCoordinate{lat, lon, elev},
                            slope, danger, true);
                        grid.registerStation(st);
                        std::cout << "Station " << id << " registered successfully.\n";
                    }
                    break;
                }

                case 2: {
                    grid.viewAllStations();
                    break;
                }

                case 3: {
                    if (grid.getStationCount() == 0) {
                        std::cout << "\nNo stations registered. Please register a station or load sample data first.\n";
                        break;
                    }
                    std::string id;
                    if (!InputHelper::readNonEmptyString("\nEnter Station ID to update telemetry: ", id)) break;

                    DisasterCore::Sensors::TelemetryReading reading{};
                    if (!InputHelper::readDouble("Rainfall rate (mm/hr, 0-600): ", 0.0, 600.0, reading.rainfallMmHr)) break;
                    if (!InputHelper::readDouble("Soil saturation (%, 0-120): ", 0.0, 120.0, reading.soilSaturationPct)) break;
                    if (!InputHelper::readDouble("Seismic vibration (Hz, 0-600): ", 0.0, 600.0, reading.vibrationHz)) break;
                    if (!InputHelper::readDouble("Acoustic tiltmeter (deg, 0-95): ", 0.0, 95.0, reading.acousticTiltDeg)) break;
                    if (!InputHelper::readDouble("River level sonar (m, 0-70): ", 0.0, 70.0, reading.riverLevelM)) break;

                    if (grid.updateStationTelemetry(id, reading)) {
                        std::cout << "Telemetry updated for " << id << ".\n";
                    } else {
                        std::cout << "Station ID '" << id << "' not found.\n";
                    }
                    break;
                }

                case 4: {
                    std::cout << "\n--- Hazard Index Calculator (Overloaded Functions) ---\n"
                              << "  1. Rainfall rate + Slope angle\n"
                              << "  2. Soil saturation + Seismic vibration frequency\n"
                              << "  3. Full multi-sensor composite + River danger threshold\n"
                              << "  4. Geocoordinate datum calibration (Call-by-reference)\n";
                    int calcMode = 1;
                    if (!InputHelper::readInt("Choose calculation mode (1-4): ", 1, 4, calcMode)) break;

                    if (calcMode == 1) {
                        double rain = 0.0, slope = 0.0;
                        if (!InputHelper::readDouble("Rainfall rate (mm/hr): ", 0.0, 500.0, rain)) break;
                        if (!InputHelper::readDouble("Slope angle (degrees): ", 0.0, 89.0, slope)) break;
                        double idx = DisasterCore::Sensors::computeHazardIndex(rain, slope);
                        std::cout << "Rainfall+Slope Hazard Index = " << std::fixed << std::setprecision(2)
                                  << idx << " (" << DisasterCore::Alerts::alertLevelToString(
                                                        DisasterCore::Sensors::classifyHazard(idx))
                                  << ")\n";
                    } else if (calcMode == 2) {
                        DisasterCore::Sensors::SoilVibrationInput sv{};
                        if (!InputHelper::readDouble("Soil saturation (%): ", 0.0, 100.0, sv.soilSaturationPct)) break;
                        if (!InputHelper::readDouble("Vibration frequency (Hz): ", 0.0, 500.0, sv.vibrationHz)) break;
                        double idx = DisasterCore::Sensors::computeHazardIndex(sv);
                        std::cout << "Soil+Vibration Hazard Index = " << std::fixed << std::setprecision(2)
                                  << idx << " (" << DisasterCore::Alerts::alertLevelToString(
                                                        DisasterCore::Sensors::classifyHazard(idx))
                                  << ")\n";
                    } else if (calcMode == 3) {
                        DisasterCore::Sensors::TelemetryReading r{};
                        double slope = 30.0, danger = 8.0;
                        if (!InputHelper::readDouble("Rainfall (mm/hr): ", 0.0, 600.0, r.rainfallMmHr)) break;
                        if (!InputHelper::readDouble("Soil saturation (%): ", 0.0, 120.0, r.soilSaturationPct)) break;
                        if (!InputHelper::readDouble("Vibration (Hz): ", 0.0, 600.0, r.vibrationHz)) break;
                        if (!InputHelper::readDouble("Tilt (deg): ", 0.0, 95.0, r.acousticTiltDeg)) break;
                        if (!InputHelper::readDouble("River level (m): ", 0.0, 70.0, r.riverLevelM)) break;
                        if (!InputHelper::readDouble("Slope angle (deg): ", 0.0, 89.0, slope)) break;
                        if (!InputHelper::readDouble("River danger threshold (m): ", 1.0, 40.0, danger)) break;
                        double idx = DisasterCore::Sensors::computeHazardIndex(r, slope, danger);
                        std::cout << "Composite Hazard Index = " << std::fixed << std::setprecision(2)
                                  << idx << " (" << DisasterCore::Alerts::alertLevelToString(
                                                        DisasterCore::Sensors::classifyHazard(idx))
                                  << ")\n";
                    } else {
                        if (grid.getStationCount() == 0) {
                            std::cout << "No stations available to calibrate.\n";
                            break;
                        }
                        std::string id;
                        double dLat = 0.0, dLon = 0.0, dElev = 0.0;
                        if (!InputHelper::readNonEmptyString("Station ID to calibrate: ", id)) break;
                        if (!InputHelper::readDouble("Latitude shift (deg): ", -5.0, 5.0, dLat)) break;
                        if (!InputHelper::readDouble("Longitude shift (deg): ", -5.0, 5.0, dLon)) break;
                        if (!InputHelper::readDouble("Elevation offset (m): ", -500.0, 500.0, dElev)) break;
                        grid.calibrateStationCoordinates(id, dLat, dLon, dElev);
                        std::cout << "Geocoordinates transformed via call-by-reference for " << id << ".\n";
                    }
                    break;
                }

                case 5: {
                    grid.evaluateAllThresholds(std::cout);
                    break;
                }

                case 6: {
                    auto regions = grid.getRegionNames();
                    if (regions.empty()) {
                        std::cout << "\nNo regional sirens registered yet.\n";
                        break;
                    }
                    std::cout << "\nAvailable Regions:\n";
                    for (std::size_t i = 0; i < regions.size(); ++i) {
                        std::cout << "  " << (i + 1) << ". " << regions[i] << "\n";
                    }
                    int rIdx = 1;
                    if (!InputHelper::readInt("Select region number: ", 1, static_cast<int>(regions.size()), rIdx)) break;
                    int action = 1;
                    if (!InputHelper::readInt("Action (1 = Activate Siren, 2 = Deactivate Siren): ", 1, 2, action)) break;
                    if (action == 1) {
                        int lvlChoice = 3;
                        if (!InputHelper::readInt("Alert Level (1=WATCH, 2=WARNING, 3=CRITICAL): ", 1, 3, lvlChoice)) break;
                        grid.setRegionSirenState(regions[static_cast<std::size_t>(rIdx - 1)], true,
                                                 DisasterCore::Alerts::intToAlertLevel(lvlChoice));
                        std::cout << "Siren activated for " << regions[static_cast<std::size_t>(rIdx - 1)] << ".\n";
                    } else {
                        grid.setRegionSirenState(regions[static_cast<std::size_t>(rIdx - 1)], false,
                                                 DisasterCore::Alerts::AlertLevel::NORMAL);
                        std::cout << "Siren deactivated for " << regions[static_cast<std::size_t>(rIdx - 1)] << ".\n";
                    }
                    break;
                }

                case 7: {
                    grid.viewActiveAlertsAndEvacuationPlan(std::cout);
                    break;
                }

                case 8: {
                    grid.sortStationsByHazardPriority(std::cout);
                    break;
                }

                case 9: {
                    grid.performPolymorphicSweep(std::cout);
                    break;
                }

                case 10: {
                    grid.generateAuditReport(std::cout);
                    break;
                }

                case 11: {
                    grid.viewIncidentHistory(std::cout);
                    break;
                }

                case 12: {
                    grid.saveToBinaryFile(grid.getDefaultDataFile());
                    std::cout << "\nSystem state saved to binary file '" << grid.getDefaultDataFile() << "'.\n";
                    if (grid.getStationCount() > 0) {
                        bool ok = grid.transactionalUpdateStationRecord(
                            grid.getDefaultDataFile(), 0, grid.getStations()[0], false);
                        std::cout << "Transactional integrity check (seekg/seekp) on record #0: "
                                  << (ok ? "COMMITTED" : "ROLLED BACK") << "\n";
                    }
                    break;
                }

                case 13: {
                    grid.loadFromBinaryFile(grid.getDefaultDataFile());
                    std::cout << "\nSystem state loaded from '" << grid.getDefaultDataFile() << "' ("
                              << grid.getStationCount() << " stations).\n";
                    break;
                }

                case 14: {
                    grid.loadHimalayanSampleData(std::cout);
                    break;
                }

                case 15: {
                    grid.runSelfTests(std::cout);
                    break;
                }

                case 0: {
                    running = false;
                    std::cout << "\nShutting down ALF-EWG. Goodbye!\n";
                    break;
                }
            }
        } catch (const std::exception& ex) {
            std::cout << "\n[ERROR] " << ex.what() << "\n";
        }
    }

    return 0;
}
