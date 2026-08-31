// Logger.cpp

#include "telemetry/Logger.hpp"

#include <algorithm>
#include <format>
#include <iomanip>
#include <iostream>
#include <utility>
#include <variant>

Logger::Logger(std::string path) : path_(std::move(path)) {

    log_file_.open(path_, std::ios::out | std::ios::app);

    if (!log_file_.is_open()) {
        std::cerr << "[ERROR] Failed to open log file: " << path_ << '\n';
    }
}

Logger::~Logger() {
    if (log_file_.is_open()) {
        log_file_.close();
    }
}

std::string Logger::format_header_(
    uint64_t timestamp,
    LogLevel level
) {
    const uint64_t id = log_counter_++;

    static constexpr const char* level_strings[] = {
        "TELEMETRY",
        "INFO",
        "WARN",
        "FAULT",
        "PAYLOAD"
    };

    const auto level_index = static_cast<size_t>(level);
    const char* level_name = level_strings[level_index];

    return std::format("[LOG-{:08}] [TS:{:08}ms] [{}]", id, timestamp, level_name);
}

void Logger::log_telemetry(uint64_t timestamp, double x, double y, double power_draw, double soc) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!log_file_.is_open()) {
        return;
    }

    log_file_ << std::format("{} Pos:({:.2f}, {:.2f}) | Draw:{:.1f}W | SoC:{:.4f}%\n",
        format_header_(timestamp, LogLevel::TELEMETRY), x, y, power_draw, soc * 100.0) << std::flush;
}

void Logger::log_event(uint64_t timestamp, LogLevel level, const std::string& subsystem, const std::string& message) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!log_file_.is_open()) {
        return;
    }

    log_file_ << std::format("{} [{}] | {}\n", format_header_(timestamp, level), subsystem, message) << std::flush;
}

void Logger::log_payload(uint64_t timestamp, const std::string& id, double x, double y, SensorMeasurement& meas) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!log_file_.is_open()) {
        return;
    }

    if (const auto* data = std::get_if<IMUData>(&meas.data)) {
        log_file_<< std::format(
                   "{} [{}] | Pos:({:.2f}, {:.2f}) | Accel: ({:.2f}, {:.2f}, {:.2f}) | "
                   "Gyro: ({:.2f}, {:.2f}, {:.2f})\n", format_header_(timestamp, LogLevel::PAYLOAD), id, x, y, 
                   data->accel.x, data->accel.y, data->accel.z, data->gyro.x, data->gyro.y, data->gyro.z
               )
            << std::flush;
        return;
    }

    if (const auto* data = std::get_if<CameraData>(&meas.data)) {
        log_file_ << std::format(
                   "{} [{}] | Pos:({:.2f}, {:.2f}) | Pixels:[", format_header_(timestamp, LogLevel::PAYLOAD), id, x, y
               );

        for (size_t i = 0; i < data->raw_pixels.size(); ++i) {
            log_file_ << static_cast<int>(data->raw_pixels[i]);

            if (i + 1 < data->raw_pixels.size()) {
                log_file_ << ", ";
            }
        }

        log_file_ << "]\n" << std::flush;
        return;
    }

    if (const auto* data = std::get_if<DistanceData>(&meas.data)) {
        log_file_<< std::format(
                "{} [{}] | Pos:({:.2f}, {:.2f}) | Dist:({:.2f})m\n", format_header_(timestamp, LogLevel::PAYLOAD),
                id, x, y, data->distance
            )
            << std::flush;
        return;
    }

    if (const auto* data = std::get_if<SpectrometerData>(&meas.data)) {
        log_file_ << std::format(
            "{} [{}] | Pos:({:.2f}, {:.2f}) | Spectrum:[", format_header_(timestamp, LogLevel::PAYLOAD), id, x, y
        );

        const size_t count = std::min(
            data->wavelengths.size(),
            data->intensities.size()
        );

        for (size_t i = 0; i < count; ++i) {
            log_file_ << std::fixed << std::setprecision(1) << data->wavelengths[i] << "nm:" << std::setprecision(2)
            << data->intensities[i];

            if (i + 1 < count) {
                log_file_ << ", ";
            }
        }

        log_file_ << "]\n" << std::flush;

        return;
    }

    // Do not call log_event() here: this function already owns mutex_.
    // Calling another locking Logger method would deadlock a non-recursive mutex.
    log_file_ << std::format(
        "{} [SENSOR] | Unknown sensor data type read\n", format_header_(timestamp, LogLevel::WARN)
    ) << std::flush;
}
