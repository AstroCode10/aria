// Logger.hpp

#pragma once

#include "sensors/SensorData.hpp"

#include <atomic>
#include <cstdint>
#include <fstream>
#include <mutex>
#include <string>

enum class LogLevel {
    TELEMETRY,
    INFO,
    WARN,
    FAULT,
    PAYLOAD
};

class Logger {
    private:
        std::string path_;
        std::mutex mutex_;
        std::atomic<uint64_t> log_counter_{0};
        std::ofstream log_file_;

        std::string format_header_(uint64_t timestamp, LogLevel level);

    public:
        explicit Logger(std::string path);
        ~Logger();

        Logger(const Logger&) = delete;
        Logger& operator=(const Logger&) = delete;

        void log_telemetry(uint64_t timestamp, double x, double y, double power_draw, double soc);

        void log_event(uint64_t timestamp, LogLevel level, const std::string& subsystem, const std::string& message);

        void log_payload(uint64_t timestamp, const std::string& id, double x, double y, SensorMeasurement& meas);
};
