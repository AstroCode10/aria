// Logger.hpp

#pragma once

#include <iostream>
#include <mutex>
#include <atomic>
#include <vector>
#include <fstream>
#include <string>
#include <cstdint>

enum class LogLevel {
    TELEMETRY, 
    INFO, 
    WARN, 
    FAULT,
    PAYLOAD 
};

class Logger {
private:
    std::string path_; // File Path
    std::mutex mutex_;
    std::atomic<uint64_t> log_counter_{0}; // Counter to keep track of current ID
    std::ofstream log_file_;

    std::string format_header_(uint64_t timestamp, LogLevel level); // Function to create log header

public:
    explicit Logger(std::string path);
    ~Logger();

    // Periodically logs telemetry readings
    void log_telemetry(uint64_t timestamp, double x, double y, double power_draw, double soc); 

    // Logs events such as faults or map reroutes
    void log_event(uint64_t timestamp, LogLevel level, const std::string& subsystem, const std::string& message);

    // Logs byte payload of spectrometer
    void log_payload(uint64_t timestamp, const std::string& spect_id, double x, double y, 
                     const std::vector<double>& wavelengths, const std::vector<double>& intensities);
};