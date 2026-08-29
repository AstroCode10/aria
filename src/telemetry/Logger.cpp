// Logger.cpp

#include "telemetry/Logger.hpp"
#include <fstream>
#include <format>
#include <iomanip>

Logger::Logger(std::string path) : path_(path) {
    // Member stream opened once in append mode
    log_file_.open(path_, std::ios::out | std::ios::app);
    if (!log_file_.is_open()) {
        std::cerr << "[ERROR] Failed to open log file: " << path_ << std::endl;
    }
}

Logger::~Logger() {
    // Destructor to close opened file once program finishes running
    if (log_file_.is_open()) {
        log_file_.close();
    }
}

std::string Logger::format_header_(uint64_t timestamp, LogLevel level) {
    uint64_t id = log_counter_++; // Incrememnts log_counter

    // Determines log level depending on enum class index
    static const char* level_strings[] = { "TELEMETRY", "INFO", "WARN", "FAULT", "PAYLOAD" };
    const char* name = level_strings[static_cast<int>(level)];

    return std::format("[LOG-{:08}] [TS:{:08}ms] [{}]", id, timestamp, name);
}

void Logger::log_telemetry(uint64_t timestamp, double x, double y, double power_draw, double soc) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!log_file_.is_open()) return;

    std::string log = std::format("{} Pos:({:.2f}, {:.2f}) | Draw:{:.1f}W | SoC:{:.4f}%\n", 
                                  format_header_(timestamp, LogLevel::TELEMETRY),
                                  x, y, power_draw, soc * 100.0);
    log_file_ << log << std::flush;
}

void Logger::log_event(uint64_t timestamp, LogLevel level, const std::string& subsystem, const std::string& message) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!log_file_.is_open()) return;

    std::string log = std::format("{} [{}] | {}\n", 
                                  format_header_(timestamp, level), 
                                  subsystem, message);
    log_file_ << log << std::flush;
}

void Logger::log_payload(uint64_t timestamp, const std::string& spect_id, double x, double y, 
                         const std::vector<double>& wavelengths, const std::vector<double>& intensities) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!log_file_.is_open()) return;

    std::string log = std::format("{} [{}] | Pos:({:.2f}, {:.2f}) | Spectrum:[", 
                                  format_header_(timestamp, LogLevel::PAYLOAD), 
                                  spect_id, x, y);
    log_file_ << log;

    for (size_t i = 0; i < intensities.size(); i++) {
        log_file_ << std::fixed << std::setprecision(1) << wavelengths[i] << "nm:" << std::setprecision(2) << intensities[i] 
                  << (i + 1 < intensities.size() ? ", " : "");
    }

    log_file_ << "]\n" << std::flush;
}