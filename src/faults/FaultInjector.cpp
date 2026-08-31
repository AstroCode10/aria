// FaultInjector.cpp

#include "faults/FaultInjector.hpp"

#include "mission/MissionControl.hpp"
#include "telemetry/Logger.hpp"
#include "terrain/Grid.hpp"

#include <algorithm>
#include <cmath>
#include <format>
#include <utility>

FaultInjector::FaultInjector(Grid* grid_ptr, Logger* logger_ptr, MissionControl* mission_control_ptr)
    : grid_ptr_(grid_ptr), logger_ptr_(logger_ptr), mission_control_ptr_(mission_control_ptr), rng_(std::random_device{}()) {}

void FaultInjector::trigger_rockslide_(size_t row, size_t col) {
    if (grid_ptr_ == nullptr) {
        return;
    }

    grid_ptr_->set_hazard(row, col);

    std::string message = std::format(
        "Rockslide detected at ({},{})",
        row,
        col
    );

    if (logger_ptr_ != nullptr && mission_control_ptr_ != nullptr) {
        logger_ptr_->log_event(
            mission_control_ptr_->get_current_sim_time(),
            LogLevel::FAULT,
            "ROCKSLIDE",
            message
        );
    }

    if (mission_control_ptr_ != nullptr) {
        mission_control_ptr_->add_to_events(std::move(message));
    }
}

void FaultInjector::trigger_meteor_crash_(
    size_t center_row,
    size_t center_col,
    int radius
) {
    if (grid_ptr_ == nullptr || radius <= 0) {
        return;
    }

    grid_ptr_->set_hazard(center_row, center_col);

    std::uniform_real_distribution<double> intensity_var(0.85, 1.15);
    const double impact_factor = intensity_var(rng_);

    const double max_depth =
        static_cast<double>(radius) * 1.2 * impact_factor;
    const double max_rim = max_depth * 0.4;

    const int min_row = std::max(
        0,
        static_cast<int>(center_row) - radius
    );
    const int max_row = std::min(
        static_cast<int>(grid_ptr_->get_height()) - 1,
        static_cast<int>(center_row) + radius
    );
    const int min_col = std::max(
        0,
        static_cast<int>(center_col) - radius
    );
    const int max_col = std::min(
        static_cast<int>(grid_ptr_->get_width()) - 1,
        static_cast<int>(center_col) + radius
    );

    const double radius_sq =
        static_cast<double>(radius) * static_cast<double>(radius);

    size_t affected_cells = 0;
    std::uniform_real_distribution<double> cell_jitter(-0.15, 0.15);

    for (int row = min_row; row <= max_row; row++) {
        for (int col = min_col; col <= max_col; col++) {
            const double dr = static_cast<double>(row) - static_cast<double>(center_row);
            const double dc = static_cast<double>(col) - static_cast<double>(center_col);

            const double dist_sq = (dr * dr) + (dc * dc);

            if (dist_sq > radius_sq) {
                continue;
            }

            const double norm_dist =
                std::sqrt(dist_sq) / static_cast<double>(radius);

            const double curr_elev = grid_ptr_->get_elev(row, col);
            double delta_elev = 0.0;

            if (norm_dist < 0.7) {
                delta_elev =
                    -max_depth * (1.0 - (norm_dist / 0.7));
            } else {
                delta_elev =
                    max_rim *
                    (1.0 - (std::abs(norm_dist - 0.85) / 0.15));
            }

            const double new_elev =
                curr_elev + delta_elev + cell_jitter(rng_);

            grid_ptr_->set_elev(row, col, new_elev);
            ++affected_cells;
        }
    }

    std::string message = std::format("Meteor impact detected affecting {} cells", affected_cells);

    if (logger_ptr_ != nullptr && mission_control_ptr_ != nullptr) {
        logger_ptr_->log_event(mission_control_ptr_->get_current_sim_time(), LogLevel::FAULT, "METEOR", message);
    }

    if (mission_control_ptr_ != nullptr) {
        mission_control_ptr_->add_to_events(std::move(message));
    }
}

void FaultInjector::inject_fault(size_t row, size_t col) {
    if (grid_ptr_ == nullptr) {
        return;
    }

    std::uniform_int_distribution<int> fault_type_probability(1, 4);

    if (fault_type_probability(rng_) <= 3) {
        trigger_rockslide_(row, col);
        return;
    }

    // Keep the impact radius bounded for small simulation maps while still
    // allowing multi-cell deformation.
    const int max_reasonable_radius = std::max(
        1, static_cast<int>(std::min(grid_ptr_->get_width(), grid_ptr_->get_height()) / 2)
    );

    std::uniform_int_distribution<int> radius_dist(1, max_reasonable_radius);

    trigger_meteor_crash_(row, col, radius_dist(rng_));
}
