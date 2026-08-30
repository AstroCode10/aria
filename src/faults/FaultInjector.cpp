// FaultInjector.cpp

#include "faults/FaultInjector.hpp"
#include <iostream>
#include <algorithm>
#include <cmath>
#include <format>

FaultInjector::FaultInjector(Grid* grid_ptr, Logger* logger_ptr, MissionControl* mission_control_ptr) 
    : grid_ptr_(grid_ptr), logger_ptr_(logger_ptr), mission_control_ptr_(mission_control_ptr), rng_(std::random_device{}()) {}

void FaultInjector::trigger_rockslide_(size_t row, size_t col) {
    if (grid_ptr_ == nullptr) return;

    // Instantly mark the specific grid cell as an impassable hazard
    grid_ptr_->set_hazard(row, col); 
    std::string message = std::format("Rockslide detected at ({},{})", row, col);
    logger_ptr_->log_event(mission_control_ptr_->get_current_sim_time(), LogLevel::FAULT, "FAULT", message); // DP THE SAME
    mission_control_ptr_->get_recent_events().push_back(message); // FOR PATHPLANNER AND MAKE EVENTS DATA STRUCTURE A DEQUE
}

void FaultInjector::trigger_meteor_crash_(size_t center_row, size_t center_col, int radius) {
    if (grid_ptr_ == nullptr || radius <= 0) return;

    // Mark center as an a hazard
    grid_ptr_->set_hazard(center_row, center_col); 

    // Calculate dynamic impact energy and scaling factors
    std::uniform_real_distribution<double> intensity_var(0.85, 1.15);
    double impact_factor = intensity_var(rng_);

    // Crater depth and rim height scale proportionally to the impact radius
    double max_depth = static_cast<double>(radius) * 1.2 * impact_factor;
    double max_rim   = max_depth * 0.4;

    // Compute safe bounding box limits with signed int casting to prevent size_t underflow
    int min_row = std::max(0, static_cast<int>(center_row) - radius);
    int max_row = std::min(static_cast<int>(grid_ptr_->get_height()) - 1, static_cast<int>(center_row) + radius);
    int min_col = std::max(0, static_cast<int>(center_col) - radius);
    int max_col = std::min(static_cast<int>(grid_ptr_->get_width()) - 1, static_cast<int>(center_col) + radius);

    double radius_sq = static_cast<double>(std::pow(radius, 2));
    size_t affected_cells = 0;

    // Distribution for per-cell surface micro-roughness (avoids unrealistically smooth terrain)
    std::uniform_real_distribution<double> cell_jitter(-0.15, 0.15);

    // Iterate over the bounding box surrounding the impact center
    for (int r = min_row; r <= max_row; r++) {
        for (int c = min_col; c <= max_col; c++) {
            
            // Calculate squared Euclidean distance from impact center
            double dr = static_cast<double>(r) - static_cast<double>(center_row);
            double dc = static_cast<double>(c) - static_cast<double>(center_col);
            double dist_sq = std::pow(dr, 2) + std::pow(dc, 2);

            // Filter cells to ensure we only deform terrain INSIDE the circular radius
            if (dist_sq <= radius_sq) {
                // Normalized radius (0.0 at center, 1.0 at outer boundary)
                double norm_dist = std::sqrt(dist_sq) / static_cast<double>(radius);
                double curr_elev = grid_ptr_->get_elev(r, c);
                double delta_elev = 0.0;

                if (norm_dist < 0.7) {
                    // Inner 70%: Excavation Pit (Linear drop down to max_depth)
                    delta_elev = -max_depth * (1.0 - (norm_dist / 0.7));
                } else {
                    // Outer 30%: Ejecta Rim (Tent function peaking at norm_dist = 0.85)
                    delta_elev = max_rim * (1.0 - (std::abs(norm_dist - 0.85) / 0.15));
                }
                
                // Apply elevation displacement + localized jitter noise
                double new_elev = curr_elev + delta_elev + cell_jitter(rng_);
                grid_ptr_->set_elev(r, c, new_elev);
                
                affected_cells++;
            }
        }
    }

    std::cout << "[METEOR IMPACT] Critical Alert: Meteor Impact detected affecting " 
              << affected_cells << " cells" << std::endl;
}

void FaultInjector::inject_fault(size_t row, size_t col) {
    std::uniform_int_distribution<int> fault_type_prob(1, 4);
    if (fault_prob(rng_) <= 3) {
        trigger_rockslide_(row, col);
    }

    else {
        std::uniform_int_distribution<int> radius_dist(1, 20);
        trigger_meteor_crash_(row, col, radius_dist(rng_));
    }
}