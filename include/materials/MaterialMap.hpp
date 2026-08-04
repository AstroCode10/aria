// MaterialMap.hpp

#pragma once
#include <unordered_map>
#include <functional>
#include "MaterialType.hpp"

// GridKey structure to represent grid coordinates for the material map
struct GridKey {
    int x{0};
    int y{0};

    bool operator==(const GridKey& other) const {
        return x == other.x && y == other.y;
    }
};

// namespace std specialization for hashing GridKey to use it in unordered_map
namespace std {
    template <>
    struct hash<GridKey> {
        std::size_t operator()(const GridKey& k) const noexcept {
            return std::hash<int>()(k.x) ^ (std::hash<int>()(k.y) << 1);
        }
    };
}

// MaterialMap class to manage the mapping of grid coordinates to material types
class MaterialMap {
private:
    std::unordered_map<GridKey, MaterialType> material_map_;

public:
    MaterialMap() = default;

    // Sets the material type at the specified grid coordinates
    void set_material(int x, int y, MaterialType material) {
        material_map_[{x, y}] = material;
    }

    // Retrieves the material type at the specified grid coordinates
    MaterialType get_material(int x, int y) const {
        auto it = material_map_.find({x, y});
        if (it != material_map_.end()) {
            return it->second;
        }

        return MaterialType::REGOLITH_DUST; // Default material if not found
    }
};