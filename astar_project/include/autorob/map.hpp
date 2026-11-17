#pragma once

#include "autorob/hub.hpp"

#include <memory>
#include <mutex>
#include <vector>

namespace autorob {

// 行优先网格：free[y*width+x] 非零表示可通行；原点和分辨率用于坐标转换。
struct OccupancyGrid {
    std::size_t width, height;
    double resolution, origin_x, origin_y;
    std::vector<unsigned char> free;
};

class MapStore {
public:
    bool replace(const JsonValue& message);
    std::shared_ptr<const OccupancyGrid> snapshot() const;

private:
    mutable std::mutex mutex_;
    std::shared_ptr<const OccupancyGrid> map_;
};

std::shared_ptr<MapStore> register_map(Hub& hub);

}  // namespace autorob
