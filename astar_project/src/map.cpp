#include "autorob/map.hpp"

#include <cmath>
#include <limits>

namespace autorob {
namespace {
const JsonValue* field(const JsonValue* value, const char* key) {
    return value && value->object() ? json_field(*value->object(), key) : nullptr;
}
bool number(const JsonValue* value, double& output) {
    if (!value || !value->number() || !std::isfinite(*value->number())) return false;
    output = *value->number();
    return true;
}
bool dimension(const JsonValue* value, std::size_t& output) {
    double n;
    // Strict upper comparison avoids rounding SIZE_MAX up during conversion.
    if (!number(value, n) || n < 1 || std::floor(n) != n ||
        n >= static_cast<double>(std::numeric_limits<std::size_t>::max())) return false;
    output = static_cast<std::size_t>(n);
    return true;
}
}  // namespace

// 校验成功才整体替换地图；提前 return false 会保留上一份有效地图。
bool MapStore::replace(const JsonValue& message) {
    // Serialize validation and commit so a slower validation cannot overwrite
    // a later completed replacement. Readers only copy immutable snapshots.
    std::lock_guard<std::mutex> lock(mutex_);
    const auto* header = field(&message, "header");
    const auto* info = field(&message, "info");
    const auto* data = field(&message, "data");
    OccupancyGrid grid{};
    // Header metadata is not used for grid geometry. The course requires a
    // header object but does not require its frame_id or timestamp fields.
    if (!header || !header->object() ||
        !dimension(field(info, "width"), grid.width) ||
        !dimension(field(info, "height"), grid.height) ||
        !number(field(info, "resolution"), grid.resolution) || grid.resolution <= 0 ||
        grid.width > std::numeric_limits<std::size_t>::max() / grid.height ||
        !data || !data->array() || data->array()->size() != grid.width * grid.height) return false;

    // 只支持无旋转地图；单位四元数 q 与 -q 表示同一个旋转。
    const auto* origin = field(info, "origin");
    const auto* position = field(origin, "position");
    const auto* orientation = field(origin, "orientation");
    double z, qx, qy, qz, qw;
    if (!number(field(position, "x"), grid.origin_x) ||
        !number(field(position, "y"), grid.origin_y) || !number(field(position, "z"), z) ||
        !number(field(orientation, "x"), qx) || !number(field(orientation, "y"), qy) ||
        !number(field(orientation, "z"), qz) || !number(field(orientation, "w"), qw) ||
        qx != 0 || qy != 0 || qz != 0 || std::abs(qw) != 1) return false;

    grid.free.reserve(data->array()->size());
    for (const auto& entry : *data->array()) {
        double occupancy;
        if (!number(&entry, occupancy) || std::floor(occupancy) != occupancy) return false;
        // [0,50) 可通行；负值（含未知 -1）以及 >=50 均视作障碍。
        grid.free.push_back(occupancy >= 0 && occupancy < 50);
    }
    map_ = std::make_shared<const OccupancyGrid>(std::move(grid));
    return true;
}

// 锁内复制共享指针，锁外读取不可变地图，避免整个搜索期间持锁。
std::shared_ptr<const OccupancyGrid> MapStore::snapshot() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return map_;
}

std::shared_ptr<MapStore> register_map(Hub& hub) {
    auto maps = std::make_shared<MapStore>();
    hub.subscribe(0, "/map", [maps](const std::string&, const JsonValue& message) {
        maps->replace(message);
    });
    return maps;
}
}  // namespace autorob
