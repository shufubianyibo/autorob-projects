#pragma once

#include "autorob/map.hpp"

namespace autorob {
// 注册 /plan_path 服务和 /path 发布者，地图由共享的 MapStore 提供。
void register_planner(Hub& hub, std::shared_ptr<MapStore> maps);
}  // namespace autorob
