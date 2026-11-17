#include "autorob/astar.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <limits>
#include <optional>

namespace autorob {
namespace {
const JsonValue* field(const JsonValue* value, const char* key) {
    return value && value->object() ? json_field(*value->object(), key) : nullptr;
}
ServiceReply failure(const char* reason) {
    return {JsonValue::Object{}, false, reason};
}

// 世界坐标转格子：先检查半开边界，再 floor，最后按 y*width+x 展平并检查通行性。
bool endpoint(const JsonValue* stamped, const OccupancyGrid& map, std::size_t& index) {
    const auto* position = field(field(stamped, "pose"), "position");
    const auto* x = field(position, "x");
    const auto* y = field(position, "y");
    if (!x || !x->number() || !y || !y->number() ||
        !std::isfinite(*x->number()) || !std::isfinite(*y->number())) return false;
    // Check world extents before division: an exact decimal upper edge can
    // otherwise round to a quotient just below width/height and pass floor().
    const double max_x = map.origin_x + static_cast<double>(map.width) * map.resolution;
    const double max_y = map.origin_y + static_cast<double>(map.height) * map.resolution;
    if (*x->number() < map.origin_x || *x->number() >= max_x ||
        *y->number() < map.origin_y || *y->number() >= max_y) return false;
    const double cx = std::floor((*x->number() - map.origin_x) / map.resolution);
    const double cy = std::floor((*y->number() - map.origin_y) / map.resolution);
    if (!std::isfinite(cx) || !std::isfinite(cy) || cx < 0 || cy < 0 ||
        cx >= static_cast<double>(map.width) || cy >= static_cast<double>(map.height)) return false;
    index = static_cast<std::size_t>(cy) * map.width + static_cast<std::size_t>(cx);
    return map.free[index] != 0;
}

// The responder may outlive a timed-out call; shared ownership keeps its state
// alive without capturing the search stack. The built-in handler completes inline.
// 经 Hub 调用 /heap_sort；内置服务同步完成，外部服务通过回调异步返回。
// 等待状态由 shared_ptr 管理，超时后晚到的回调也不会访问已销毁的栈变量。
std::optional<double> minimum_priority(Hub& hub, JsonValue::Array priorities) {
    struct Completion {
        std::mutex mutex;
        std::condition_variable ready;
        std::optional<ServiceReply> reply;
    };
    const auto completion = std::make_shared<Completion>();
    const auto count = priorities.size();
    if (!hub.call_service("/heap_sort", JsonValue::Object{{"numbers", std::move(priorities)}}, 0,
        [completion](ServiceReply reply) {
            std::lock_guard<std::mutex> lock(completion->mutex);
            if (!completion->reply) completion->reply = std::move(reply);
            completion->ready.notify_one();
        })) return std::nullopt;
    std::unique_lock<std::mutex> lock(completion->mutex);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(3500);
    while (!completion->reply) {
        if (hub.stopping() || std::chrono::steady_clock::now() >= deadline) return std::nullopt;
        completion->ready.wait_for(lock, std::chrono::milliseconds(50));
    }
    const auto& reply = *completion->reply;
    const auto* sorted = field(&reply.values, "sorted");
    if (!reply.result || !sorted || !sorted->array() || sorted->array()->size() != count || count == 0)
        return std::nullopt;
    double previous = -std::numeric_limits<double>::infinity();
    for (const auto& value : *sorted->array()) {
        if (!value.number() || !std::isfinite(*value.number()) || *value.number() < previous)
            return std::nullopt;
        previous = *value.number();
    }
    return *sorted->array()->front().number();
}

ServiceReply plan(Hub& hub, const OccupancyGrid& map, const JsonValue& args) {
    // 当前仅要求 tolerance 是有限数值；搜索仍须精确到达 goal 所在格子。
    const auto* tolerance = field(&args, "tolerance");
    if (!tolerance || !tolerance->number() || !std::isfinite(*tolerance->number()))
        return failure("tolerance must be a finite number");
    std::size_t start, goal;
    if (!endpoint(field(&args, "start"), map, start) || !endpoint(field(&args, "goal"), map, goal))
        return failure("endpoint is invalid, outside, or blocked");

    const auto count = map.free.size();
    const auto unseen = std::numeric_limits<std::size_t>::max();
    // cost 是 g：从起点走到该格子的已知最少步数；parent 用于逆向恢复路径。
    // open 保存待扩展格子，closed 表示已扩展，in_open 防止重复加入候选集。
    std::vector<std::size_t> cost(count, unseen), parent(count, unseen), open{start};
    std::vector<unsigned char> closed(count, 0), in_open(count, 0);
    // 四邻域、每步代价 1：曼哈顿距离 h=|x-gx|+|y-gy| 可采纳且一致。
    // 因此取出最小 f=g+h 后可关闭该节点，无需重新打开 closed 节点。
    const auto heuristic = [&](std::size_t cell) {
        const auto x = cell % map.width, y = cell / map.width;
        const auto gx = goal % map.width, gy = goal / map.width;
        return (x > gx ? x - gx : gx - x) + (y > gy ? y - gy : gy - y);
    };
    const auto priority = [&](std::size_t cell) {
        return static_cast<double>(cost[cell]) + static_cast<double>(heuristic(cell));
    };
    cost[start] = 0;
    in_open[start] = 1;
    bool reached = false;
    while (!open.empty()) {
        if (hub.stopping()) return failure("runtime stopping");
        // 每轮把整个 open 的 f 值交给堆排序服务，取排序结果的第一个值。
        // 此处不是持续维护一个优先队列：候选数 k 时，每轮内置排序 O(k log k)。
        JsonValue::Array priorities;
        priorities.reserve(open.size());
        for (auto cell : open) priorities.emplace_back(priority(cell));
        const auto minimum = minimum_priority(hub, std::move(priorities));
        if (!minimum) return failure("heap_sort failed or timed out");
        std::size_t selected = unseen;
        for (std::size_t i = 0; i < open.size(); ++i) {
            // Reject a provider returning a priority above the actual minimum.
            if (priority(open[i]) < *minimum) return failure("invalid heap_sort minimum");
            if (priority(open[i]) != *minimum) continue;
            // f 相同时优先选 h 更小者；再按格子下标，保证选择可重复。
            if (selected == unseen || heuristic(open[i]) < heuristic(open[selected]) ||
                (heuristic(open[i]) == heuristic(open[selected]) && open[i] < open[selected])) selected = i;
        }
        if (selected == unseen) return failure("invalid heap_sort minimum");
        const auto current = open[selected];
        // 用末尾元素覆盖后 pop，O(1) 删除；open 的顺序无需保持。
        open[selected] = open.back();
        open.pop_back();
        in_open[current] = 0;
        if (current == goal) { reached = true; break; }
        closed[current] = 1;
        // 松弛边：只有发现更短路径才更新 g 和父节点；四邻接边代价均为 1。
        const auto visit = [&](std::size_t neighbor) {
            if (!map.free[neighbor] || closed[neighbor] || cost[current] + 1 >= cost[neighbor]) return;
            cost[neighbor] = cost[current] + 1;
            parent[neighbor] = current;
            if (!in_open[neighbor]) { open.push_back(neighbor); in_open[neighbor] = 1; }
        };
        // 分别检查左右上下边界，防止一维下标跨行，以及越界访问。
        if (current % map.width > 0) visit(current - 1);
        if (current % map.width + 1 < map.width) visit(current + 1);
        if (current / map.width > 0) visit(current - map.width);
        if (current / map.width + 1 < map.height) visit(current + map.width);
    }
    if (!reached) return failure("goal is unreachable");

    // 从终点沿 parent 走回起点，再反转；同一格子的起终点会得到单点路径。
    std::vector<std::size_t> cells;
    for (auto cell = goal;; cell = parent[cell]) {
        cells.push_back(cell);
        if (cell == start) break;
    }
    std::reverse(cells.begin(), cells.end());
    JsonValue::Array poses;
    for (auto cell : cells) {
        // +0.5 表示格子中心；返回点不一定与请求的原始世界坐标完全相同。
        const double x = map.origin_x + (static_cast<double>(cell % map.width) + 0.5) * map.resolution;
        const double y = map.origin_y + (static_cast<double>(cell / map.width) + 0.5) * map.resolution;
        if (!std::isfinite(x) || !std::isfinite(y)) return failure("cell center is not representable");
        poses.emplace_back(JsonValue::Object{
            {"header", JsonValue::Object{{"frame_id", "map"}}},
            {"pose", JsonValue::Object{
                {"position", JsonValue::Object{{"x", x}, {"y", y}, {"z", 0}}},
                {"orientation", JsonValue::Object{{"x", 0}, {"y", 0}, {"z", 0}, {"w", 1}}}}}});
    }
    return {JsonValue::Object{{"plan", JsonValue::Object{
        {"header", JsonValue::Object{{"frame_id", "map"}}}, {"poses", std::move(poses)}}}}, true, ""};
}
}  // namespace

void register_planner(Hub& hub, std::shared_ptr<MapStore> maps) {
    hub.advertise(0, "/path");
    hub.advertise_service(0, "/plan_path", [&hub, maps = std::move(maps)](ServiceRequest request) {
        // 一次规划持有一份不可变地图快照；并发发布新地图不会改变本次搜索。
        const auto map = maps->snapshot();
        auto reply = map ? plan(hub, *map, request.args) : failure("no map available");
        // 先响应服务，成功时再发布相同路径；失败不发布 /path。
        request.respond(reply);
        if (reply.result && !hub.stopping()) hub.publish(0, "/path", *json_field(*reply.values.object(), "plan"));
    });
}
}  // namespace autorob
