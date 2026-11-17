#include "autorob/heap_services.hpp"
#include "autorob/hub.hpp"
#include "autorob/min_heap.hpp"

#include <cmath>
#include <string>
#include <vector>

namespace autorob {
namespace {

constexpr ConnectionId kInternalServiceOwner = 0;

// 严格校验数值数组：字符串、布尔值和非有限数不能参与数值比较。
bool numeric_array_argument(const JsonValue& arguments, const std::string& field,
                            std::vector<double>& values, std::string& error) {
    const JsonValue::Object* object = arguments.object();
    if (object == nullptr) {
        error = "service args must be an object";
        return false;
    }
    const JsonValue* input = json_field(*object, field);
    const JsonValue::Array* array = input == nullptr ? nullptr : input->array();
    if (array == nullptr) {
        error = "service args requires numeric " + field + " array";
        return false;
    }
    values.clear();
    values.reserve(array->size());
    for (const JsonValue& item : *array) {
        const double* number = item.number();
        if (number == nullptr || !std::isfinite(*number)) {
            error = field + " must contain only finite numbers";
            return false;
        }
        values.push_back(*number);
    }
    return true;
}

// /heapify: args.values -> values.heap；只建堆，时间 O(n)，不保证完全有序。
ServiceReply heapify_service(const ServiceRequest& request) {
    std::vector<double> values;
    std::string error;
    if (!numeric_array_argument(request.args, "values", values, error)) {
        return ServiceReply{JsonValue::Object{}, false, error};
    }
    NumericMinHeap heap(std::move(values));
    JsonValue::Array output;
    output.reserve(heap.values().size());
    for (const double value : heap.values()) output.emplace_back(value);
    return ServiceReply{JsonValue::Object{{"heap", JsonValue(std::move(output))}}, true, ""};
}

// /heap_sort: args.numbers -> values.sorted；建堆后反复取最小值，升序 O(n log n)。
// 这里另存输出数组，额外空间 O(n)，不是经典原地堆排序的 O(1) 辅助空间版本。
ServiceReply heap_sort_service(const ServiceRequest& request) {
    std::vector<double> values;
    std::string error;
    if (!numeric_array_argument(request.args, "numbers", values, error)) {
        return ServiceReply{JsonValue::Object{}, false, error};
    }
    NumericMinHeap heap(std::move(values));
    JsonValue::Array sorted;
    sorted.reserve(heap.values().size());
    while (!heap.empty()) {
        sorted.emplace_back(*heap.pop_min());
    }
    return ServiceReply{JsonValue::Object{{"sorted", JsonValue(std::move(sorted))}}, true, ""};
}

}  // namespace

void register_heap_services(Hub& hub) {
    hub.advertise_service(kInternalServiceOwner, "/heapify", [](ServiceRequest request) {
        request.respond(heapify_service(request));
    });
    hub.advertise_service(kInternalServiceOwner, "/heap_sort", [](ServiceRequest request) {
        request.respond(heap_sort_service(request));
    });
}

}  // namespace autorob
