#pragma once

namespace autorob {

class Hub;

// 将手写最小堆封装为 /heapify 和 /heap_sort 两个服务。
void register_heap_services(Hub& hub);

}  // namespace autorob
