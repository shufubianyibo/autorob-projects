#pragma once

#include <cstddef>
#include <optional>
#include <utility>
#include <vector>

namespace autorob {

// 数组表示的完全二叉最小堆：每个父节点不大于其孩子；堆数组不等于有序数组。
class NumericMinHeap {
public:
    explicit NumericMinHeap(std::vector<double> values) : values_(std::move(values)) {
        heapify();
    }

    const std::vector<double>& values() const { return values_; }
    bool empty() const { return values_.empty(); }

    // 弹出最小值：末元素补到根，再下沉；非空时 O(log n)，空堆返回 nullopt。
    std::optional<double> pop_min() {
        if (values_.empty()) return std::nullopt;
        const double minimum = values_.front();
        if (values_.size() == 1) {
            values_.pop_back();
            return minimum;
        }
        values_.front() = values_.back();
        values_.pop_back();
        sift_down(0);
        return minimum;
    }

private:
    // 从最后一个非叶节点向前下沉。叶节点天然成堆，整体建堆为 O(n)。
    // 用 parent > 0 再访问 parent - 1，避免 size_t 无符号下溢。
    void heapify() {
        for (std::size_t parent = values_.size() / 2; parent > 0; --parent) {
            sift_down(parent - 1);
        }
    }

    // 前提：左右子树已成堆；每次与较小孩子交换，恢复整棵子树的堆性质。
    // 下标关系：左孩子 2*i+1，右孩子 2*i+2，非根节点的父亲 (i-1)/2。
    void sift_down(std::size_t parent) {
        while (true) {
            const std::size_t left = parent * 2 + 1;
            if (left >= values_.size()) return;
            const std::size_t right = left + 1;
            std::size_t smallest = left;
            if (right < values_.size() && values_[right] < values_[left]) smallest = right;
            if (values_[parent] <= values_[smallest]) return;
            std::swap(values_[parent], values_[smallest]);
            parent = smallest;
        }
    }

    std::vector<double> values_;
};

}  // namespace autorob
