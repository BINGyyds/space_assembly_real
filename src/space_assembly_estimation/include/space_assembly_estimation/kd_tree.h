#pragma once

#include <algorithm>
#include <cstddef>
#include <limits>
#include <numeric>
#include <stdexcept>
#include <utility>
#include <vector>

namespace space_assembly_estimation {

// Exact Euclidean k-nearest-neighbour search over a fixed point set.
// Neighbours are returned by increasing distance, ties by increasing index.
template <int Dim>
class KdTree {
public:
  struct Neighbor {
    double squared_distance = 0.0;
    std::size_t index = 0U;
    bool operator<(const Neighbor &other) const {
      return squared_distance < other.squared_distance ||
             (squared_distance == other.squared_distance && index < other.index);
    }
  };

  KdTree() = default;

  // points: row-major, Dim values per point.
  explicit KdTree(std::vector<double> points) : points_(std::move(points)) {
    if (points_.size() % Dim != 0U) throw std::runtime_error("kd-tree: ragged points");
    order_.resize(points_.size() / Dim);
    std::iota(order_.begin(), order_.end(), std::size_t{0});
    nodes_.reserve(2U * order_.size() / kLeafSize + 2U);
    if (!order_.empty()) root_ = build(0U, order_.size());
  }

  std::size_t size() const { return order_.size(); }
  const double *point(std::size_t index) const { return points_.data() + Dim * index; }

  // Replaces *result with the k nearest points to query (k <= size()).
  void nearest(const double *query, std::size_t k, std::vector<Neighbor> *result) const {
    if (k == 0U || k > size()) throw std::runtime_error("kd-tree: invalid neighbour count");
    result->clear();
    result->reserve(k + 1U);
    search(root_, query, k, result);
    std::sort(result->begin(), result->end());
  }

private:
  static constexpr std::size_t kLeafSize = 12U;

  struct Node {
    std::size_t begin = 0U;
    std::size_t end = 0U;
    int axis = -1;  // -1 marks a leaf
    double split = 0.0;
    int left = -1;
    int right = -1;
  };

  int build(std::size_t begin, std::size_t end) {
    Node node;
    node.begin = begin;
    node.end = end;
    if (end - begin > kLeafSize) {
      int axis = 0;
      double widest = -1.0;
      for (int d = 0; d < Dim; ++d) {
        double low = std::numeric_limits<double>::infinity();
        double high = -low;
        for (std::size_t i = begin; i < end; ++i) {
          const double value = point(order_[i])[d];
          low = std::min(low, value);
          high = std::max(high, value);
        }
        if (high - low > widest) {
          widest = high - low;
          axis = d;
        }
      }
      if (widest > 0.0) {
        const std::size_t middle = begin + (end - begin) / 2U;
        std::nth_element(order_.begin() + begin, order_.begin() + middle, order_.begin() + end,
                         [&](std::size_t a, std::size_t b) {
                           return point(a)[axis] < point(b)[axis];
                         });
        node.axis = axis;
        node.split = point(order_[middle])[axis];
        const int index = static_cast<int>(nodes_.size());
        nodes_.push_back(node);
        const int left = build(begin, middle);
        const int right = build(middle, end);
        nodes_[index].left = left;
        nodes_[index].right = right;
        return index;
      }
    }
    nodes_.push_back(node);
    return static_cast<int>(nodes_.size()) - 1;
  }

  void consider(std::size_t index, const double *query, std::size_t k,
                std::vector<Neighbor> *heap) const {
    const double *p = point(index);
    double squared = 0.0;
    for (int d = 0; d < Dim; ++d) {
      const double delta = p[d] - query[d];
      squared += delta * delta;
    }
    const Neighbor candidate{squared, index};
    if (heap->size() < k) {
      heap->push_back(candidate);
      std::push_heap(heap->begin(), heap->end());
    } else if (candidate < heap->front()) {
      std::pop_heap(heap->begin(), heap->end());
      heap->back() = candidate;
      std::push_heap(heap->begin(), heap->end());
    }
  }

  void search(int node_index, const double *query, std::size_t k,
              std::vector<Neighbor> *heap) const {
    const Node &node = nodes_[node_index];
    if (node.axis < 0) {
      for (std::size_t i = node.begin; i < node.end; ++i) consider(order_[i], query, k, heap);
      return;
    }
    const double delta = query[node.axis] - node.split;
    const int near = delta < 0.0 ? node.left : node.right;
    const int far = delta < 0.0 ? node.right : node.left;
    search(near, query, k, heap);
    // Points equal to the split may lie on either side, so the far side is
    // visited whenever it can hold a point at or below the current bound.
    if (heap->size() < k || delta * delta <= heap->front().squared_distance) {
      search(far, query, k, heap);
    }
  }

  std::vector<double> points_;
  std::vector<std::size_t> order_;
  std::vector<Node> nodes_;
  int root_ = -1;
};

} // namespace space_assembly_estimation
