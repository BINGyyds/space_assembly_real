#pragma once

#include <cstddef>
#include <cstdint>
#include <map>
#include <string>
#include <vector>

namespace space_assembly_estimation {
namespace npz {

// One little-endian NumPy array read from an .npz member, stored in C order.
struct Array {
  std::string descr;
  std::vector<std::size_t> shape;
  std::vector<unsigned char> data;

  std::size_t count() const;
  std::vector<double> doubles() const;         // descr <f8
  std::vector<std::int64_t> integers() const;  // descr <i8
  std::vector<bool> booleans() const;          // descr |b1
  std::string text() const;                    // scalar <U* (UTF-32LE, ASCII only)
  double scalarDouble() const;
  std::int64_t scalarInteger() const;
};

using Archive = std::map<std::string, Array>;

// Reads every member of a NumPy .npz (stored or deflated, ZIP64 aware).
Archive load(const std::string &path);

const Array &require(const Archive &archive, const std::string &name,
                     const std::vector<std::size_t> &shape);

} // namespace npz
} // namespace space_assembly_estimation
