#include "space_assembly_estimation/npz_reader.h"

#include <cstring>
#include <fstream>
#include <iterator>
#include <stdexcept>

#include <zlib.h>

namespace space_assembly_estimation {
namespace npz {
namespace {

std::uint64_t readLittle(const std::vector<unsigned char> &bytes, std::size_t offset,
                         std::size_t width) {
  if (offset + width > bytes.size()) {
    throw std::runtime_error("npz: truncated ZIP record");
  }
  std::uint64_t value = 0U;
  for (std::size_t i = 0; i < width; ++i) {
    value |= static_cast<std::uint64_t>(bytes[offset + i]) << (8U * i);
  }
  return value;
}

std::vector<unsigned char> inflateRaw(const unsigned char *source, std::size_t size,
                                      std::size_t expected) {
  std::vector<unsigned char> output(expected);
  z_stream stream{};
  if (inflateInit2(&stream, -MAX_WBITS) != Z_OK) {
    throw std::runtime_error("npz: zlib initialization failed");
  }
  stream.next_in = const_cast<Bytef *>(source);
  stream.avail_in = static_cast<uInt>(size);
  stream.next_out = output.data();
  stream.avail_out = static_cast<uInt>(output.size());
  const int status = inflate(&stream, Z_FINISH);
  const std::size_t produced = stream.total_out;
  inflateEnd(&stream);
  if (status != Z_STREAM_END || produced != expected) {
    throw std::runtime_error("npz: deflate member is corrupt or has the wrong size");
  }
  return output;
}

// Parses the Python-literal NPY header, e.g.
// {'descr': '<f8', 'fortran_order': False, 'shape': (19843, 4, 4), }
Array parseNpy(const std::vector<unsigned char> &bytes, const std::string &name) {
  static const unsigned char kMagic[] = {0x93, 'N', 'U', 'M', 'P', 'Y'};
  if (bytes.size() < 10U || std::memcmp(bytes.data(), kMagic, sizeof(kMagic)) != 0) {
    throw std::runtime_error("npz: member is not an NPY array: " + name);
  }
  const unsigned major = bytes[6];
  const std::size_t length_width = major == 1U ? 2U : 4U;
  const std::size_t header_length = readLittle(bytes, 8U, length_width);
  const std::size_t header_begin = 8U + length_width;
  if (header_begin + header_length > bytes.size()) {
    throw std::runtime_error("npz: truncated NPY header: " + name);
  }
  const std::string header(bytes.begin() + header_begin,
                           bytes.begin() + header_begin + header_length);
  const auto field = [&](const std::string &key) {
    const std::size_t at = header.find("'" + key + "':");
    if (at == std::string::npos) {
      throw std::runtime_error("npz: NPY header lacks " + key + ": " + name);
    }
    std::size_t begin = at + key.size() + 3U;
    while (begin < header.size() && header[begin] == ' ') ++begin;
    return begin;
  };
  Array array;
  const std::size_t descr = field("descr");
  if (header[descr] != '\'') throw std::runtime_error("npz: bad descr: " + name);
  array.descr = header.substr(descr + 1U, header.find('\'', descr + 1U) - descr - 1U);
  const bool fortran_order = header.compare(field("fortran_order"), 4U, "True") == 0;
  const std::size_t shape = field("shape");
  const std::size_t shape_end = header.find(')', shape);
  if (header[shape] != '(' || shape_end == std::string::npos) {
    throw std::runtime_error("npz: bad shape: " + name);
  }
  std::string dimensions = header.substr(shape + 1U, shape_end - shape - 1U);
  std::size_t position = 0U;
  while (position < dimensions.size()) {
    const std::size_t comma = dimensions.find(',', position);
    const std::string token = dimensions.substr(
        position, comma == std::string::npos ? std::string::npos : comma - position);
    if (token.find_first_not_of(' ') != std::string::npos) {
      array.shape.push_back(static_cast<std::size_t>(std::stoull(token)));
    }
    if (comma == std::string::npos) break;
    position = comma + 1U;
  }
  std::size_t width = 0U;
  if (array.descr == "<f8" || array.descr == "<i8") {
    width = 8U;
  } else if (array.descr == "|b1") {
    width = 1U;
  } else if (array.descr.size() > 2U && array.descr.compare(0, 2, "<U") == 0) {
    width = 4U * static_cast<std::size_t>(std::stoul(array.descr.substr(2)));
  } else {
    throw std::runtime_error("npz: unsupported dtype " + array.descr + ": " + name);
  }
  const std::size_t payload = header_begin + header_length;
  if (bytes.size() - payload != width * array.count()) {
    throw std::runtime_error("npz: NPY payload size mismatch: " + name);
  }
  array.data.assign(bytes.begin() + payload, bytes.end());
  if (fortran_order && array.shape.size() > 1U) {
    // Reorder column-major elements into C order.
    std::vector<unsigned char> reordered(array.data.size());
    const std::size_t rank = array.shape.size();
    std::vector<std::size_t> index(rank, 0U);
    for (std::size_t c_offset = 0; c_offset < array.count(); ++c_offset) {
      std::size_t f_offset = 0U;
      for (std::size_t axis = rank; axis-- > 0U;) f_offset = f_offset * array.shape[axis] + index[axis];
      std::memcpy(reordered.data() + width * c_offset, array.data.data() + width * f_offset, width);
      for (std::size_t axis = rank; axis-- > 0U;) {
        if (++index[axis] < array.shape[axis]) break;
        index[axis] = 0U;
      }
    }
    array.data.swap(reordered);
  }
  return array;
}

} // namespace

std::size_t Array::count() const {
  std::size_t total = 1U;
  for (const std::size_t extent : shape) total *= extent;
  return total;
}

std::vector<double> Array::doubles() const {
  if (descr != "<f8") throw std::runtime_error("npz: expected float64, got " + descr);
  std::vector<double> values(count());
  std::memcpy(values.data(), data.data(), data.size());
  return values;
}

std::vector<std::int64_t> Array::integers() const {
  if (descr != "<i8") throw std::runtime_error("npz: expected int64, got " + descr);
  std::vector<std::int64_t> values(count());
  std::memcpy(values.data(), data.data(), data.size());
  return values;
}

std::vector<bool> Array::booleans() const {
  if (descr != "|b1") throw std::runtime_error("npz: expected bool, got " + descr);
  std::vector<bool> values(count());
  for (std::size_t i = 0; i < values.size(); ++i) values[i] = data[i] != 0U;
  return values;
}

std::string Array::text() const {
  if (descr.compare(0, 2, "<U") != 0 || count() != 1U) {
    throw std::runtime_error("npz: expected a scalar unicode string, got " + descr);
  }
  std::string value;
  for (std::size_t i = 0; i + 3U < data.size(); i += 4U) {
    const std::uint32_t code = static_cast<std::uint32_t>(readLittle(data, i, 4U));
    if (code == 0U) break;
    if (code > 0x7FU) throw std::runtime_error("npz: non-ASCII string is not supported");
    value.push_back(static_cast<char>(code));
  }
  return value;
}

double Array::scalarDouble() const {
  if (count() != 1U) throw std::runtime_error("npz: expected a scalar");
  return doubles().front();
}

std::int64_t Array::scalarInteger() const {
  if (count() != 1U) throw std::runtime_error("npz: expected a scalar");
  return integers().front();
}

Archive load(const std::string &path) {
  std::ifstream stream(path, std::ios::binary);
  if (!stream) throw std::runtime_error("npz: cannot open " + path);
  const std::vector<unsigned char> file((std::istreambuf_iterator<char>(stream)),
                                        std::istreambuf_iterator<char>());
  if (file.size() < 22U) throw std::runtime_error("npz: file too small: " + path);
  std::size_t end_record = std::string::npos;
  for (std::size_t i = file.size() - 22U;; --i) {
    if (readLittle(file, i, 4U) == 0x06054b50U) {
      end_record = i;
      break;
    }
    if (i == 0U || file.size() - i > 22U + 65535U) break;
  }
  if (end_record == std::string::npos) {
    throw std::runtime_error("npz: ZIP end record not found: " + path);
  }
  std::size_t entries = readLittle(file, end_record + 10U, 2U);
  std::uint64_t directory = readLittle(file, end_record + 16U, 4U);
  if (directory == 0xFFFFFFFFU || entries == 0xFFFFU) {
    // ZIP64: the locator precedes the end record and points to the ZIP64 record.
    const std::size_t locator = end_record - 20U;
    if (readLittle(file, locator, 4U) != 0x07064b50U) {
      throw std::runtime_error("npz: ZIP64 locator missing: " + path);
    }
    const std::size_t record = readLittle(file, locator + 8U, 8U);
    if (readLittle(file, record, 4U) != 0x06064b50U) {
      throw std::runtime_error("npz: ZIP64 end record missing: " + path);
    }
    entries = readLittle(file, record + 32U, 8U);
    directory = readLittle(file, record + 48U, 8U);
  }

  Archive archive;
  std::size_t cursor = directory;
  for (std::size_t entry = 0; entry < entries; ++entry) {
    if (readLittle(file, cursor, 4U) != 0x02014b50U) {
      throw std::runtime_error("npz: bad ZIP central directory: " + path);
    }
    const unsigned method = static_cast<unsigned>(readLittle(file, cursor + 10U, 2U));
    std::uint64_t compressed = readLittle(file, cursor + 20U, 4U);
    std::uint64_t uncompressed = readLittle(file, cursor + 24U, 4U);
    const std::size_t name_length = readLittle(file, cursor + 28U, 2U);
    const std::size_t extra_length = readLittle(file, cursor + 30U, 2U);
    const std::size_t comment_length = readLittle(file, cursor + 32U, 2U);
    std::uint64_t local = readLittle(file, cursor + 42U, 4U);
    const std::string name(file.begin() + cursor + 46U,
                           file.begin() + cursor + 46U + name_length);
    // ZIP64 extra field: sizes and offset appear only when the 32-bit slot is saturated.
    std::size_t extra = cursor + 46U + name_length;
    const std::size_t extra_end = extra + extra_length;
    while (extra + 4U <= extra_end) {
      const unsigned id = static_cast<unsigned>(readLittle(file, extra, 2U));
      const std::size_t size = readLittle(file, extra + 2U, 2U);
      if (id == 0x0001U) {
        std::size_t field = extra + 4U;
        if (uncompressed == 0xFFFFFFFFU) { uncompressed = readLittle(file, field, 8U); field += 8U; }
        if (compressed == 0xFFFFFFFFU) { compressed = readLittle(file, field, 8U); field += 8U; }
        if (local == 0xFFFFFFFFU) { local = readLittle(file, field, 8U); }
      }
      extra += 4U + size;
    }
    cursor = extra_end + comment_length;

    if (readLittle(file, local, 4U) != 0x04034b50U) {
      throw std::runtime_error("npz: bad ZIP local header: " + path);
    }
    const std::size_t data = local + 30U + readLittle(file, local + 26U, 2U) +
                             readLittle(file, local + 28U, 2U);
    if (data + compressed > file.size()) {
      throw std::runtime_error("npz: truncated member " + name + ": " + path);
    }
    std::vector<unsigned char> member;
    if (method == 0U) {
      member.assign(file.begin() + data, file.begin() + data + compressed);
    } else if (method == 8U) {
      member = inflateRaw(file.data() + data, compressed, uncompressed);
    } else {
      throw std::runtime_error("npz: unsupported ZIP compression in " + path);
    }
    if (name.size() < 5U || name.compare(name.size() - 4U, 4U, ".npy") != 0) {
      throw std::runtime_error("npz: unexpected member " + name);
    }
    archive.emplace(name.substr(0, name.size() - 4U), parseNpy(member, name));
  }
  return archive;
}

const Array &require(const Archive &archive, const std::string &name,
                     const std::vector<std::size_t> &shape) {
  const auto found = archive.find(name);
  if (found == archive.end()) throw std::runtime_error("npz: missing array " + name);
  if (found->second.shape != shape) throw std::runtime_error("npz: unexpected shape for " + name);
  return found->second;
}

} // namespace npz
} // namespace space_assembly_estimation
