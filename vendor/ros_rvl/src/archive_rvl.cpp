// Adapter around the unmodified upstream ROS RVL codec.
#include <cstdint>
#include <cstring>
#include <limits>
#include <vector>
#include "compressed_depth_image_transport/rvl_codec.hpp"

extern "C" int archive_rvl_encode(const uint16_t* pixels, uint32_t count,
                                  unsigned char* output, uint32_t capacity) {
  if (!pixels || !output || !count || count > static_cast<uint32_t>(std::numeric_limits<int>::max())) {
    return -1;
  }
  // Upstream uses int-aligned output words. Allocate its stated conservative
  // three bytes/pixel bound rounded up, and copy out after encoding.
  const uint64_t max_bytes = uint64_t{3} * count + 16;
  if (max_bytes > std::numeric_limits<uint32_t>::max()) return -1;
  std::vector<uint32_t> aligned((max_bytes + 3) / 4);
  compressed_depth_image_transport::RvlCodec codec;
  const int size = codec.CompressRVL(pixels,
      reinterpret_cast<unsigned char*>(aligned.data()), static_cast<int>(count));
  if (size < 0 || static_cast<uint64_t>(size) > max_bytes ||
      static_cast<uint32_t>(size) > capacity) return -1;
  std::memcpy(output, aligned.data(), static_cast<size_t>(size));
  return size;
}
