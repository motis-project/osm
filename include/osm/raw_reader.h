#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "cista/mmap.h"

namespace osm {

struct buf {
  std::size_t raw_size_;
  std::string_view compressed_;
};

struct raw_reader {
  explicit raw_reader(std::string_view data);

  std::optional<buf> read();

  void reset() noexcept;

  std::string_view data_;
  std::string_view rest_{data_};
};

struct pbf_file {
  // Opens `path` read-only and hints the kernel that the file will be read
  // strictly forward (sequential readahead, drop pages behind the cursor).
  explicit pbf_file(std::string const& path);
  explicit pbf_file(raw_reader);

  cista::mmap file_;
  raw_reader reader_;
  std::vector<buf> blocks_;
};

}  // namespace osm
