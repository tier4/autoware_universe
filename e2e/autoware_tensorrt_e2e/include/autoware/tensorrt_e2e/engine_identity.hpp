// Copyright 2026 TIER IV, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#pragma once
#include <array>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <memory>
#include <openssl/evp.h>
#include <sstream>
#include <stdexcept>
#include <string>
#include <sys/stat.h>
#include <cstdio>
#include <cstdlib>
#include <unistd.h>
namespace autoware::tensorrt_e2e {
inline std::string file_sha256(const std::filesystem::path &path) {
  std::ifstream input(path, std::ios::binary);
  if (!input)
    throw std::runtime_error("Cannot read: " + path.string());
  std::unique_ptr<EVP_MD_CTX, decltype(&EVP_MD_CTX_free)> ctx(EVP_MD_CTX_new(),
                                                              EVP_MD_CTX_free);
  if (!ctx || EVP_DigestInit_ex(ctx.get(), EVP_sha256(), nullptr) != 1)
    throw std::runtime_error("Cannot initialize SHA256");
  std::array<char, 65536> buffer;
  while (input.read(buffer.data(), buffer.size()) || input.gcount()) {
    if (EVP_DigestUpdate(ctx.get(), buffer.data(), input.gcount()) != 1)
      throw std::runtime_error("Cannot hash file");
  }
  if (!input.eof())
    throw std::runtime_error("File read failed: " + path.string());
  std::array<unsigned char, EVP_MAX_MD_SIZE> digest;
  unsigned int length = 0;
  if (EVP_DigestFinal_ex(ctx.get(), digest.data(), &length) != 1)
    throw std::runtime_error("Cannot finalize SHA256");
  std::ostringstream output;
  for (unsigned int i = 0; i < length; ++i)
    output << std::hex << std::setfill('0') << std::setw(2)
           << static_cast<int>(digest[i]);
  return output.str();
}
// Mode of an ordinary create (0666 & ~umask), so a published file is what a plain open(O_CREAT)
// would give; mkstemp makes 0600. umask() is process-wide and not thread-safe (we are
// multithreaded), so the mask is read from /proc/self/status; 0600 if that is unavailable.
inline mode_t create_mode_from_umask()
{
  std::ifstream status("/proc/self/status");
  for (std::string line; std::getline(status, line);) {
    if (line.rfind("Umask:", 0) == 0) {
      return 0666 & ~static_cast<mode_t>(std::strtoul(line.c_str() + 6, nullptr, 8));
    }
  }
  return 0600;
}

// Publishes `size` bytes at `path` so that readers and concurrent writers see one complete
// file: written to a uniquely named file (mkstemp) in the same directory, flushed to disk,
// then renamed over `path`, which is atomic on POSIX file systems.
inline void publish_file_atomically(const std::filesystem::path &path,
                                    const char *data, std::size_t size) {
  std::string pattern = path.string() + ".XXXXXX";
  const int fd = mkstemp(pattern.data());
  if (fd < 0)
    throw std::runtime_error("Cannot create a temporary file for: " +
                             path.string());
  const std::filesystem::path temporary = pattern;
  std::size_t written = 0;
  bool ok = true;
  while (ok && written < size) {
    const ssize_t count = ::write(fd, data + written, size - written);
    ok = count > 0;
    if (ok)
      written += static_cast<std::size_t>(count);
  }
  ok = ok && fchmod(fd, create_mode_from_umask()) == 0;
  ok = ok && fsync(fd) == 0;
  ok = (close(fd) == 0) && ok;
  if (!ok) {
    std::filesystem::remove(temporary);
    throw std::runtime_error("Cannot write: " + temporary.string());
  }
  std::error_code error;
  std::filesystem::rename(temporary, path, error);
  if (error) {
    std::filesystem::remove(temporary);
    throw std::runtime_error("Cannot publish " + path.string() + ": " +
                             error.message());
  }
}

inline bool engine_identity_matches(const std::string &onnx,
                                    const std::string &engine,
                                    const std::string &precision = "default") {
  std::ifstream input(engine + ".identity");
  std::string graph_hash, engine_hash, saved_precision;
  if (!(input >> graph_hash >> engine_hash >> saved_precision))
    return false;
  return saved_precision == precision && graph_hash == file_sha256(onnx) &&
         engine_hash == file_sha256(engine);
}

inline void record_engine_identity(const std::string &onnx,
                                   const std::string &engine,
                                   const std::string &precision = "default") {
  const std::string content =
      file_sha256(onnx) + "\n" + file_sha256(engine) + "\n" + precision + "\n";
  publish_file_atomically(engine + ".identity", content.data(), content.size());
}
} // namespace autoware::tensorrt_e2e
