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

// Two processes publish their own version of one file, again and again, while a third reader
// watches it: every read must see one complete version, the file left is one complete
// version, no temporary file is left behind, and a record_engine_identity from two processes
// at once leaves one matching identity.
#include "autoware/tensorrt_e2e/engine_identity.hpp"

#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <string>

using autoware::tensorrt_e2e::engine_identity_matches;
using autoware::tensorrt_e2e::publish_file_atomically;
using autoware::tensorrt_e2e::record_engine_identity;
namespace fs = std::filesystem;

namespace
{
constexpr std::size_t kSize = 4 << 20;
constexpr int kRounds = 60;

void check(bool condition, const char * what)
{
  if (!condition) {
    std::cerr << "FAILED: " << what << std::endl;
    std::exit(1);
  }
}

std::string read(const fs::path & path)
{
  std::ifstream input(path, std::ios::binary);
  return {std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
}

int publisher(const fs::path & target, char fill)
{
  const std::string payload(kSize, fill);
  for (int round = 0; round < kRounds; ++round) {
    publish_file_atomically(target, payload.data(), payload.size());
  }
  return 0;
}

int recorder(const std::string & onnx, const std::string & engine)
{
  for (int round = 0; round < kRounds; ++round) {
    record_engine_identity(onnx, engine);
  }
  return 0;
}

// Runs `work(i)` in two processes at once, calling `watch()` in this one until both are done.
template <typename Work, typename Watch>
void concurrently(Work work, Watch watch)
{
  pid_t children[2];
  for (int i = 0; i < 2; ++i) {
    children[i] = fork();
    check(children[i] >= 0, "fork");
    if (children[i] == 0) {
      _exit(work(i));
    }
  }
  int running = 2;
  while (running > 0) {
    watch();
    int status = 0;
    while (waitpid(-1, &status, WNOHANG) > 0) {
      check(WIFEXITED(status) && WEXITSTATUS(status) == 0, "a publishing process failed");
      --running;
    }
  }
}

// What an NFS client leaves for a file replaced while open is not a temporary of ours.
int files_in(const fs::path & dir)
{
  int count = 0;
  for (const auto & entry : fs::directory_iterator(dir)) {
    count += entry.path().filename().string().rfind(".nfs", 0) != 0;
  }
  return count;
}
}  // namespace

int main(int argc, char ** argv)
{
  check(argc == 2, "usage: test_engine_publish DIRECTORY");
  const fs::path dir = fs::path(argv[1]) / ("publish-" + std::to_string(getpid()));
  fs::remove_all(dir);
  fs::create_directories(dir);
  const fs::path target = dir / "model.engine";
  const std::string onnx = (dir / "model.onnx").string();
  const std::string engine = target.string();
  std::ofstream(onnx) << "graph";
  publish_file_atomically(target, std::string(kSize, 'a').data(), kSize);

  // Two publishers of one file, one reader: every read is one complete version.
  concurrently(
    [&](int i) { return publisher(target, i == 0 ? 'a' : 'b'); },
    [&] {
      const std::string seen = read(target);
      check(seen.size() == kSize, "a reader saw a short or empty file");
      check(seen.find_first_not_of(seen[0]) == std::string::npos, "a reader saw a mixed file");
    });
  const std::string last = read(target);
  check(last.size() == kSize && last.find_first_not_of(last[0]) == std::string::npos &&
          (last[0] == 'a' || last[0] == 'b'),
        "the file left is not one complete version");
  check(files_in(dir) == 2, "a temporary file was left (expected the onnx and the engine)");

  // Two recorders of one identity, one reader: every read is one complete record, and the one
  // left matches the engine.
  concurrently(
    [&](int) { return recorder(onnx, engine); },
    [&] {
      std::ifstream identity(engine + ".identity");
      std::string graph, engine_hash, precision;
      if (identity >> graph >> engine_hash >> precision) {
        check(graph.size() == 64 && engine_hash.size() == 64 && precision == "default",
              "a reader saw a torn identity");
      }
    });
  check(engine_identity_matches(onnx, engine), "the identity does not match the engine");
  check(files_in(dir) == 3, "a temporary file was left (expected the onnx, engine, identity)");

  // The published mode is that of an ordinary create: 0666 & ~umask.
  for (const mode_t mask : {mode_t{022}, mode_t{077}}) {
    umask(mask);
    publish_file_atomically(target, "x", 1);
    struct stat info;
    check(stat(target.c_str(), &info) == 0, "stat");
    check((info.st_mode & 0777) == (0666 & ~mask), "the published mode does not follow the umask");
  }
  std::error_code ignored;
  fs::remove_all(dir, ignored);
  return 0;
}
