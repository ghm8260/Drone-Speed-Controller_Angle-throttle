// T022 diagnostic-only recorder. No transport or command ownership.
#pragma once
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cctype>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <thread>
#include <fcntl.h>
#include <unistd.h>

namespace t022_audit {
struct Row {
  double sim_s{}, dt_s{}, wall_s{};
  unsigned long long iteration{};
  std::array<double, 40> values{};
};
// One simulation-thread producer, one disk-thread consumer per stream.
// The physics thread never takes a lock, formats CSV, or writes to disk.
class Recorder {
 public:
  Recorder() = default;
  Recorder(const Recorder&) = delete;
  Recorder& operator=(const Recorder&) = delete;
  ~Recorder() { stop.store(true); if (worker.joinable()) worker.join(); }
  void Open(std::string name, const std::string &columns, size_t count) {
    const char *dir = std::getenv("T022_DYNAMICS_LOG_DIR");
    if (!dir || !*dir) return;
    for (char &c : name) if (!std::isalnum(static_cast<unsigned char>(c)) && c!='_') c='_';
    path = (std::filesystem::path(dir) / (name + ".csv")).string();
    width = count;
    std::error_code pathError;
    if (count > 40 || !std::filesystem::is_directory(dir, pathError) || pathError) {
      std::cerr << "[T022 audit] invalid log directory/width: " << path << '\n'; return;
    }
    // Refuse to overwrite an earlier run, including after a simulator restart.
    int fd = ::open(path.c_str(), O_WRONLY | O_CREAT | O_EXCL, 0644);
    if (fd < 0) { std::cerr << "[T022 audit] cannot create new file: " << path << '\n'; return; }
    ::close(fd);
    output.open(path);
    output << "sim_s,dt_s,wall_monotonic_s,iteration," << columns << '\n';
    output.flush();
    if (!output) { std::cerr << "[T022 audit] header write failed: " << path << '\n'; return; }
    enabled = true;
    worker = std::thread([this] { Drain(); });
    std::cerr << "[T022 audit] recording " << path << " (50 Hz simulation time)\n";
  }
  bool Due(double sim) {
    if (!enabled || !std::isfinite(sim)) return false;
    if (sim < last) ++resets;
    if (sim >= last && sim-last < .02-1e-9) return false;
    last = sim; return true;
  }
  void Push(Row row) {
    if (!enabled) return;
    ++attempted;
    row.wall_s = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    const auto h = head.load(std::memory_order_relaxed);
    if (h-tail.load(std::memory_order_acquire) >= capacity) { ++dropped; return; }
    ring[h % capacity] = row;
    head.store(h+1, std::memory_order_release);
  }
 private:
  void Drain() {
    output << std::setprecision(17);
    while (!stop.load() || tail.load()!=head.load()) {
      auto t=tail.load(std::memory_order_relaxed);
      if (t==head.load(std::memory_order_acquire)) {
        output.flush();
        std::this_thread::sleep_for(std::chrono::milliseconds(5)); continue;
      }
      const Row row=ring[t % capacity];
      tail.store(t+1,std::memory_order_release);
      output << row.sim_s << ',' << row.dt_s << ',' << row.wall_s << ',' << row.iteration;
      for (size_t i=0;i<width;++i) output << ',' << row.values[i];
      output << '\n';
      if (output) ++written; else ++errors;
    }
    output.flush(); if (!output) ++errors;
    output.close(); if (output.fail()) ++errors;
    if (errors || dropped || resets)
      std::cerr << "[T022 audit] incomplete diagnostic log: " << path
                << " attempted=" << attempted << " written=" << written
                << " dropped=" << dropped << " write_errors=" << errors
                << " sim_time_resets=" << resets << '\n';
  }
  static constexpr size_t capacity=4096;
  std::array<Row,capacity> ring{};
  std::atomic<size_t> head{0},tail{0};
  std::atomic<bool> stop{false};
  std::atomic<unsigned long long> attempted{0},dropped{0},resets{0};
  unsigned long long written{0},errors{0};
  std::thread worker;
  std::ofstream output;
  std::string path;
  size_t width{0};
  bool enabled{false};
  double last{-1e100};
};
} // namespace t022_audit
