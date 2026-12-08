#include <cstddef>
#include <exception>
#include <iostream>
#include <span>
#include <string_view>
#include <vector>

#include "hoverslam/exit_code.hpp"
#include "hoverslam/nav/replay_tool.hpp"

int main(int argc, char** argv) {
  try {
    const std::span<char*> raw(argv, static_cast<std::size_t>(argc));
    std::vector<std::string_view> args;
    args.reserve(raw.size());
    for (const char* arg : raw.subspan(1)) {
      args.emplace_back(arg);
    }
    return static_cast<int>(hoverslam::nav::run_replay(args, std::cout, std::cerr));
  } catch (const std::exception& e) {
    std::cerr << "hs-fsw-nav-replay: fatal: " << e.what() << '\n';
  } catch (...) {
    std::cerr << "hs-fsw-nav-replay: fatal: unknown exception\n";
  }
  return static_cast<int>(hoverslam::ExitCode::kError);
}
