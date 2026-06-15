#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <string>
#include <thread>

#include <unitree/idl/go2/MotorCmds_.hpp>
#include <unitree/idl/go2/MotorStates_.hpp>
#include <unitree/robot/channel/channel_publisher.hpp>

namespace
{

struct Options
{
  std::string active_arm{"right"};
  std::string network;
  double value{0.5};
  int repeat{20};
  double period_sec{0.1};
  double startup_wait_sec{1.0};
};

Options parseArgs(int argc, char ** argv)
{
  Options options;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    auto next = [&]() -> const char * {
      if (i + 1 >= argc) {
        std::cerr << "Missing value after " << arg << std::endl;
        std::exit(2);
      }
      return argv[++i];
    };

    if (arg == "--active-arm") {
      options.active_arm = next();
    } else if (arg == "--value") {
      options.value = std::stod(next());
    } else if (arg == "--network") {
      options.network = next();
    } else if (arg == "--repeat") {
      options.repeat = std::stoi(next());
    } else if (arg == "--period-sec") {
      options.period_sec = std::stod(next());
    } else if (arg == "--startup-wait-sec") {
      options.startup_wait_sec = std::stod(next());
    } else if (arg == "--help") {
      std::cout
        << "Usage: inspire_hand_command [--active-arm right|left|both] [--value 0..1]\n"
        << "                            [--network iface] [--repeat N] [--period-sec T]\n"
        << "                            [--startup-wait-sec T]\n";
      std::exit(0);
    }
  }
  return options;
}

}  // namespace

int main(int argc, char ** argv)
{
  const auto options = parseArgs(argc, argv);
  const float q = static_cast<float>(std::clamp(options.value, 0.0, 1.0));
  const int repeat = std::max(1, options.repeat);
  const auto period = std::chrono::duration<double>(std::max(0.0, options.period_sec));
  const auto startup_wait =
    std::chrono::duration<double>(std::max(0.0, options.startup_wait_sec));

  std::cout
    << "Inspire hand command: active_arm=" << options.active_arm
    << " value=" << q
    << " repeat=" << repeat
    << " period_sec=" << options.period_sec
    << " startup_wait_sec=" << options.startup_wait_sec
    << " network=" << (options.network.empty() ? "<default>" : options.network)
    << std::endl;

  unitree::robot::ChannelFactory::Instance()->Init(0, options.network);

  auto publisher = std::make_shared<
    unitree::robot::ChannelPublisher<unitree_go::msg::dds_::MotorCmds_>>(
    "rt/inspire/cmd");
  publisher->InitChannel();

  unitree_go::msg::dds_::MotorCmds_ cmd;
  cmd.cmds().resize(12);

  std::this_thread::sleep_for(startup_wait);

  // Inspire finger command range: 0.0 close, 1.0 open.
  for (int n = 0; n < repeat; ++n) {
    for (std::size_t i = 0; i < 12; ++i) {
      cmd.cmds()[i].q() = 1.0F;
    }
    if (options.active_arm == "right" || options.active_arm == "both") {
      for (std::size_t i = 0; i < 6; ++i) {
        cmd.cmds()[i].q() = q;
      }
    }
    if (options.active_arm == "left" || options.active_arm == "both") {
      for (std::size_t i = 6; i < 12; ++i) {
        cmd.cmds()[i].q() = q;
      }
    }

    publisher->Write(cmd);
    std::this_thread::sleep_for(period);
  }

  std::cout << "Inspire hand command sent." << std::endl;

  return 0;
}
