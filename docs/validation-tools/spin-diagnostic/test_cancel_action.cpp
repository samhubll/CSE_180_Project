// Copyright 2026 CSE180 student; SPDX-License-Identifier: Apache-2.0
#include <iostream>
#include <stdexcept>
#include <string>
#include "cancel_action.hpp"
int main()
{
  int checks = 0;
  if (std::string(calibration_cancel_service("backup")) != "/backup/_action/cancel_goal") {throw std::runtime_error("backup mapping");} ++checks;
  if (std::string(calibration_cancel_service("spin")) != "/spin/_action/cancel_goal") {throw std::runtime_error("spin mapping");} ++checks;
  for (const auto & bad : {"", "Spin", "/spin", " spin", "spin ", "navigate", "backup/_action/cancel_goal", "../spin"}) {if (calibration_cancel_service(bad)) {throw std::runtime_error("invalid label accepted");} ++checks;}
  std::cout << "{\"scope\":\"OFFLINE action whitelist only; no ROS initialization\",\"checks\":" << checks << ",\"passed\":true}\n";
}
