// Copyright 2026 CSE180 student; SPDX-License-Identifier: Apache-2.0
#include <iostream>
#include <limits>
#include <stdexcept>
#include "backup_parameters.hpp"
int main()
{
  int checks = 0;
  for (double d : {.1, 1.}) {for (double s : {.05, .2}) {if (!valid_backup_goal(d,s)) {throw std::runtime_error("valid bound rejected");} ++checks;}}
  for (double d : {-.1, 0., .099999, 1.000001, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()}) {if (valid_backup_goal(d,.15)) {throw std::runtime_error("invalid distance accepted");} ++checks;}
  for (double s : {-.1, 0., .049999, .200001, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()}) {if (valid_backup_goal(.5,s)) {throw std::runtime_error("invalid speed accepted");} ++checks;}
  std::cout << "{\"scope\":\"OFFLINE parameter guards only; no ROS initialization\",\"checks\":" << checks << ",\"passed\":true}\n";
}
