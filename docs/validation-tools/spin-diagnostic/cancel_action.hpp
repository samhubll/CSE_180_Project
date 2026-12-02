// Copyright 2026 CSE180 student; SPDX-License-Identifier: Apache-2.0
#pragma once
#include <string>
inline const char * calibration_cancel_service(const std::string & action)
{
  if (action == "backup") {return "/backup/_action/cancel_goal";}
  if (action == "spin") {return "/spin/_action/cancel_goal";}
  return nullptr;
}
