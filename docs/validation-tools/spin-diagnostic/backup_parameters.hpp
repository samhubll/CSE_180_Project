// Copyright 2026 CSE180 student; SPDX-License-Identifier: Apache-2.0
#pragma once
#include <cmath>
inline bool valid_backup_goal(double distance, double speed)
{return std::isfinite(distance) && distance >= .1 && distance <= 1 && std::isfinite(speed) && speed >= .05 && speed <= .2;}
