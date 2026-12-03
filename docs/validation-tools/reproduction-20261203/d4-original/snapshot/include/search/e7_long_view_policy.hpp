// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
#ifndef SEARCH__E7_LONG_VIEW_POLICY_HPP_
#define SEARCH__E7_LONG_VIEW_POLICY_HPP_
#include "search/mission.hpp"
namespace search_mission
{
// Validation-only policy. Normal production ViewPolicy is copied unchanged.
inline ViewPolicy e7_validation_long_view_policy()
{
  ViewPolicy policy;
  policy.dwell_ns = 10000000000LL;
  policy.minimum_images = 20;
  return policy;
}
}  // namespace search_mission
#endif  // SEARCH__E7_LONG_VIEW_POLICY_HPP_
