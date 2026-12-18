// SPDX-License-Identifier: GPL-3.0-or-later
// Part of RMP-Nav. Helpers to validate ROS parameters with readable warnings.

#ifndef RMP_PLANNER_ROS_PARAM_VALIDATION_H_
#define RMP_PLANNER_ROS_PARAM_VALIDATION_H_

#include <functional>
#include <string>
#include <type_traits>
#include <rclcpp/rclcpp.hpp>

namespace rmp_planner_ros {

template <typename T>
std::string paramToString(const T& value) {
  if constexpr (std::is_same_v<T, bool>) {
    return value ? "true" : "false";
  } else if constexpr (std::is_arithmetic_v<T>) {
    return std::to_string(value);
  } else if constexpr (std::is_same_v<T, std::string>) {
    return value.empty() ? "empty" : value;
  } else {
    return "unknown";
  }
}

template <typename ComparisonOp, typename A, typename B>
bool isParamValid(const A& value, const B& threshold, bool verbose,
                  const std::string& value_name, const rclcpp::Logger& logger,
                  const std::string& comparison_op = " ") {
  if (ComparisonOp()(value, threshold)) {
    return true;
  }
  if (verbose) {
    RCLCPP_WARN(logger, "Param '%s' is not %s%s", value_name.c_str(),
                comparison_op.c_str(), paramToString(threshold).c_str());
  }
  return false;
}

inline bool isParamNotEqual(const std::string& value, const std::string& threshold,
                            bool verbose, const std::string& value_name,
                            const rclcpp::Logger& logger) {
  return isParamValid<std::not_equal_to<>>(value, threshold, verbose, value_name, logger, "!= ");
}

template <typename T>
inline bool isParamGreater(const T& value, const T& threshold, bool verbose,
                           const std::string& value_name, const rclcpp::Logger& logger) {
  return isParamValid<std::greater<>>(value, threshold, verbose, value_name, logger, "> ");
}

inline bool isParamTrue(bool value, bool verbose, const std::string& value_name,
                        const rclcpp::Logger& logger) {
  return isParamValid<std::equal_to<>>(value, true, verbose, value_name, logger, "== ");
}

template <typename T>
inline bool isParamGreaterEqual(const T& value, const T& threshold, bool verbose,
                                const std::string& value_name, const rclcpp::Logger& logger) {
  return isParamValid<std::greater_equal<>>(value, threshold, verbose, value_name, logger, ">= ");
}

}  // namespace rmp_planner_ros

#endif  // RMP_PLANNER_ROS_PARAM_VALIDATION_H_
