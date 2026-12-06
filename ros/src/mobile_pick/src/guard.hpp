#pragma once

namespace mobile_pick
{
struct Feedback
{
  bool enabled;
  bool scan;
  bool odometry;
  bool joints;
  bool stowed;
  bool stopped;
};

enum class Permit { allow, disabled, stale_feedback, arm_extended, base_moving };

inline Permit permit(const Feedback & feedback, bool arm_motion)
{
  if (!feedback.enabled) return Permit::disabled;
  if (!feedback.scan || !feedback.odometry || !feedback.joints) return Permit::stale_feedback;
  if (arm_motion && !feedback.stopped) return Permit::base_moving;
  if (!arm_motion && !feedback.stowed) return Permit::arm_extended;
  return Permit::allow;
}
}  // namespace mobile_pick
