#include "guard.hpp"
#include <cmath>
#include <iostream>

int main()
{
  using mobile_pick::Feedback;
  using mobile_pick::Permit;
  Feedback good{true, true, true, true, true, true};
  if (mobile_pick::permit(good, false) != Permit::allow) return 1;
  if (mobile_pick::permit(good, true) != Permit::allow) return 2;
  auto fault = good;
  fault.stowed = false;
  if (mobile_pick::permit(fault, false) != Permit::arm_extended) return 3;
  fault = good;
  fault.stopped = false;
  if (mobile_pick::permit(fault, true) != Permit::base_moving) return 4;
  fault = good;
  fault.scan = false;
  if (mobile_pick::permit(fault, false) != Permit::stale_feedback) return 5;
  fault = good;
  fault.enabled = false;
  if (mobile_pick::permit(fault, false) != Permit::disabled) return 6;
  std::cout << "C++ motion interlocks passed\n";
}
