#include "depth_policy.hpp"
#include <cmath>
#include <vector>

int main(int argc, char ** argv)
{
  if (argc != 2) return 1;
  mobile_pick::DepthPolicy policy(argv[1]);
  std::vector<float> depth(32 * 48, 3.f);
  const auto action = policy.command(depth, 32, 48, {1., 0., 0.});
  if (!(action[0] > 0 && action[0] <= .4 && std::abs(action[1]) <= 1.4)) return 2;
  for (int y = 6; y < 23; ++y) {
    for (int x = 19; x < 31; ++x) depth[y * 48 + x] = .5f;
  }
  const auto blocked = policy.command(depth, 32, 48, {1., 0., 0.});
  if (std::abs(action[0] - blocked[0]) + std::abs(action[1] - blocked[1]) < .01) return 3;
  try {
    policy.command(std::vector<float>(32 * 48), 32, 48, {1., 0., 0.});
    return 4;
  } catch (const std::invalid_argument &) {
    return 0;
  }
}
