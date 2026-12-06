#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <span>
#include <stdexcept>
#include <string>

namespace mobile_pick
{
class DepthPolicy
{
public:
  explicit DepthPolicy(const std::string & path)
  {
    std::ifstream stream(path);
    std::string format;
    int input = 0, hidden = 0;
    if (!(stream >> format >> input >> hidden) || format != "depth-policy-v1" ||
      input != inputs || hidden != units)
    {
      throw std::invalid_argument("invalid depth checkpoint: " + path);
    }
    for (double & weight : weights_) {
      if (!(stream >> weight) || !std::isfinite(weight)) {
        throw std::invalid_argument("incomplete or non-finite depth checkpoint");
      }
    }
    if (stream >> format) throw std::invalid_argument("unexpected depth checkpoint data");
  }

  std::array<double, 2> command(std::span<const float> image, size_t height,
    size_t width, const std::array<double, 3> & goal) const
  {
    if (height < 8 || width < 8 || height > image.size()/width || height*width != image.size() ||
        !std::all_of(goal.begin(), goal.end(), [](double sample) {return std::isfinite(sample);})) {
      throw std::invalid_argument("invalid depth dimensions or relative goal");
    }
    std::array<double, inputs> features{};
    size_t i = 0, valid = 0;
    for (const int row : {9, 15, 21}) {
      for (const int col : {4, 9, 14, 19, 24, 29, 34, 39, 44}) {
        const float p = image[(row*height/32)*width + col*width/48];
        const bool known = std::isfinite(p) && p > 0.f;
        valid += known;
        const double d = known ? std::clamp(p, .12f, 3.f) : .12f;
        features[i++] = (1./d - .33333333)/3.;
      }
    }
    if (valid < 19) throw std::invalid_argument("insufficient valid depth");
    const double distance = std::hypot(goal[0], goal[1]);
    features[27] = std::clamp(goal[0], -3., 3.) / 3.;
    features[28] = std::clamp(goal[1], -3., 3.) / 3.;
    features[29] = std::min(distance, 3.) / 3.;
    features[30] = std::sin(goal[2]);
    features[31] = std::cos(goal[2]);
    features[32] = std::min(1., distance * 4.);
    std::array<double, 2> output{weights_[weights_.size()-2], weights_.back()};
    for (size_t h = 0; h < units; ++h) {
      double activation = weights_[inputs*units + h];
      for (size_t j = 0; j < inputs; ++j) {
        activation += features[j] * weights_[j*units + h];
      }
      activation = std::tanh(activation);
      output[0] += activation * weights_[(inputs+1)*units + h*2];
      output[1] += activation * weights_[(inputs+1)*units + h*2+1];
    }
    return {std::clamp(output[0]*.4, 0., std::min(.4, 1.45*distance)),
      std::clamp(output[1]*1.4, -1.4, 1.4)};
  }

private:
  static constexpr size_t inputs = 33, units = 64;
  std::array<double, (inputs+3)*units + 2> weights_{};
};
}  // namespace mobile_pick
