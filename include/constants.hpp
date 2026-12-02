#pragma once

#include <opencv2/core.hpp>

#include <vector>

namespace Const {

inline constexpr int image_width = 1280;
inline constexpr int image_height = 1024;
inline constexpr double R = 0.275;
inline constexpr double w = 0.135;
inline constexpr double h = 0.056;
inline constexpr double interval = 0.102;
inline constexpr double pi = 3.14159265358979323846;

inline const std::vector<cv::Point3d> objectPoints{
    {-w / 2, -h / 2, 0},
    { w / 2, -h / 2, 0},
    { w / 2,  h / 2, 0},
    {-w / 2,  h / 2, 0},
};
inline const cv::Matx33d K(
    1781.053454, 0, 510.5751561,
    0, 1781.686873, 472.9735763,
    0, 0, 1
);
inline const cv::Vec<double, 5> D(
    -0.04420740074, -0.1081537096, -0.0006506219039, 0.0002357380215, 0.466737247
);

} // namespace Const
