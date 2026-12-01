#pragma once

#include <opencv2/core.hpp>

#include <array>
#include <cmath>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <type_traits>
#include <vector>

namespace tools {

bool Same_aim(const cv::Vec3d& point_a, const cv::Vec3d& point_b);
bool check_fitting(const std::array<std::vector<cv::Vec3d>, 3>& data, double fps);
double normalize_angle(double angle);
cv::Point2d projectPoints(const cv::Vec3d& coordinate, const cv::Vec3d& rvec, const cv::Vec3d& tvec);

template<class Points>
std::optional<double> Get_reprojection_error(const Points& aim_points,
                                             const std::optional<Points>& imagePoints) {
    if (!imagePoints) {
        return std::nullopt;
    }
    if (aim_points.empty()) {
        throw std::invalid_argument("At least one point is required");
    }
    double error = 0;
    for (std::size_t i = 0; i < aim_points.size(); ++i) {
        const auto& [u, v] = aim_points[i];
        const auto& [u_hat, v_hat] = imagePoints->at(i);
        if constexpr (std::is_same_v<std::remove_cv_t<decltype(u)>, int>) {
            // 检测角点和投影角点均为 NumPy int32，差值和平方在同一类型内计算。
            const auto du = static_cast<std::uint32_t>(u) - static_cast<std::uint32_t>(u_hat);
            const auto dv = static_cast<std::uint32_t>(v) - static_cast<std::uint32_t>(v_hat);
            const std::uint32_t squared = du * du + dv * dv;
            const double signed_squared = squared < 0x80000000u ? squared : squared - 4294967296.0;
            error += std::sqrt(signed_squared);
        } else {
            const double du = u - u_hat;
            const double dv = v - v_hat;
            error += std::sqrt(du * du + dv * dv);
        }
    }
    return error / static_cast<double>(aim_points.size());
}

} // namespace tools
