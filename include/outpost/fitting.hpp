#pragma once

#include <opencv2/core.hpp>

#include <array>
#include <string_view>
#include <utility>
#include <vector>

namespace fitting {

struct Circle {
    cv::Vec3d center;
    double radius;
    cv::Vec3d normal;
};

class model {
public:
    std::array<std::vector<cv::Vec3d>, 3> data;
    std::array<std::vector<double>, 3> data_time;
    bool status = false;
    int mode = 1;
    double omega = 0;
    int pointer = 0;
    double theta0 = 0;
    cv::Vec3d e0{}, e90{};
    int mid_id = -1;
    int minus_id = -1;
    int plus_id = -1;
    std::vector<Circle> aims;
    cv::Vec3d C{}, a{};

    void add_data(double time_s, const cv::Vec3d& coordinate);
    void swap_aim();
    Circle fit_circle_fixed_radius(const std::vector<cv::Vec3d>& points, double R) const;
    cv::Vec3d fit_parallel_direction(const std::vector<cv::Vec3d>& vectors) const;
    int find_middle_point(const cv::Vec3d& a, const cv::Vec3d& b, const cv::Vec3d& c) const;
    std::pair<double, double> fit_line(const std::vector<double>& array_x,
                                       const std::vector<double>& array_y) const;
    void update_e0_e90();
    double Get_theta_mid(double t) const;
    cv::Vec3d Predict_position(std::string_view plate, double t) const;
    void chose_model();
    std::pair<double, double> get_omega_theta0(std::string_view plate) const;
    void start();
    std::string_view Get_plate_id(double time_s, const cv::Vec3d& coordinate,
                                   const cv::Vec3d& rvec, const cv::Vec3d& tvec) const;
};

} // namespace fitting
