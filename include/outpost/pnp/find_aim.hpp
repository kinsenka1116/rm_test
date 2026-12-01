#pragma once

#include <opencv2/core.hpp>

#include <array>
#include <string_view>
#include <vector>

namespace PnP {

using Corners = std::array<cv::Point, 4>;
using Candidates = std::vector<Corners>;

cv::Mat Creat_mask_by_inRange(const cv::Mat& hsv, std::string_view color);
cv::Mat Blur_img(const cv::Mat& img, std::string_view way = "Gaussian", int kernel_size = 3);
cv::Mat Close_img(const cv::Mat& img, int kernel_size = 3);
cv::Mat Open_img(const cv::Mat& img, int kernel_size = 3);
cv::Mat Get_mask(const cv::Mat& img);
bool check_light(const cv::RotatedRect& rect);
std::vector<cv::RotatedRect> find_light(const cv::Mat& mask);
double get_angle(const cv::RotatedRect& rect);
bool check_match(const cv::RotatedRect& light1, const cv::RotatedRect& light2);
Corners sort_points(const Corners& points);
Corners Get_aim(const cv::RotatedRect& light1, const cv::RotatedRect& light2);
Candidates Match_light(const std::vector<cv::RotatedRect>& lights);
Candidates Dispose_image_inRange(const cv::Mat& img);

} // namespace PnP
