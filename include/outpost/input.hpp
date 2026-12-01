#pragma once

#include <opencv2/core.hpp>

#include <string>

cv::Mat Input_image(const std::string& image_path = "./input/img.png");
cv::Mat Input_image(int argc, const char* const argv[]);
