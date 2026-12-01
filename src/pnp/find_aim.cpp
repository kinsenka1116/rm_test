#include "outpost/pnp/find_aim.hpp"

#include <opencv2/core/version.hpp>
#if CV_VERSION_MAJOR >= 5
#include <opencv2/geometry.hpp>
#endif
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace PnP {

cv::Mat Creat_mask_by_inRange(const cv::Mat& hsv, std::string_view color) {
    cv::Mat mask;
    if (color == "orange") {
        cv::inRange(hsv, cv::Scalar(10, 76, 204), cv::Scalar(40, 255, 255), mask);
    } else if (color == "blue") {
        cv::inRange(hsv, cv::Scalar(100, 100, 178), cv::Scalar(130, 255, 255), mask);
    } else if (color == "red") {
        cv::Mat mask1, mask2;
        cv::inRange(hsv, cv::Scalar(160, 150, 150), cv::Scalar(180, 255, 255), mask1);
        cv::inRange(hsv, cv::Scalar(0, 150, 108), cv::Scalar(10, 255, 255), mask2);
        cv::bitwise_or(mask1, mask2, mask);
    } else {
        throw std::invalid_argument("Unknown mask color");
    }
    return mask;
}

cv::Mat Blur_img(const cv::Mat& img, std::string_view way, int kernel_size) {
    const cv::Size ksize(kernel_size, kernel_size);
    cv::Mat blurred;
    if (way == "Gaussian") {
        cv::GaussianBlur(img, blurred, ksize, 0);
    } else if (way == "Median") {
        cv::medianBlur(img, blurred, kernel_size);
    } else if (way == "Bilateral") {
        cv::bilateralFilter(img, blurred, kernel_size, 75, 75);
    } else if (way == "blur") {
        cv::blur(img, blurred, ksize);
    } else if (way == "None") {
        return img;
    }
    return blurred;
}

cv::Mat Close_img(const cv::Mat& img, int kernel_size) {
    const cv::Mat kernel = cv::Mat::ones(kernel_size, kernel_size, CV_8U);
    cv::Mat closed;
    cv::morphologyEx(img, closed, cv::MORPH_CLOSE, kernel);
    return closed;
}

cv::Mat Open_img(const cv::Mat& img, int kernel_size) {
    const cv::Mat kernel = cv::Mat::ones(kernel_size, kernel_size, CV_8U);
    cv::Mat opened;
    cv::morphologyEx(img, opened, cv::MORPH_OPEN, kernel);
    return opened;
}

cv::Mat Get_mask(const cv::Mat& img) {
    const cv::Mat blurred_img = Blur_img(img);
    cv::Mat hsv, mask;
    cv::cvtColor(blurred_img, hsv, cv::COLOR_BGR2HSV);
    cv::bitwise_or(Creat_mask_by_inRange(hsv, "red"), Creat_mask_by_inRange(hsv, "orange"), mask);
    return Close_img(mask, 5);
}

bool check_light(const cv::RotatedRect& rect) {
    const double width = std::min(rect.size.width, rect.size.height);
    const double height = std::max(rect.size.width, rect.size.height);
    if (width * height < 20) {
        return false;
    }
    if (height / width < 2) {
        return false;
    }
    return true;
}

std::vector<cv::RotatedRect> find_light(const cv::Mat& mask) {
    std::vector<std::vector<cv::Point>> contours;
    std::vector<cv::Vec4i> hierarchy;
    cv::findContours(mask, contours, hierarchy, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    std::vector<cv::RotatedRect> lights;
    for (const auto& contour : contours) {
        const cv::RotatedRect rect = cv::minAreaRect(contour);
        if (check_light(rect)) {
            lights.push_back(rect);
        }
    }
    return lights;
}

double get_angle(const cv::RotatedRect& rect) {
    double angle = rect.angle;
    if (rect.size.width < rect.size.height) {
        angle += 90;
    }
    angle = std::fmod(angle, 180.0);
    return angle < 0 ? angle + 180 : angle;
}

bool check_match(const cv::RotatedRect& light1, const cv::RotatedRect& light2) {
    const double height1 = std::max(light1.size.width, light1.size.height);
    const double height2 = std::max(light2.size.width, light2.size.height);
    const double x_gap = std::abs(static_cast<double>(light1.center.x) - light2.center.x);
    const double y_gap = std::abs(static_cast<double>(light1.center.y) - light2.center.y);
    const double angle_gap = std::abs(get_angle(light1) - get_angle(light2));
    if (angle_gap > 20) {
        return false;
    }
    if (std::abs(height1 - height2) / height1 > 0.3) {
        return false;
    }
    if (y_gap > 0.5 * height1) {
        return false;
    }
    if (x_gap > 5 * height1) {
        return false;
    }
    return !(x_gap / height1 < 1.0 || x_gap / height1 > 5.0);
}

Corners sort_points(const Corners& points) {
    std::array<int, 4> order_y{0, 1, 2, 3};
    std::stable_sort(order_y.begin(), order_y.end(), [&](int a, int b) {
        return points[a].y < points[b].y;
    });
    const cv::Point& top0 = points[order_y[0]];
    const cv::Point& top1 = points[order_y[1]];
    const cv::Point& bottom0 = points[order_y[2]];
    const cv::Point& bottom1 = points[order_y[3]];
    const bool top0_left = top0.x < top1.x;
    const bool bottom0_left = bottom0.x < bottom1.x;

    return {
        top0_left ? top0 : top1,
        bottom0_left ? bottom0 : bottom1,
        top0_left ? top1 : top0,
        bottom0_left ? bottom1 : bottom0,
    };
}

Corners Get_aim(const cv::RotatedRect& light1, const cv::RotatedRect& light2) {
    const auto corners = [](const cv::RotatedRect& light) {
        cv::Point2f box[4];
        light.points(box);
        Corners points;
        for (std::size_t i = 0; i < points.size(); ++i) {
            points[i] = {static_cast<int>(box[i].x), static_cast<int>(box[i].y)};
        }
        return sort_points(points);
    };
    const Corners points1 = corners(light1);
    const Corners points2 = corners(light2);
    if (light1.center.x < light2.center.x) {
        return {points1[0], points2[2], points2[3], points1[1]};
    }
    return {points2[0], points1[2], points1[3], points2[1]};
}

Candidates Match_light(const std::vector<cv::RotatedRect>& lights) {
    Candidates candidates;
    for (std::size_t i = 0; i < lights.size(); ++i) {
        for (std::size_t j = i + 1; j < lights.size(); ++j) {
            if (check_match(lights[i], lights[j])) {
                candidates.push_back(Get_aim(lights[i], lights[j]));
            }
        }
    }
    return candidates;
}

Candidates Dispose_image_inRange(const cv::Mat& img) {
    const cv::Mat mask = Get_mask(img);
    return Match_light(find_light(mask));
}

} // namespace PnP
