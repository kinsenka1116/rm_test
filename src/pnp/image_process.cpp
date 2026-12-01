#include "outpost/pnp/image_process.hpp"

#include "outpost/constants.hpp"
#include "outpost/pnp/solve_pnp.hpp"
#include "outpost/pnp/output.hpp"
#include "outpost/pnp/project_points.hpp"
#include "outpost/pnp/tools.hpp"

#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

#include <iostream>
#include <stdexcept>

namespace PnP {

cv::Point2d mean_corners(const Corners& corners) {
    cv::Point2d center{};
    for (const cv::Point& corner : corners) {
        center += cv::Point2d(corner);
    }
    return center / static_cast<double>(corners.size());
}

Candidates find_candidates(const cv::Mat& img) {
    cv::Mat resized;
    cv::resize(img, resized, cv::Size(Const::image_width, Const::image_height));
    return Dispose_image_inRange(resized);
}

SolveResult solve_candidates(const Candidates& candidates) {
    if (candidates.empty()) {
        return -1;
    }
    const auto poses = PnP_img(candidates);
    const auto projections = project_points_img(poses);

    // 保留候选的求解顺序，结果使用下标 0。
    const auto& pose = poses.front();
    const auto& aim_points = candidates.front();
    const auto& projected = projections.front();
    const cv::Point2d center = mean_corners(aim_points);
    const auto reprojection_error = Get_reprojection_error(aim_points, projected);
    if (pose.ret) {
        const int PnP_state = check_PnP(aim_points, projected, pose.tvec[2]);
        if (PnP_state == 0) {
            return SolvedCandidate{aim_points, center, pose.tvec, pose.rvec, reprojection_error.value()};
        }
        return PnP_state;
    }
    return 1;
}

SolveResult image_process(const cv::Mat& img) {
    return solve_candidates(find_candidates(img));
}

void video_process(const std::string& video_path) {
    cv::VideoCapture cap(video_path);
    const double fps = cap.get(cv::CAP_PROP_FPS);
    cv::VideoWriter out("./outputs/Output_video.avi", cv::VideoWriter::fourcc('X', 'V', 'I', 'D'),
                        fps, cv::Size(Const::image_width, Const::image_height));
    if (!cap.isOpened()) {
        std::cout << "Error: Could not open video.\n";
        return;
    }

    legacy::Create_csv();
    cv::Mat frame;
    if (cap.read(frame)) {
        // 旧入口传递的帧号和时间与当前 image_process 签名不兼容。
        throw std::invalid_argument("image_process() takes 1 positional argument but 3 were given");
    }
    cap.release();
    out.release();
    cv::destroyAllWindows();
}

} // namespace PnP
