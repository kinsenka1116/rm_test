#include "outpost/pnp/image_process.hpp"
#include "outpost/pnp/input.hpp"
#include "outpost/pnp/output.hpp"
#include "outpost/pnp/solve_pnp.hpp"

#include <opencv2/highgui.hpp>

#include <iostream>
#include <stdexcept>

namespace {

void image_process(int frame_id, int time_s, const cv::Mat& img) {
    const auto candidates = PnP::find_candidates(img);
    if (candidates.empty()) {
        PnP::legacy::Find_None_Aim(frame_id, time_s);
        return;
    }
    PnP::PnP_img(candidates);

    // 此处旧脚本还传递 result，在现有投影签名下会报错。
    throw std::invalid_argument("project_points_img() takes 3 positional arguments but 4 were given");
}

} // namespace

int main() {
    try {
        const std::string filename = "test_3.png";
        image_process(1, 0, PnP::Input_image("./input/" + filename));
        cv::waitKey(0);
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
