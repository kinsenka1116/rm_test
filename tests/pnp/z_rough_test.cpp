#include "outpost/constants.hpp"
#include "outpost/pnp/image_process.hpp"
#include "outpost/pnp/input.hpp"
#include "outpost/pnp/output.hpp"
#include "outpost/pnp/solve_pnp.hpp"
#include "outpost/output.hpp"

#include <opencv2/highgui.hpp>

#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {

void image_process(int frame_id, int time_s, const cv::Mat& img, const std::string& filename) {
    const auto candidates = PnP::find_candidates(img);
    if (candidates.empty()) {
        PnP::legacy::Find_None_Aim(frame_id, time_s);
        return;
    }
    const auto poses = PnP::PnP_img(candidates);
    const int p = candidates.front()[1].x - candidates.front()[0].x;
    const double Z_rough = Const::K(0, 0) * Const::w / p;
    const double tz = poses.front().tvec[2];
    const double delta = std::abs(Z_rough - tz) / tz * 100;

    std::cout << filename << '\n';
    std::cout << "p=" << p << '\n';
    std::cout << "Z_rough=" << output::number(Z_rough) << "   tz=" << output::number(tz)
              << " delta=" << output::number(delta) << "%\n";

    // 此处旧脚本还传递 result，在现有投影签名下会报错。
    throw std::invalid_argument("project_points_img() takes 3 positional arguments but 4 were given");
}

} // namespace

int main() {
    try {
        const std::string filename = "test_2.png";
        image_process(1, 0, PnP::Input_image("./input/" + filename), filename);
        cv::waitKey(0);
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
