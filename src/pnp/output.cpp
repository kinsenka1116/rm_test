#include "outpost/pnp/output.hpp"

#include "outpost/constants.hpp"
#include "outpost/pnp/tools.hpp"

#include <opencv2/imgcodecs.hpp>

#include <algorithm>

namespace PnP::legacy {

void Out_image(const cv::Mat& img, const std::string& filename) {
    std::filesystem::create_directory("outputs");
    cv::imwrite("outputs/" + filename + ".png", img);
}

void Create_csv() {
    ::output::CsvWriter csv("./outputs/data.csv", true, false, {
        "frame_id", "time_s", "candidate_id", "detect_valid", "pnp_valid", "tx_m", "ty_m",
        "tz_m", "distance_m", "rx_rad", "ry_rad", "rz_rad", "reprojection_error_px",
    });
    csv.close();
}

void Find_None_Aim(int frame_id, const ::output::Cell& time_s) {
    ::output::CsvWriter csv("./outputs/data.csv", true, true);
    csv.writerow({frame_id, time_s, "False"});
    csv.close();
}

bool check_PnP(bool ret, const Corners& aim_points, const ProjectedCorners& imagePoints, double tvec_z) {
    const int p = aim_points[1].x - aim_points[0].x;
    const double Z_rough = Const::K(0, 0) * Const::w / p;
    const double delta = std::abs(Z_rough - tvec_z) / std::min(tvec_z, Z_rough);
    return ret && Get_reprojection_error(aim_points, imagePoints).value() <= 5.0 && tvec_z >= 0 && delta < 10;
}

void output_frame_csv(int frame_id, const ::output::Cell& time_s, const std::vector<Pose>& poses,
                      const Candidates& candidates, const std::vector<ProjectedCorners>& projections) {
    ::output::CsvWriter csv("./outputs/data.csv", true, true);
    for (std::size_t i = 0; i < poses.size(); ++i) {
        const auto& pose = poses[i];
        const int candidate_id = static_cast<int>(i);
        if (check_PnP(pose.ret, candidates[i], projections[i], pose.tvec[2])) {
            const double distance = cv::norm(pose.tvec);
            const double error = Get_reprojection_error(candidates[i], projections[i]).value();
            csv.writerow({frame_id, time_s, candidate_id, "True", "True",
                          pose.tvec[0], pose.tvec[1], pose.tvec[2], distance,
                          pose.rvec[0], pose.rvec[1], pose.rvec[2], error});
        } else {
            csv.writerow({frame_id, time_s, candidate_id, "True", "False"});
        }
    }
    csv.close();
}

} // namespace PnP::legacy
