#include "outpost/pnp/image_process.hpp"
#include "outpost/filter.hpp"
#include "outpost/fitting.hpp"
#include "outpost/output.hpp"
#include "outpost/tools.hpp"

#include <opencv2/highgui.hpp>
#include <opencv2/videoio.hpp>

#include <cmath>
#include <exception>
#include <iostream>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

namespace {

constexpr double REFERENCE_FPS = 119.997728;
const std::map<int, std::string> PNP_REASONS{
    {-1, "未检测到目标"},
    {1, "PnP 求解失败"},
    {2, "重投影误差过大"},
    {3, "深度为负"},
    {4, "深度与粗估值量级不符"},
};
const std::map<std::string_view, std::string> PLATE_NAMES{
    {"mid", "middle"}, {"middle", "middle"}, {"plus", "plus"}, {"minus", "minus"},
};

double fps = REFERENCE_FPS;
fitting::model model;
std::optional<cv::Vec3d> last_center;
int None_aim_frame = 0;
int segment_id = -1;
std::map<std::string, RobustDistanceFilter> distance_filters;

void reset_tracking() {
    model = fitting::model{};
    last_center.reset();
    None_aim_frame = 0;
}

bool fitting_failed(const std::exception& error) {
    std::cout << "拟合失败：" << error.what() << '\n';
    reset_tracking();
    return false;
}

bool update_model(double time_s, const cv::Vec3d& coordinate) {
    if (last_center && !tools::Same_aim(coordinate, *last_center)) {
        std::cout << "切换装甲板\n";
        if (tools::check_fitting(model.data, fps)) {
            try {
                model.start();
            } catch (const std::invalid_argument& error) {
                return fitting_failed(error);
            } catch (const std::runtime_error& error) {
                return fitting_failed(error);
            } catch (const cv::Exception& error) {
                return fitting_failed(error);
            }
            if (!model.status) {
                reset_tracking();
                return false;
            }
            std::cout << output::number(model.omega) << '\n';
        }
        model.swap_aim();
    }
    model.add_data(time_s, coordinate);
    last_center = coordinate;
    return true;
}

void fill_valid_state(output::Row& state, const std::string& plate_id) {
    const double time_s = std::get<double>(state.at("time_s"));
    const double theta = model.Get_theta_mid(time_s);
    if (!last_center) {
        ++segment_id;
    }
    state["state_status"] = "valid";
    state["segment_id"] = segment_id;
    state["primary_plate_id"] = plate_id;
    state["theta_rad"] = theta;
    state["omega_rad_s"] = model.omega;
    state["rotation_center_x_m"] = model.C[0];
    state["rotation_center_y_m"] = model.C[1];
    state["rotation_center_z_m"] = model.C[2];
    state["axis_x"] = model.a[0];
    state["axis_y"] = model.a[1];
    state["axis_z"] = model.a[2];
}

std::pair<output::Row, output::Row> frame_process(int frame_id, double time_s, const cv::Mat& frame) {
    const auto candidates = PnP::find_candidates(frame);
    const auto result_PnP = PnP::solve_candidates(candidates);
    output::Row state{{"frame_id", frame_id}, {"time_s", time_s}, {"state_status", "no_observation"}};
    output::Row observation{
        {"frame_id", frame_id}, {"time_s", time_s}, {"candidate_id", 0},
        {"plate_id", "unknown"}, {"pnp_valid", 0},
    };
    if (!candidates.empty()) {
        const auto& corners = candidates.front();
        for (std::size_t i = 0; i < corners.size(); ++i) {
            const std::string field = "corner" + std::to_string(i);
            observation[field + "_u_px"] = corners[i].x;
            observation[field + "_v_px"] = corners[i].y;
        }
        const auto center = PnP::mean_corners(corners);
        observation["center_u_px"] = center.x;
        observation["center_v_px"] = center.y;
    }

    if (const auto* code = std::get_if<int>(&result_PnP)) {
        ++None_aim_frame;
        if (last_center && None_aim_frame / fps > 0.5) {
            reset_tracking();
        }
        const auto reason = PNP_REASONS.find(*code);
        observation["reason"] = reason == PNP_REASONS.end() ? "PnP 状态码 " + std::to_string(*code) : reason->second;
        return {std::move(observation), std::move(state)};
    }

    const auto& solution = std::get<PnP::SolvedCandidate>(result_PnP);
    const cv::Vec3d& coordinate = solution.tvec;
    None_aim_frame = 0;
    const double distance = cv::norm(coordinate);
    observation["pnp_valid"] = 1;
    observation["reprojection_error_px"] = solution.reprojection_error;
    observation["distance_raw_m"] = distance;
    observation["used_for_state"] = 1;
    observation["used_for_distance_filter"] = 1;
    observation["tvec_x_m"] = coordinate[0];
    observation["tvec_y_m"] = coordinate[1];
    observation["tvec_z_m"] = coordinate[2];

    if (!update_model(time_s, coordinate)) {
        state["state_status"] = "association_uncertain";
    } else if (!model.status) {
        state["state_status"] = "initializing";
    } else {
        const auto plate = PLATE_NAMES.find(model.Get_plate_id(time_s, coordinate, solution.rvec, solution.tvec));
        const std::string plate_id = plate == PLATE_NAMES.end() ? "unknown" : plate->second;
        observation["plate_id"] = plate_id;
        if (plate_id == "unknown") {
            state["state_status"] = "association_uncertain";
        } else {
            fill_valid_state(state, plate_id);
            const auto filtered = distance_filters[plate_id].update(time_s, distance);
            if (filtered) {
                observation["distance_filtered_m"] = *filtered;
            }
        }
    }
    return {std::move(observation), std::move(state)};
}

void video_process(const std::string& video_path) {
    cv::VideoCapture cap(video_path);
    const auto release = [&] {
        cap.release();
        cv::destroyAllWindows();
    };
    try {
        if (!cap.isOpened()) {
            std::cout << "Error: Could not open video.\n";
        } else {
            fps = cap.get(cv::CAP_PROP_FPS);
            if (!std::isfinite(fps) || fps <= 0) {
                fps = REFERENCE_FPS;
                std::cout << "视频帧率无效，使用参考帧率 " << output::number(fps) << " FPS\n";
            }
            reset_tracking();
            segment_id = -1;
            distance_filters.clear();

            auto observations = output::open_csv("observations.csv", output::headers);
            auto states = output::open_csv("states.csv", output::state_headers);
            int frame_id = 0;
            cv::Mat frame;
            while (cap.read(frame)) {
                const auto [observation, state] = frame_process(frame_id, frame_id / fps, frame);
                observations.writerow(observation);
                states.writerow(state);
                ++frame_id;
            }
            states.close();
            observations.close();
        }
    } catch (...) {
        release();
        throw;
    }
    release();
}

} // namespace

int main() {
    try {
        video_process("./input/video.avi");
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
