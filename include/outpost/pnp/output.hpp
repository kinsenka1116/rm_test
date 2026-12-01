#pragma once

#include "outpost/output.hpp"
#include "outpost/pnp/project_points.hpp"

#include <string>

namespace PnP::legacy {

void Out_image(const cv::Mat& img, const std::string& filename);
void Create_csv();
void Find_None_Aim(int frame_id, const ::output::Cell& time_s);
bool check_PnP(bool ret, const Corners& aim_points, const ProjectedCorners& imagePoints, double tvec_z);
void output_frame_csv(int frame_id, const ::output::Cell& time_s, const std::vector<Pose>& poses,
                      const Candidates& candidates, const std::vector<ProjectedCorners>& projections);

} // namespace PnP::legacy
