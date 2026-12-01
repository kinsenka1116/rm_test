#pragma once

#include "outpost/pnp/project_points.hpp"
#include "outpost/tools.hpp"

namespace PnP {

using tools::Get_reprojection_error;

int check_PnP(const Corners& aim_points, const ProjectedCorners& imagePoints, double tvec_z);

} // namespace PnP
