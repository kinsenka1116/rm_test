#pragma once

#include "pnp/project_points.hpp"
#include "../tools.hpp"

namespace PnP {

using tools::Get_reprojection_error;

int check_PnP(const Corners& aim_points, const ProjectedCorners& imagePoints, double tvec_z);

} // namespace PnP
