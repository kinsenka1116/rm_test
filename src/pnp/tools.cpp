#include "outpost/pnp/tools.hpp"

#include "outpost/constants.hpp"

#include <algorithm>

namespace PnP {

int check_PnP(const Corners& aim_points, const ProjectedCorners& imagePoints, double tvec_z) {
    const int p = aim_points[1].x - aim_points[0].x;
    const double Z_rough = Const::K(0, 0) * Const::w / p;
    const double delta = std::abs(Z_rough - tvec_z) / std::min(tvec_z, Z_rough);
    if (Get_reprojection_error(aim_points, imagePoints).value() > 5.0) {
        return 2;
    }
    if (tvec_z < 0) {
        return 3;
    }
    if (delta > 10) {
        return 4;
    }
    return 0;
}

} // namespace PnP
