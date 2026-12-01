#include "outpost/fitting.hpp"

#include "outpost/constants.hpp"
#include "outpost/tools.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <numeric>
#include <stdexcept>

namespace fitting {
namespace {

bool finite_vector(const cv::Vec3d& vector) {
    return std::all_of(std::begin(vector.val), std::end(vector.val),
                       [](double value) { return std::isfinite(value); });
}

cv::Mat_<double> least_squares(const cv::Mat_<double>& design, const cv::Mat_<double>& rhs) {
    cv::Mat_<double> singular, left, right_t;
    cv::SVD::compute(design, singular, left, right_t);
    const double cutoff = std::numeric_limits<double>::epsilon()
                        * std::max(design.rows, design.cols) * singular(0);
    cv::Mat_<double> coefficients = left.t() * rhs;
    for (int i = 0; i < singular.rows; ++i) {
        coefficients(i) = singular(i) > cutoff ? coefficients(i) / singular(i) : 0;
    }
    return right_t.t() * coefficients;
}

} // namespace

void model::add_data(double time_s, const cv::Vec3d& coordinate) {
    data_time[pointer].push_back(time_s);
    data[pointer].push_back(coordinate);
}

void model::swap_aim() {
    pointer = (pointer + 1) % 3;
    data_time[pointer].clear();
    data[pointer].clear();
}

Circle model::fit_circle_fixed_radius(const std::vector<cv::Vec3d>& points, double R) const {
    if (points.size() < 3) {
        throw std::invalid_argument("data 至少需要 3 个三维点");
    }
    if (!std::isfinite(R) || R <= 0 || !std::all_of(points.begin(), points.end(), finite_vector)) {
        throw std::invalid_argument("坐标必须有限，R 必须是有限正数");
    }

    // 以点集重心为原点，以 R 为长度单位，拟合圆的半径恒为 1。
    const int count = static_cast<int>(points.size());
    std::vector<cv::Vec3d> offsets;
    offsets.reserve(points.size());
    cv::Vec3d mean_offset{};
    for (const cv::Vec3d& point : points) {
        offsets.push_back(point - points.front());
        mean_offset += offsets.back();
    }
    mean_offset /= count;
    const cv::Vec3d origin = points.front() + mean_offset;

    cv::Mat_<double> q(count, 3);
    for (int i = 0; i < count; ++i) {
        for (int j = 0; j < 3; ++j) {
            q(i, j) = (offsets[i][j] - mean_offset[j]) / R;
        }
    }
    cv::Mat_<double> singular, left, right_t;
    cv::SVD::compute(q, singular, left, right_t);
    if (singular(1) <= std::numeric_limits<double>::epsilon() * count * singular(0)) {
        throw std::invalid_argument("点重合或共线，无法唯一确定圆平面");
    }

    // 初始平面上的圆心估计只用于生成初始相位。
    const cv::Mat_<double> xy = q * right_t.rowRange(0, 2).t();
    cv::Mat_<double> sq(count, 1);
    for (int i = 0; i < count; ++i) {
        sq(i) = xy(i, 0) * xy(i, 0) + xy(i, 1) * xy(i, 1);
    }
    const double sq_mean = cv::mean(sq)[0];
    const cv::Mat_<double> centered_sq = sq - sq_mean;
    const cv::Mat_<double> inward_fit = least_squares(xy, centered_sq);
    cv::Vec2d inward{inward_fit(0), inward_fit(1)};
    const double length = cv::norm(inward);
    inward = length > 0 ? inward / length : cv::Vec2d(0, 1);
    const cv::Vec2d perpendicular{-inward[1], inward[0]};
    const double distance = std::sqrt(std::max(0.0, 1 - sq_mean));

    const cv::Mat_<double> q_transpose = q.t();
    double best_cost = std::numeric_limits<double>::infinity();
    Circle best{};
    for (double sign : {1.0, -1.0}) {
        std::vector<double> theta(count);
        for (int i = 0; i < count; ++i) {
            const cv::Vec2d point{xy(i, 0), xy(i, 1)};
            theta[i] = std::atan2(point.dot(perpendicular), distance - sign * point.dot(inward));
        }

        double last_cost = std::numeric_limits<double>::infinity();
        cv::Mat_<double> centered(count, 2);
        std::vector<double> next_theta(count);
        for (int iteration = 0; iteration < 300; ++iteration) {
            cv::Vec2d template_mean{};
            for (int i = 0; i < count; ++i) {
                // 保留短弧小角度下 cos(theta) - 1 的计算精度。
                const double sine_half = std::sin(theta[i] / 2);
                centered(i, 0) = -2 * (sine_half * sine_half);
                centered(i, 1) = std::sin(theta[i]);
                template_mean += cv::Vec2d(centered(i, 0), centered(i, 1));
            }
            template_mean /= count;
            for (int i = 0; i < count; ++i) {
                centered(i, 0) -= template_mean[0];
                centered(i, 1) -= template_mean[1];
            }

            // 固定相位求圆平面的基底，再取该圆周上离各点最近的相位。
            const cv::Mat_<double> product = q_transpose * centered;
            cv::SVD::compute(product, singular, left, right_t);
            const cv::Mat_<double> basis = left * right_t;
            const cv::Vec2d mean_radial = template_mean + cv::Vec2d(1, 0);
            const cv::Mat_<double> error = q - centered * basis.t();
            const double cost = cv::norm(error, cv::NORM_L2SQR);

            const cv::Mat_<double> in_plane = q * basis;
            double phase_step = 0;
            for (int i = 0; i < count; ++i) {
                next_theta[i] = std::atan2(in_plane(i, 1) + mean_radial[1],
                                           in_plane(i, 0) + mean_radial[0]);
                const double delta = next_theta[i] - theta[i];
                phase_step = std::max(phase_step, std::abs(std::atan2(std::sin(delta), std::cos(delta))));
            }
            if (phase_step < 1e-12 || std::abs(last_cost - cost) <= 1e-13 * cost) {
                if (cost < best_cost) {
                    const cv::Vec3d radial{basis(0, 0), basis(1, 0), basis(2, 0)};
                    const cv::Vec3d tangential{basis(0, 1), basis(1, 1), basis(2, 1)};
                    const cv::Vec3d center = origin - R * (radial * mean_radial[0] + tangential * mean_radial[1]);
                    cv::Vec3d normal = radial.cross(tangential);
                    normal /= cv::norm(normal);
                    const auto largest = std::max_element(std::begin(normal.val), std::end(normal.val),
                        [](double x, double y) { return std::abs(x) < std::abs(y); });
                    if (*largest < 0) {
                        normal = -normal;
                    }
                    best_cost = cost;
                    best = {center, R, normal};
                }
                break;
            }
            theta.swap(next_theta);
            last_cost = cost;
        }
    }

    if (best_cost == std::numeric_limits<double>::infinity()) {
        throw std::runtime_error("圆拟合未收敛");
    }
    return best;
}

cv::Vec3d model::fit_parallel_direction(const std::vector<cv::Vec3d>& vectors) const {
    if (vectors.empty()) {
        throw std::invalid_argument("vectors 必须是形状为 (N, 3) 的非空数组");
    }
    if (!std::all_of(vectors.begin(), vectors.end(), finite_vector)) {
        throw std::invalid_argument("向量分量必须是有限实数");
    }

    const int count = static_cast<int>(vectors.size());
    cv::Mat_<double> unit_vectors(count, 3);
    for (int i = 0; i < count; ++i) {
        const auto& vector = vectors[i];
        const double scale = std::max({std::abs(vector[0]), std::abs(vector[1]), std::abs(vector[2])});
        if (scale == 0) {
            throw std::invalid_argument("零向量没有方向");
        }
        const cv::Vec3d scaled(vector[0] / scale, vector[1] / scale, vector[2] / scale);
        const double norm = cv::norm(scaled);
        for (int j = 0; j < 3; ++j) {
            unit_vectors(i, j) = scaled[j] / norm;
        }
    }

    const cv::Mat_<double> covariance = unit_vectors.t() * unit_vectors;
    cv::Mat_<double> eigenvalues, eigenvectors;
    if (!cv::eigen(covariance, eigenvalues, eigenvectors)) {
        throw std::runtime_error("旋转轴特征值求解失败");
    }
    cv::Vec3d direction{eigenvectors(0, 0), eigenvectors(0, 1), eigenvectors(0, 2)};
    const cv::Mat_<double> projections = unit_vectors * eigenvectors.row(0).t();
    int same = 0;
    int opposite = 0;
    for (double projection : projections) {
        same += projection > 0;
        opposite += projection < 0;
    }
    if (opposite > same || (opposite == same && projections(0) < 0)) {
        direction = -direction;
    }
    return direction;
}

int model::find_middle_point(const cv::Vec3d& a, const cv::Vec3d& b, const cv::Vec3d& c) const {
    const std::array<double, 3> errors{
        cv::norm(a - (b + c) / 2),
        cv::norm(b - (a + c) / 2),
        cv::norm(c - (a + b) / 2),
    };
    return static_cast<int>(std::min_element(errors.begin(), errors.end()) - errors.begin());
}

std::pair<double, double> model::fit_line(const std::vector<double>& x, const std::vector<double>& y) const {
    if (x.size() != y.size() || x.size() < 2) {
        throw std::invalid_argument("两个列表必须是一维、等长的，且至少包含两个点");
    }
    const auto finite = [](double value) { return std::isfinite(value); };
    if (!std::all_of(x.begin(), x.end(), finite) || !std::all_of(y.begin(), y.end(), finite)) {
        throw std::invalid_argument("坐标必须是有限数值");
    }

    const int count = static_cast<int>(x.size());
    std::vector<int> order(count);
    std::iota(order.begin(), order.end(), 0);
    std::stable_sort(order.begin(), order.end(), [&](int first, int second) { return x[first] < x[second]; });
    const double x0 = x[order.front()];
    if (x0 == x[order.back()]) {
        throw std::invalid_argument("所有 x 坐标相同，无法确定斜率");
    }

    cv::Mat_<double> phase(count, 1);
    phase(0) = y[order.front()];
    double correction = 0;
    for (int i = 1; i < count; ++i) {
        const double delta = y[order[i]] - y[order[i - 1]];
        double wrapped = tools::normalize_angle(delta);
        if (wrapped == -Const::pi && delta > 0) {
            wrapped = Const::pi;
        }
        if (std::abs(delta) >= Const::pi) {
            correction += wrapped - delta;
        }
        phase(i) = y[order[i]] + correction;
    }

    // 对齐 np.polyfit 的一次 Vandermonde 矩阵和列缩放。
    cv::Mat_<double> design(count, 2);
    for (int i = 0; i < count; ++i) {
        design(i, 0) = x[order[i]] - x0;
        design(i, 1) = 1;
    }
    const double x_scale = cv::norm(design.col(0));
    const double ones_scale = std::sqrt(static_cast<double>(count));
    for (int i = 0; i < count; ++i) {
        design(i, 0) /= x_scale;
        design(i, 1) /= ones_scale;
    }
    const cv::Mat_<double> coefficients = least_squares(design, phase);
    const double k = coefficients(0) / x_scale;
    const double b = coefficients(1) / ones_scale - k * x0;
    return {k, b};
}

void model::update_e0_e90() {
    const double a_squared = a.dot(a);
    if (a_squared == 0) {
        throw std::invalid_argument("旋转轴 self.a 不能是零向量");
    }

    cv::Vec3d ref(1, 0, 0);
    cv::Vec3d projected = ref - (ref.dot(a) / a_squared) * a;
    if (cv::norm(projected) < 1e-6) {
        ref = cv::Vec3d(0, 0, 1);
        projected = ref - (ref.dot(a) / a_squared) * a;
    }
    e0 = projected / cv::norm(projected);
    e90 = a.cross(e0);
}

double model::Get_theta_mid(double t) const {
    return tools::normalize_angle(omega * t + theta0);
}

cv::Vec3d model::Predict_position(std::string_view plate, double t) const {
    const double theta_mid = Get_theta_mid(t);
    double h_i = 0;
    double delta_i = 0;
    if (plate == "minus") {
        h_i = -Const::interval;
        delta_i = mode * 2 * Const::pi / 3;
    } else if (plate == "plus") {
        h_i = Const::interval;
        delta_i = mode * 2 * Const::pi / 3 * (-1);
    } else if (plate != "middle") {
        throw std::invalid_argument("Unknown plate");
    }
    return C + h_i * a + Const::R * (e0 * std::cos(theta_mid + delta_i) + e90 * std::sin(theta_mid + delta_i));
}

void model::chose_model() {
    const auto rmse = [this] {
        double sum = 0;
        std::size_t count = 0;
        const std::array<std::pair<int, std::string_view>, 2> plates{{{minus_id, "minus"}, {plus_id, "plus"}}};
        for (auto [i, plate] : plates) {
            const auto& points = data.at(i);
            const auto& times = data_time.at(i);
            for (std::size_t j = 0; j < points.size(); ++j) {
                const cv::Vec3d residual = points[j] - Predict_position(plate, times.at(j));
                sum += residual.dot(residual);
                ++count;
            }
        }
        if (count == 0) {
            throw std::invalid_argument("没有用于计算 RMSE 的数据");
        }
        return std::sqrt(sum / static_cast<double>(count));
    };

    mode = 1;
    const double RMSE_1 = rmse();
    mode = -1;
    const double RMSE_2 = rmse();
    if (RMSE_1 < RMSE_2 && RMSE_1 <= 0.9 * RMSE_2) {
        status = true;
        mode = 1;
    } else if (RMSE_2 < RMSE_1 && RMSE_2 <= 0.9 * RMSE_1) {
        status = true;
        mode = -1;
    } else {
        status = false;
    }
}

std::pair<double, double> model::get_omega_theta0(std::string_view plate) const {
    int id = mid_id;
    cv::Vec3d center = C;
    if (plate == "plus") {
        id = plus_id;
        center = C + a * Const::interval;
    } else if (plate == "minus") {
        id = minus_id;
        center = C - a * Const::interval;
    } else if (plate != "mid") {
        throw std::invalid_argument("Unknown plate");
    }

    const double front_depth = center[2] - Const::R;
    const int front_sign = e90[2] < 0 ? 1 : -1;
    const auto& points = data.at(id);
    std::vector<double> angles;
    angles.reserve(points.size());
    for (const cv::Vec3d& point : points) {
        const cv::Vec3d front_point = point * (front_depth / point[2]);
        const double cos_theta = (front_point - center).dot(e0) / Const::R;
        angles.push_back(front_sign * std::acos(std::clamp(cos_theta, -1.0, 1.0)));
    }
    return fit_line(data_time.at(id), angles);
}

void model::start() {
    for (const auto& points : data) {
        aims.push_back(fit_circle_fixed_radius(points, Const::R));
    }
    // 跟踪期间沿用最初三次圆拟合得到的圆心和法向量。
    const std::array<cv::Vec3d, 3> centers{aims[0].center, aims[1].center, aims[2].center};
    C = (centers[0] + centers[1] + centers[2]) / 3;
    a = fit_parallel_direction({aims[0].normal, aims[1].normal, aims[2].normal});
    for (double component : {a[1], a[0], a[2]}) {
        if (std::abs(component) > 1e-6) {
            if (component > 0) {
                a = -a;
            }
            break;
        }
    }

    std::array<double, 3> heights{};
    for (int i = 0; i < 3; ++i) {
        heights[i] = (centers[i] - C).dot(a);
    }
    std::array<int, 3> order{0, 1, 2};
    std::stable_sort(order.begin(), order.end(), [&](int first, int second) {
        return heights[first] < heights[second];
    });
    minus_id = order[0];
    mid_id = order[1];
    plus_id = order[2];
    update_e0_e90();

    const auto mid = get_omega_theta0("mid");
    theta0 = mid.second;
    const double omega_plus = get_omega_theta0("plus").first;
    const double omega_minus = get_omega_theta0("minus").first;
    omega = (mid.first + omega_minus + omega_plus) / 3;
    chose_model();
}

std::string_view model::Get_plate_id(double time_s, const cv::Vec3d& coordinate,
                                     const cv::Vec3d&, const cv::Vec3d&) const {
    if (!status) {
        return "unknow";
    }

    const cv::Vec3d mid_residual = Predict_position("middle", time_s) - coordinate;
    const cv::Vec3d plus_residual = Predict_position("plus", time_s) - coordinate;
    const cv::Vec3d minus_residual = Predict_position("minus", time_s) - coordinate;
    const double mid_dist = mid_residual.dot(mid_residual);
    const double plus_dist = plus_residual.dot(plus_residual);
    const double minus_dist = minus_residual.dot(minus_residual);
    const double min_dist = std::min({mid_dist, plus_dist, minus_dist});
    if (min_dist == mid_dist) {
        return "mid";
    }
    if (min_dist == plus_dist) {
        return "plus";
    }
    if (min_dist == minus_dist) {
        return "minus";
    }
    return {};
}

} // namespace fitting
