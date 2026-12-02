#pragma once

#include <array>
#include <optional>
#include <string>
#include <string_view>
#include <utility>

class RobustDistanceFilter {
public:
    RobustDistanceFilter(double alpha = 0.1, double jump_threshold = 0.12,
                         int confirm_samples = 3, double confirm_tolerance = 0.08,
                         double max_gap_s = 0.5);
    void reset();
    std::optional<double> update(double time_s, std::optional<double> observed_m);

private:
    void clear_pending();

    double alpha;
    double jump_threshold;
    int confirm_samples;
    double confirm_tolerance;
    double max_gap_s;
    std::optional<double> value;
    std::optional<double> last_time;
    std::optional<double> pending_value;
    int pending_count;
};

using FilterMetrics = std::array<std::pair<std::string_view, std::optional<double>>, 7>;

FilterMetrics run_filter_test(const std::string& output_csv = "filter_test.csv", double alpha = 0.10);
