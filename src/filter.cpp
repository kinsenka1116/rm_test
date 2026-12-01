#include "outpost/filter.hpp"

#include "outpost/constants.hpp"
#include "outpost/output.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <vector>

RobustDistanceFilter::RobustDistanceFilter(double alpha, double jump_threshold, int confirm_samples,
                                           double confirm_tolerance, double max_gap_s)
    : alpha(alpha), jump_threshold(jump_threshold), confirm_samples(confirm_samples),
      confirm_tolerance(confirm_tolerance), max_gap_s(max_gap_s) {
    reset();
}

void RobustDistanceFilter::reset() {
    value.reset();
    last_time.reset();
    clear_pending();
}

void RobustDistanceFilter::clear_pending() {
    pending_value.reset();
    pending_count = 0;
}

std::optional<double> RobustDistanceFilter::update(double time_s, std::optional<double> observed_m) {
    if (!observed_m) {
        return std::nullopt;
    }
    const double z = *observed_m;
    if (!std::isfinite(z) || z <= 0) {
        return std::nullopt;
    }

    if (!value || time_s - *last_time > max_gap_s) {
        value = z;
        clear_pending();
    } else if (std::abs(z - *value) <= jump_threshold) {
        value = (1 - alpha) * *value + alpha * z;
        clear_pending();
    } else {
        if (!pending_value || std::abs(z - *pending_value) > confirm_tolerance) {
            pending_value = z;
            pending_count = 1;
        } else {
            ++pending_count;
            *pending_value += (z - *pending_value) / pending_count;
        }
        if (pending_count >= confirm_samples) {
            value = z;
            clear_pending();
        }
    }

    last_time = time_s;
    return value;
}

FilterMetrics run_filter_test(const std::string& output_csv, double alpha) {
    struct Sample {
        int n;
        double time_s;
        double reference;
        double observed;
        double filtered;
    };
    RobustDistanceFilter distance_filter(alpha);
    std::vector<Sample> rows;
    rows.reserve(601);

    for (int n = 0; n < 601; ++n) {
        const double t = n / 100.0;
        const double reference = n < 200 ? 2.50 : 3.00;
        double observed = reference + 0.02 * std::sin(6 * Const::pi * t)
                                   + 0.01 * std::sin(34 * Const::pi * t);
        if (n == 150) {
            observed += 0.40;
        }
        const double filtered = distance_filter.update(t, observed).value();
        rows.push_back({n, t, reference, observed, filtered});
    }

    output::CsvWriter csv("./output/" + output_csv, false, false,
                          {"n", "time_s", "reference_m", "observed_m", "filtered_m"});
    for (const auto& row : rows) {
        csv.writerow({row.n, row.time_s, row.reference, row.observed, row.filtered});
    }
    csv.close();

    const auto mae = [&](int lo, int hi, double Sample::* column) {
        double sum = 0;
        for (int n = lo; n <= hi; ++n) {
            sum += std::abs(rows[n].*column - rows[n].reference);
        }
        return sum / (hi - lo + 1);
    };
    std::optional<double> delay;
    for (std::size_t n = 200; n + 2 < rows.size(); ++n) {
        if (std::all_of(rows.begin() + n, rows.begin() + n + 3, [](const Sample& row) {
                return std::abs(row.filtered - 3.00) <= 0.05;
            })) {
            delay = (n - 200) / 100.0;
            break;
        }
    }

    const FilterMetrics metrics{{
        {"stable_0_99_mae_raw", mae(0, 99, &Sample::observed)},
        {"stable_0_99_mae_filtered", mae(0, 99, &Sample::filtered)},
        {"stable_300_399_mae_raw", mae(300, 399, &Sample::observed)},
        {"stable_300_399_mae_filtered", mae(300, 399, &Sample::filtered)},
        {"outlier_error_raw", std::abs(rows[150].observed - rows[150].reference)},
        {"outlier_error_filtered", std::abs(rows[150].filtered - rows[150].reference)},
        {"step_delay_s", delay},
    }};
    for (const auto& [key, value] : metrics) {
        std::cout << key << ": " << (value ? output::number(*value) : "None") << '\n';
    }
    std::cout << "Saved " << rows.size() << " rows to " << output_csv << '\n';
    return metrics;
}
