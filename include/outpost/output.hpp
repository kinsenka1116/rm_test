#pragma once

#include <filesystem>
#include <fstream>
#include <initializer_list>
#include <map>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

namespace output {

using Cell = std::variant<int, double, std::string>;
using Row = std::map<std::string, Cell>;
using Fields = std::initializer_list<std::string_view>;

inline const Fields headers{
    "frame_id", "time_s", "candidate_id",
    "corner0_u_px", "corner0_v_px", "corner1_u_px", "corner1_v_px",
    "corner2_u_px", "corner2_v_px", "corner3_u_px", "corner3_v_px",
    "center_u_px", "center_v_px", "plate_id", "pnp_valid",
    "tvec_x_m", "tvec_y_m", "tvec_z_m", "reprojection_error_px",
    "used_for_state", "used_for_distance_filter", "distance_raw_m", "distance_filtered_m", "reason",
};

inline const Fields state_headers{
    "frame_id", "time_s", "state_status", "segment_id", "primary_plate_id",
    "rotation_center_x_m", "rotation_center_y_m", "rotation_center_z_m",
    "axis_x", "axis_y", "axis_z", "theta_rad", "omega_rad_s",
};

std::string number(double value);

class CsvWriter {
public:
    CsvWriter(const std::filesystem::path& path, bool with_bom, bool append = false,
              Fields fields = {});
    void writerow(std::initializer_list<Cell> row);
    void writerow(const Row& row);
    void close();

private:
    void write_bom();
    void write_field(std::string_view value);
    void write_cell(const Cell& value);

    std::ofstream file;
    std::vector<std::string> fields;
    bool pending_bom = false;
};

CsvWriter open_csv(const std::filesystem::path& filename, Fields fields);
void Create_csv_observations();

} // namespace output
