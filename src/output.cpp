#include "outpost/output.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <stdexcept>

namespace output {

std::string number(double value) {
    if (std::isnan(value)) {
        return "nan";
    }

    char buffer[64];
    const auto scientific = std::to_chars(buffer, buffer + sizeof buffer, value, std::chars_format::scientific);
    const char* marker = std::find(buffer, scientific.ptr, 'e');
    if (marker == scientific.ptr) {
        return {buffer, scientific.ptr};
    }

    int exponent = 0;
    std::from_chars(marker + 2, scientific.ptr, exponent);
    if (marker[1] == '-') {
        exponent = -exponent;
    }
    if (exponent < -4 || exponent >= 16) {
        return {buffer, scientific.ptr};
    }

    const auto fixed = std::to_chars(buffer, buffer + sizeof buffer, value, std::chars_format::fixed);
    std::string value_text(buffer, fixed.ptr);
    if (value_text.find('.') == std::string::npos) {
        value_text += ".0";
    }
    return value_text;
}

CsvWriter::CsvWriter(const std::filesystem::path& path, bool with_bom, bool append, Fields fields)
    : file(path, std::ios::binary | (append ? std::ios::app : std::ios::trunc)),
      fields(fields.begin(), fields.end()) {
    if (!file) {
        throw std::runtime_error("Could not open CSV file " + path.string());
    }
    file.exceptions(std::ios::badbit | std::ios::failbit);

    pending_bom = with_bom && (!append || std::filesystem::file_size(path) == 0);
    if (fields.size() != 0) {
        write_bom();
        const char* separator = "";
        for (std::string_view field : fields) {
            file << separator;
            write_field(field);
            separator = ",";
        }
        file << "\r\n";
    }
}

void CsvWriter::write_bom() {
    if (pending_bom) {
        file.write("\xEF\xBB\xBF", 3);
        pending_bom = false;
    }
}

void CsvWriter::write_field(std::string_view value) {
    if (value.find_first_of(",\"\r\n") == std::string_view::npos) {
        file << value;
        return;
    }
    file.put('"');
    for (char ch : value) {
        if (ch == '"') {
            file.put('"');
        }
        file.put(ch);
    }
    file.put('"');
}

void CsvWriter::write_cell(const Cell& value) {
    if (const auto* integer = std::get_if<int>(&value)) {
        file << *integer;
    } else if (const auto* numeric = std::get_if<double>(&value)) {
        file << number(*numeric);
    } else {
        write_field(std::get<std::string>(value));
    }
}

void CsvWriter::writerow(std::initializer_list<Cell> row) {
    write_bom();
    const char* separator = "";
    for (const auto& value : row) {
        file << separator;
        write_cell(value);
        separator = ",";
    }
    file << "\r\n";
}

void CsvWriter::writerow(const Row& row) {
    write_bom();
    const char* separator = "";
    for (const std::string& field : fields) {
        file << separator;
        const auto value = row.find(field);
        if (value != row.end()) {
            write_cell(value->second);
        }
        separator = ",";
    }
    file << "\r\n";
}

void CsvWriter::close() {
    file.close();
}

CsvWriter open_csv(const std::filesystem::path& filename, Fields fields) {
    const auto path = std::filesystem::path("output") / filename;
    std::filesystem::create_directory(path.parent_path());
    return CsvWriter(path, true, false, fields);
}

void Create_csv_observations() {
    CsvWriter csv("output/data.csv", true, false, headers);
    csv.close();
}

} // namespace output
