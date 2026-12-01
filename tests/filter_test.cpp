#include "outpost/filter.hpp"

#include <exception>
#include <iostream>

int main() {
    try {
        run_filter_test("filter_test.csv", 0.1);
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
