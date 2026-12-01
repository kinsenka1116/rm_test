#include "outpost/input.hpp"

#include <opencv2/imgcodecs.hpp>

#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <string_view>

cv::Mat Input_image(const std::string& image_path) {
    return cv::imread(image_path);
}

cv::Mat Input_image(int argc, const char* const argv[]) {
    std::string image_path = "./input/img.png";
    constexpr std::string_view image_option = "--image_path";
    for (int i = 1; i < argc; ++i) {
        const std::string_view argument = argv[i];
        if (argument == "-h" || argument == "--help") {
            std::cout << "usage: " << argv[0] << " [-h] [--image_path IMAGE_PATH]\n";
            std::exit(0);
        }
        const auto equals = argument.find('=');
        const auto option = argument.substr(0, equals);
        if (option.size() <= 2 || image_option.substr(0, option.size()) != option) {
            throw std::invalid_argument("unrecognized argument " + std::string(argument));
        }
        if (equals != std::string_view::npos) {
            image_path = argument.substr(equals + 1);
        } else {
            if (i + 1 == argc || std::string_view(argv[i + 1]).substr(0, 2) == "--") {
                throw std::invalid_argument("--image_path requires an argument");
            }
            image_path = argv[++i];
        }
    }
    return Input_image(image_path);
}
