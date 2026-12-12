#include "simulation/world.hpp"
#include <cstdlib>
#include <iostream>
int main(int argc, char **argv) try {
    const char *map = std::getenv("VD_MAP");
    auto w = vd::loadMap(map ? map : "cedar", argc > 1 ? std::stoi(argv[1]) : 41, argc > 2);
    vd::Traffic validation(w);
    vd::writeWorld(std::cout, w);
    return 0;
} catch (const std::exception &e) {
    std::cerr << "Cannot generate map: " << e.what() << '\n';
    return 1;
}
