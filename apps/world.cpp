#include "simulation/world.hpp"
#include <iostream>
int main(int argc,char**argv){vd::writeWorld(std::cout,vd::valley(argc>1?std::stoi(argv[1]):41,argc>2));}
