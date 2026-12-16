#include "zmqtool.hpp"

#include <iostream>

int main(int argc, char **argv) {
  return sdrstream::zmqtool::run(argc, argv, std::cout, std::cerr);
}
