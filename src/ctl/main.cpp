#include "ctl.hpp"

#include <csignal>
#include <iostream>
#include <thread>
#include <unistd.h>

int main(int argc, char **argv) {
  sigset_t signals;
  sigemptyset(&signals);
  sigaddset(&signals, SIGINT);
  sigaddset(&signals, SIGTERM);
  pthread_sigmask(SIG_BLOCK, &signals, nullptr);
  // The first signal asks the command to finish; a second one exits.
  std::thread([signals] {
    int sig = 0;
    sigwait(&signals, &sig);
    sdrstream::ctl::request_stop();
    sigwait(&signals, &sig);
    _exit(130);
  }).detach();
  return sdrstream::ctl::run(argc, argv, std::cout, std::cerr);
}
