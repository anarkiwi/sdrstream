#pragma once

#include <chrono>
#include <iosfwd>

namespace sdrstream::ctl {

// Run sdrstreamctl with the given arguments; returns the exit status.
int run(int argc, const char *const *argv, std::ostream &out,
        std::ostream &err);

// Ask a running command to finish (Ctrl-C). Commands that run until
// stopped return, others abandon what they are waiting for.
void request_stop();
void reset_stop();
bool stop_requested();
// True if stop was requested within the timeout.
bool wait_stop(std::chrono::milliseconds timeout);

} // namespace sdrstream::ctl
