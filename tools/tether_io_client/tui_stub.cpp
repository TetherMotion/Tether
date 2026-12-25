/**
 * @file tui_stub.cpp
 * @brief runTui() fallback for builds without tether_terminal_ui.
 */
#include "client_session.hpp"

#include <cstdio>

namespace tether::io::client {

int runTui(IoSession& session) {
    (void)session;
    std::fprintf(stderr,
                 "tui requires tether_terminal_ui (build with "
                 "-DTETHER_BUILD_TERMINAL_UI=ON)\n");
    return 1;
}

} // namespace tether::io::client
