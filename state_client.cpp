// Step 2, PC side: send 10 StateMsgs with known test values and check that
// the replies come back right. Start state_server on the Jetson first.
//   state_client [jetson_ip]      (default 192.168.55.1)

#include <boost/asio.hpp>

#include <chrono>
#include <cstring>
#include <iostream>
#include <string>

#include "hil_msgs.h"

using boost::asio::ip::udp;
using Clock = std::chrono::steady_clock;

int main(int argc, char *argv[]) {
  const std::string jetson_ip = (argc > 1) ? argv[1] : "192.168.55.1";

  try {
    boost::asio::io_context io;
    udp::socket sock(io, udp::endpoint(udp::v4(), 5001));
    const udp::endpoint jetson(boost::asio::ip::make_address(jetson_ip), 5000);

    for (std::uint32_t seq = 0; seq < 10; ++seq) {
      // Test values you can recognise on the Jetson's screen.
      StateMsg state{};  // {} sets every field to zero first
      state.magic = kStateMagic;
      state.seq = seq;
      state.x[0] = 1.0 + seq;  // changes with every message
      state.x[1] = 2.0;
      state.x[2] = 3.0;
      state.x[3] = 4.0;
      state.u_applied[0] = 0.1;
      state.u_applied[1] = -0.2;
      for (int i = 0; i < 4 * kHorizon; ++i) state.ref[i] = i;

      const auto t0 = Clock::now();
      sock.send_to(boost::asio::buffer(&state, sizeof(state)), jetson);

      char buf[2048];
      udp::endpoint sender;
      const std::size_t n = sock.receive_from(boost::asio::buffer(buf), sender);
      const double ms = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();

      // Never trust bytes from the network: check the size before copying.
      CommandMsg cmd;
      if (n != sizeof(cmd)) {
        std::cout << "seq " << seq << ": reply has " << n << " bytes, expected "
                  << sizeof(cmd) << '\n';
        continue;
      }
      // memcpy, not a pointer cast: buf is not guaranteed to be aligned for doubles.
      std::memcpy(&cmd, buf, sizeof(cmd));

      // The server sends x[0] and x[1] back as u: check they survived the trip.
      const bool ok = cmd.magic == kCommandMagic && cmd.seq == seq &&
                      cmd.u[0] == state.x[0] && cmd.u[1] == state.x[1];
      std::cout << "seq " << seq << ": " << (ok ? "OK" : "WRONG") << "  u = "
                << cmd.u[0] << ' ' << cmd.u[1] << "  (" << ms << " ms)\n";
    }

    // The server must not mistake other data for a StateMsg.
    sock.send_to(boost::asio::buffer(std::string("not a StateMsg")), jetson);
    std::cout << "sent a text message: the Jetson should print 'rejected'\n";
  } catch (const std::exception &e) {
    std::cerr << "error: " << e.what() << '\n';
    return 1;
  }
  return 0;
}
