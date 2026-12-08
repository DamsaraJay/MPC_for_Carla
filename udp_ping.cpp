// Step 1, PC side: send 10 text messages to the Jetson and time each echo.
// Start udp_echo on the Jetson first.
//   udp_ping [jetson_ip]      (default 192.168.55.1)

#include <boost/asio.hpp>

#include <chrono>
#include <iostream>
#include <string>

using boost::asio::ip::udp;
using Clock = std::chrono::steady_clock;

int main(int argc, char *argv[]) {
  const std::string jetson_ip = (argc > 1) ? argv[1] : "192.168.55.1";

  try {
    boost::asio::io_context io;                            // every Asio socket needs one
    udp::socket sock(io, udp::endpoint(udp::v4(), 5001));  // our port: replies land here
    const udp::endpoint jetson(boost::asio::ip::make_address(jetson_ip), 5000);

    char buf[2048];
    for (int i = 0; i < 10; ++i) {
      const std::string text = "hello " + std::to_string(i);
      const auto t0 = Clock::now();
      sock.send_to(boost::asio::buffer(text), jetson);

      // Waits until a reply arrives. If it hangs here, replies are not getting
      // through: check the Windows firewall.
      udp::endpoint sender;
      const std::size_t n = sock.receive_from(boost::asio::buffer(buf), sender);
      const double ms = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();

      std::cout << "got \"" << std::string(buf, n) << "\" from " << sender
                << " in " << ms << " ms\n";
    }
  } catch (const std::exception &e) {
    // If udp_echo is not running, Windows reports error 10054
    // ("connection forcibly closed") on the receive.
    std::cerr << "error: " << e.what() << '\n';
    return 1;
  }
  return 0;
}
