// Messages between the CARLA PC and the Jetson. Both programs include this
// same file, so both agree on exactly what every byte means.
//
// Rules for anything sent over the network:
//   * only plain numbers and fixed-size arrays. No Eigen::VectorXd,
//     std::vector or std::string: they hold a pointer, not the numbers.
//   * fixed-width types (uint32_t, double). "long" is 4 bytes on Windows
//     but 8 on the Jetson.
#pragma once

#include <cstdint>

constexpr int kHorizon = 50;  // must match MpcParams::N

constexpr std::uint32_t kStateMagic = 1001;    // first field of every StateMsg
constexpr std::uint32_t kCommandMagic = 1002;  // first field of every CommandMsg

// PC -> Jetson, once per step.
struct StateMsg {
  std::uint32_t magic;       // kStateMagic
  std::uint32_t seq;         // step number
  double x[4];               // x [m], y [m], theta [rad], v [m/s]
  double u_applied[2];       // delta [rad], a [m/s^2] applied last step
  double ref[4 * kHorizon];  // reference x(1)..x(N), 4 numbers per step
};

// Jetson -> PC, one reply per StateMsg.
struct CommandMsg {
  std::uint32_t magic;  // kCommandMagic
  std::uint32_t seq;    // seq of the StateMsg this answers
  double u[2];          // delta [rad], a [m/s^2]
};

// If a compiler ever added hidden padding, the build fails here instead of
// the two machines silently reading different bytes.
static_assert(sizeof(StateMsg) == 4 + 4 + 8 * (4 + 2 + 4 * kHorizon), "StateMsg has padding");
static_assert(sizeof(CommandMsg) == 4 + 4 + 8 * 2, "CommandMsg has padding");
