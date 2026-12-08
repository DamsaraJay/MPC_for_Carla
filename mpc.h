// Standalone receding-horizon LTV-MPC demo with qpOASES + Eigen.
// No CARLA needed -- the "plant" is the nonlinear kinematic bicycle simulated here.
//
// Model (same as vehicleDynamics in main.cpp, forward Euler, step Ts):
//   state x = [x, y, theta, v]    position [m], heading [rad], speed [m/s]
//   input u = [delta, a]          steering angle [rad], acceleration [m/s^2]
//     x     += Ts * v * cos(theta)
//     y     += Ts * v * sin(theta)
//     theta += Ts * v / L * tan(delta)
//     v     += Ts * a
//
// The MPC does NOT linearise. Each step the caller passes, for k = 0..N-1,
//   x(k+1) = A_k x(k) + B_k u(k) + c_k
// (c_k is the affine term of a linearisation; pass zeros if you work in
// deviation coordinates). Linearize() below is only a stand-in so the demo runs.
//
// Condensed formulation, U = [u(0); ...; u(N-1)] are the only QP variables:
//   X = X_free + Gamma U        X_free = response to x0 and c_k with U = 0
//   H = 2 (Gamma' Qbar Gamma + Rbar)
//   g = 2 Gamma' Qbar (X_free - X_ref)
// H changes with the model every step -> qpOASES::SQProblem.
// Constraints:
//   u_min <= u(k) <= u_max                       -> bounds (lb, ub)
//   |u(k) - u(k-1)| <= du_max                    -> A U, constant matrix
#pragma once

#include <qpOASES.hpp>
#include <Eigen/Dense>
#include <vector>

namespace mpc {

// qpOASES reads matrices row by row; Eigen defaults to column by column.
using MatRM = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;

// Dynamic-size Eigen types in std::vector: fixed-size ones (Matrix4d, ...)
// would need Eigen::aligned_allocator under C++14.
using MatSeq = std::vector<Eigen::MatrixXd>;
using VecSeq = std::vector<Eigen::VectorXd>;

constexpr int kNx = 4;  // x, y, theta, v
constexpr int kNu = 2;  // delta, a

struct MpcParams {
  double dt = 0.05;  // [s] matches hello_carla's fixed delta
  double L = 2.9;    // [m] wheelbase (Tesla Model 3 ~2.88)
  int N = 50;        //     horizon: 20 * 0.05 = 1 s look-ahead

  // state weights   x     y     theta  v
  Eigen::Vector4d q{1.0, 2.0, 2.0, 1.0};
  double terminal_scale = 10.0;  // last state weighted q * this
  // input weights   delta  a
  Eigen::Vector2d r{5.0, 0.1};

  Eigen::Vector2d u_min{-0.5, -3.0};   // [rad, m/s^2]
  Eigen::Vector2d u_max{0.5, 2.0};
  Eigen::Vector2d du_max{0.05, 0.2};   // max change per step
};

class LtvMpc {
 public:
  explicit LtvMpc(const MpcParams &p);

  // One receding-horizon step.
  //   x0     current state [x, y, theta, v]
  //   x_ref  stacked reference for x(1)..x(N), size 4N
  //   A,B,c  linearised model for k = 0..N-1 (sizes 4x4, 4x2, 4)
  //   u_prev input applied last step (for the rate limit)
  // Returns u(0); on solver failure returns u_prev.
  Eigen::Vector2d Solve(const Eigen::Vector4d &x0, const Eigen::VectorXd &x_ref,
                        const MatSeq &A, const MatSeq &B, const VecSeq &c,
                        const Eigen::Vector2d &u_prev, int *iterations = nullptr);

  // Full optimal input sequence of the last successful solve, size 2N.
  // Useful as the nominal input for the next linearisation (shifted by one).
  const Eigen::VectorXd &Solution() const { return U_; }
  int Horizon() const { return N_; }

 private:
  // X = X_free + Gamma U for the time-varying model
  //   x(k+1) = A_k x(k) + B_k u(k) + c_k.
  // Block (i, j) of Gamma (state x(i+1), input u(j)) is
  //   A_i A_(i-1) ... A_(j+1) B_j   for j <= i,   0 for j > i.
  void BuildPrediction(const Eigen::Vector4d &x0, const MatSeq &A,
                       const MatSeq &B, const VecSeq &c);
                       

  MpcParams p_;
  int N_;
  int nU_;
  Eigen::VectorXd qbar_, rbar_;
  Eigen::MatrixXd Gamma_;
  Eigen::VectorXd X_free_;
  MatRM H_, A_;
  Eigen::VectorXd g_, lb_, ub_, lbA_, ubA_, U_;
  qpOASES::SQProblem qp_;
  bool initialised_ = false;


};


}  // namespace
