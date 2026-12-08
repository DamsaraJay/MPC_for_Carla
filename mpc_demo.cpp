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

#include <qpOASES.hpp>
#include <Eigen/Dense>

#include <cmath>
#include <iomanip>
#include <iostream>
#include <vector>

namespace {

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
  int N = 20;        //     horizon: 20 * 0.05 = 1 s look-ahead

  // state weights   x     y     theta  v
  Eigen::Vector4d q{1.0, 10.0, 5.0, 1.0};
  double terminal_scale = 10.0;  // last state weighted q * this
  // input weights   delta  a
  Eigen::Vector2d r{1.0, 0.1};

  Eigen::Vector2d u_min{-0.5, -3.0};   // [rad, m/s^2]
  Eigen::Vector2d u_max{0.5, 2.0};
  Eigen::Vector2d du_max{0.05, 0.2};   // max change per step
};

class LtvMpc {
 public:
  explicit LtvMpc(const MpcParams &p)
      : p_(p), N_(p.N), nU_(kNu * p.N), qp_(kNu * p.N, kNu * p.N) {
    // ---- weights (diagonal, stored as vectors)
    qbar_ = Eigen::VectorXd(kNx * N_);
    for (int k = 0; k < N_; ++k) qbar_.segment(k * kNx, kNx) = p.q;
    qbar_.tail(kNx) *= p.terminal_scale;
    rbar_ = Eigen::VectorXd(nU_);
    for (int k = 0; k < N_; ++k) rbar_.segment(k * kNu, kNu) = p.r;

    // ---- rate constraints: block row 0 is u(0) (vs u_prev via lbA/ubA),
    //      block row k is u(k) - u(k-1). Independent of the model: constant.
    A_ = MatRM::Zero(nU_, nU_);
    for (int k = 0; k < N_; ++k) {
      A_.block(k * kNu, k * kNu, kNu, kNu).setIdentity();
      if (k > 0) A_.block(k * kNu, (k - 1) * kNu, kNu, kNu) = -Eigen::Matrix2d::Identity();
    }

    // ---- bounds
    lb_ = Eigen::VectorXd(nU_);
    ub_ = Eigen::VectorXd(nU_);
    lbA_ = Eigen::VectorXd(nU_);
    ubA_ = Eigen::VectorXd(nU_);
    for (int k = 0; k < N_; ++k) {
      lb_.segment(k * kNu, kNu) = p.u_min;
      ub_.segment(k * kNu, kNu) = p.u_max;
      lbA_.segment(k * kNu, kNu) = -p.du_max;
      ubA_.segment(k * kNu, kNu) = p.du_max;
    }

    Gamma_ = Eigen::MatrixXd::Zero(kNx * N_, nU_);
    X_free_ = Eigen::VectorXd(kNx * N_);
    H_ = MatRM(nU_, nU_);
    g_ = Eigen::VectorXd(nU_);
    U_ = Eigen::VectorXd::Zero(nU_);

    qpOASES::Options opts;
    opts.setToMPC();
    opts.printLevel = qpOASES::PL_NONE;
    qp_.setOptions(opts);
  }

  // One receding-horizon step.
  //   x0     current state [x, y, theta, v]
  //   x_ref  stacked reference for x(1)..x(N), size 4N
  //   A,B,c  linearised model for k = 0..N-1 (sizes 4x4, 4x2, 4)
  //   u_prev input applied last step (for the rate limit)
  // Returns u(0); on solver failure returns u_prev.
  Eigen::Vector2d Solve(const Eigen::Vector4d &x0, const Eigen::VectorXd &x_ref,
                        const MatSeq &A, const MatSeq &B, const VecSeq &c,
                        const Eigen::Vector2d &u_prev, int *iterations = nullptr) {
    BuildPrediction(x0, A, B, c);

    // H = 2 (Gamma' Qbar Gamma + Rbar),  g = 2 Gamma' Qbar (X_free - X_ref)
    // Qbar is diagonal: scale Gamma's rows instead of forming a 4N x 4N matrix.
    const Eigen::MatrixXd QG = qbar_.asDiagonal() * Gamma_;
    H_ = 2.0 * (Gamma_.transpose() * QG);
    H_.diagonal() += 2.0 * rbar_;
    H_ = 0.5 * (H_ + H_.transpose()).eval();  // remove round-off asymmetry
    g_ = 2.0 * QG.transpose() * (X_free_ - x_ref);

    lbA_.head(kNu) = u_prev - p_.du_max;
    ubA_.head(kNu) = u_prev + p_.du_max;

    qpOASES::int_t nWSR = 200;  // in: iteration limit, out: iterations used
    qpOASES::returnValue rv;
    if (!initialised_) {
      // H_ and A_ are shallow-copied by qpOASES: they are members, so they
      // outlive qp_'s use of them.
      rv = qp_.init(H_.data(), g_.data(), A_.data(), lb_.data(), ub_.data(),
                    lbA_.data(), ubA_.data(), nWSR);
      initialised_ = (rv == qpOASES::SUCCESSFUL_RETURN);
    } else {
      rv = qp_.hotstart(H_.data(), g_.data(), A_.data(), lb_.data(), ub_.data(),
                        lbA_.data(), ubA_.data(), nWSR);
    }
    if (iterations) *iterations = static_cast<int>(nWSR);

    if (rv != qpOASES::SUCCESSFUL_RETURN) {
      std::cerr << "qpOASES failed (code " << rv << "), holding u_prev\n";
      return u_prev;
    }
    qp_.getPrimalSolution(U_.data());
    return U_.head(kNu);
  }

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
                       const MatSeq &B, const VecSeq &c) {
    // free response: U = 0
    Eigen::VectorXd x = x0;
    for (int i = 0; i < N_; ++i) {
      x = A[i] * x + c[i];
      X_free_.segment(i * kNx, kNx) = x;
    }
    // forced response, one input column-block at a time
    Gamma_.setZero();
    for (int j = 0; j < N_; ++j) {
      Eigen::MatrixXd blk = B[j];                       // block (j, j)
      Gamma_.block(j * kNx, j * kNu, kNx, kNu) = blk;
      for (int i = j + 1; i < N_; ++i) {                // walk DOWN the column
        blk = A[i] * blk;                               // one more A per row
        Gamma_.block(i * kNx, j * kNu, kNx, kNu) = blk;
      }
    }
  }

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

// ---------------------------------------------------------------------------
// Everything below is demo scaffolding.

// The nonlinear model (vehicleDynamics::integrateEuler, with v in the theta row).
Eigen::Vector4d PlantStep(const Eigen::Vector4d &s, const Eigen::Vector2d &u,
                          const MpcParams &p) {
  Eigen::Vector4d n;
  n(0) = s(0) + p.dt * s(3) * std::cos(s(2));
  n(1) = s(1) + p.dt * s(3) * std::sin(s(2));
  n(2) = s(2) + p.dt * s(3) / p.L * std::tan(u(0));
  n(3) = s(3) + p.dt * u(1);
  return n;
}

// STAND-IN linearisation -- replace with your own.
// Jacobians of PlantStep at (xb, ub):  f(x,u) ~ f(xb,ub) + A (x-xb) + B (u-ub)
//   => A x + B u + c   with   c = f(xb,ub) - A xb - B ub
void Linearize(const Eigen::Vector4d &xb, const Eigen::Vector2d &ub,
               const MpcParams &p, Eigen::MatrixXd &A, Eigen::MatrixXd &B,
               Eigen::VectorXd &c) {
  const double th = xb(2), v = xb(3), d = ub(0);
  const double cd = std::cos(d);
  A = Eigen::MatrixXd::Identity(kNx, kNx);
  A(0, 2) = -p.dt * v * std::sin(th);
  A(0, 3) = p.dt * std::cos(th);
  A(1, 2) = p.dt * v * std::cos(th);
  A(1, 3) = p.dt * std::sin(th);
  A(2, 3) = p.dt * std::tan(d) / p.L;
  B = Eigen::MatrixXd::Zero(kNx, kNu);
  B(2, 0) = p.dt * v / (p.L * cd * cd);
  B(3, 1) = p.dt;
  c = PlantStep(xb, ub, p) - A * xb - B * ub;
}

}  // namespace

int main() {
  MpcParams p;
  LtvMpc mpc(p);
  const int N = mpc.Horizon();

  // Task: drive along the x axis (y = 0, theta = 0) at 10 m/s.
  // Start 1 m to the side, slower than the target speed.
  const double v_ref = 10.0;
  Eigen::Vector4d s(0.0, 1.0, 0.0, 8.0);
  Eigen::Vector2d u(0.0, 0.0);

  MatSeq A(N), B(N);
  VecSeq c(N);
  Eigen::VectorXd x_ref(kNx * N);
  Eigen::VectorXd U_nom = Eigen::VectorXd::Zero(kNu * N);  // nominal inputs

  std::cout << std::fixed << std::setprecision(3);
  std::cout << "  t[s]     x[m]    y[m]  theta[rad]  v[m/s]  delta[rad]  a[m/s2]  iters\n";
  for (int step = 0; step <= 100; ++step) {  // 5 s
    // reference: points along the x axis, spaced by v_ref * dt
    for (int k = 0; k < N; ++k) {
      x_ref.segment(k * kNx, kNx) << s(0) + v_ref * p.dt * (k + 1), 0.0, 0.0, v_ref;
    }

    // linearise along the nominal trajectory: roll the nonlinear model forward
    // from the current state with last solution's inputs shifted by one step
    Eigen::Vector4d xb = s;
    for (int k = 0; k < N; ++k) {
      const Eigen::Vector2d ub = U_nom.segment(k * kNu, kNu);
      Linearize(xb, ub, p, A[k], B[k], c[k]);
      xb = PlantStep(xb, ub, p);
    }

    int iters = 0;
    u = mpc.Solve(s, x_ref, A, B, c, u, &iters);

    // shift: u(1..N-1) become the new nominal u(0..N-2), repeat the last one
    const Eigen::VectorXd &U = mpc.Solution();
    U_nom.head(kNu * (N - 1)) = U.tail(kNu * (N - 1));
    U_nom.tail(kNu) = U.tail(kNu);

    if (step % 5 == 0) {
      std::cout << std::setw(6) << step * p.dt << std::setw(9) << s(0)
                << std::setw(8) << s(1) << std::setw(12) << s(2)
                << std::setw(8) << s(3) << std::setw(12) << u(0)
                << std::setw(9) << u(1) << std::setw(7) << iters << '\n';
    }

    s = PlantStep(s, u, p);  // the "real" car
  }
  return 0;
}
