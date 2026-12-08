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


#include <iostream>


#include "mpc.h"

namespace mpc {

// qpOASES reads matrices row by row; Eigen defaults to column by column.
// using MatRM = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;

// // Dynamic-size Eigen types in std::vector: fixed-size ones (Matrix4d, ...)
// // would need Eigen::aligned_allocator under C++14.
// using MatSeq = std::vector<Eigen::MatrixXd>;
// using VecSeq = std::vector<Eigen::VectorXd>;


// struct MpcParams {
//   double dt = 0.05;  // [s] matches hello_carla's fixed delta
//   double L = 2.9;    // [m] wheelbase (Tesla Model 3 ~2.88)
//   int N = 20;        //     horizon: 20 * 0.05 = 1 s look-ahead

//   // state weights   x     y     theta  v
//   Eigen::Vector4d q{1.0, 10.0, 0.0, 0.0};
//   double terminal_scale = 10.0;  // last state weighted q * this
//   // input weights   delta  a
//   Eigen::Vector2d r{1.0, 0.1};

//   Eigen::Vector2d u_min{-0.5, -3.0};   // [rad, m/s^2]
//   Eigen::Vector2d u_max{0.5, 2.0};
//   Eigen::Vector2d du_max{0.05, 0.2};   // max change per step
// };

LtvMpc::LtvMpc(const mpc::MpcParams &p)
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
Eigen::Vector2d LtvMpc::Solve(const Eigen::Vector4d &x0, const Eigen::VectorXd &x_ref,
                    const MatSeq &A, const MatSeq &B, const VecSeq &c,
                    const Eigen::Vector2d &u_prev, int *iterations) {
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
};

// Full optimal input sequence of the last successful solve, size 2N.
// Useful as the nominal input for the next linearisation (shifted by one).



void LtvMpc::BuildPrediction(const Eigen::Vector4d &x0, const MatSeq &A,
                    const MatSeq &B, const VecSeq &c) {
    // free response: U = 0
    Eigen::VectorXd x = x0;
    for (int i = 0; i < N_; ++i) {
        x = A[i] * x + c[i];
        X_free_.segment(i * kNx, kNx) = x;
    };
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
};

