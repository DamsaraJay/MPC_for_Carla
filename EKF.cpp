
#include<Eigen/Dense>
#include"EKF.h"


KalmanFilter::KalmanFilter (const Eigen::Matrix2d& A, 
    const Eigen::Vector2d& B, 
    const Eigen::RowVector2d& C,
    const Eigen::Matrix2d& Q, const double R, 
    const Eigen::Matrix2d& P,
    double x_val)
    : A_(A), B_(B), C_(C), Q_(Q), R_(R), P_(P)
{        
    x_ <<  x_val, 0;
}

void KalmanFilter::prediction(double u){
    x_ = A_*x_ + B_*u;
    P_ = A_*P_*A_.transpose() + Q_;
}

void KalmanFilter::update(double y){
    S_ = (C_*P_*C_.transpose()).value() + R_;
    K_ = P_*C_.transpose()/S_;
    x_ = x_ + K_*(y-(C_*x_).value());
    P_ = (Eigen::Matrix2d::Identity()-K_*C_)*P_;
}
