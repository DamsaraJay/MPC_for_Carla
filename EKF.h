#pragma once

#include <Eigen/Dense>

class KalmanFilter {
        
    private:
        Eigen::Matrix2d P_;
        Eigen::Vector2d x_;
        Eigen::Vector2d K_;
        double S_;
        Eigen::Matrix2d A_;
        Eigen::Vector2d B_;
        Eigen::RowVector2d C_;
        Eigen::Matrix2d Q_;
        double R_;

    public:
        KalmanFilter (const Eigen::Matrix2d& A, 
                    const Eigen::Vector2d& B, 
                    const Eigen::RowVector2d& C,
                    const Eigen::Matrix2d& Q, const double R,  
                    const Eigen::Matrix2d& P, 
                    double x_val);
                
        void prediction(double u);
        void update(double y);    

    const Eigen::Vector2d& state() const {return x_;}
    const Eigen::Matrix2d& covariance() const {return P_;}
    };