
#include<Eigen/Dense>

class KalmanFilter {
        
    private:
        Eigen::Matrix2d P_;
        Eigen::Vector2d x_;
        Eigen::RowVector2d K_;
        double S_;
        Eigen::Matrix2d A_d;
        Eigen::Vector2d B_d;
        Eigen::RowVector2d C_d;

    public:
        KalmanFilter (const Eigen::Matrix2d& A, 
            const Eigen::Vector2d& B, 
            const Eigen::RowVector2d& C,
            const Eigen::Matrix2d& Q, const double R, double x_val)
            : A_d(A), B_d(B), C_d(C), Q_(Q), R_(R)
        {        
            x_ <<  x_val, 0;
            P_ = Eigen::Matrix2d::Identity();
        }

        void prediction(double u){
            x_ = A_d*x_ + B_d*u;
            P_ = A_d*P_*A_d.transpose() + Q_;
        }

        void update(double y){
            S_ = (C_d*P_*C_d.transpose()).value() + R_;
            K_ = P_*C_d.transpose()/S_;
            x_ = x_ + K_*(y-(C_d*x_).value());
            P_ = (Eigen::Matrix2d::Identity()-K_*C_d)*P_;
        }

    const Eigen::Vector2d& state() const {return x_;}
    const Eigen::Matrix2d& covariance() const {return P_;}
};