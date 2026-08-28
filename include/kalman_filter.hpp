#pragma once
#include <Eigen/Dense>

class KalmanFilter {
    public:
        KalmanFilter();
        void init(const Eigen::Vector4d& initial_state, const Eigen::Matrix4d& initial_covariance);
        void predict(double dt);
        void update(const Eigen::Vector2d& measurement);
        Eigen::Vector4d getState() const { return x_; };

    private:
        Eigen::Vector4d x_; // [x, y, vx, vy]
        Eigen::Matrix4d P_, Q_;
        Eigen::Matrix<double, 2, 4> H_;
        Eigen::Matrix2d R_;
};