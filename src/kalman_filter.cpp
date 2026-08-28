#include "kalman_filter.hpp"

KalmanFilter::KalmanFilter() {
    Q_ = Eigen::Matrix4d::Identity() * 0.5; // surec gurultusu
    R_ = Eigen::Matrix2d::Identity() * 50.0; // olcum gurultusu

    H_ = Eigen::Matrix<double, 2, 4>::Zero();
    H_(0, 0) = 1.0;
    H_(1, 1) = 1.0;
}

void KalmanFilter::init(const Eigen::Vector4d& initial_state, const Eigen::Matrix4d& initial_covariance) {
    x_ = initial_state;
    P_ = initial_covariance;
}

void KalmanFilter::predict(double dt) {
    Eigen::Matrix4d F = Eigen::Matrix4d::Identity();
    F(0, 2) = dt;
    F(1, 3) = dt;

    x_ = F * x_;
    P_ = F * P_ * F.transpose() + Q_;
}

void KalmanFilter::update(const Eigen::Vector2d& measurement) {
    Eigen::Vector2d y = measurement - H_ * x_;
    Eigen::Matrix2d S = H_ * P_ * H_.transpose() + R_;
    Eigen::Matrix<double, 4, 2> K = P_ * H_.transpose() * S.inverse();

    x_ = x_ + K * y;
    P_ = (Eigen::Matrix4d::Identity() - K * H_) * P_;
}