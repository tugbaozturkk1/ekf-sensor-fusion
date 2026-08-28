#include "ekf.hpp"
#include <cmath>

EKF::EKF() {
    Q_ = Eigen::Matrix4d::Identity() * 0.001; // modele guvenme
    R_ = Eigen::Matrix2d::Identity() * 50.0; // sensore guvenme
    H_ = Eigen::Matrix<double, 2, 4>::Zero();

    H_(0, 0) = 1.0; // 1. olcum = x
    H_(1, 1) = 1.0; // 2. olcum = y
}

void EKF::init(const Eigen::Vector4d& initial_state, const Eigen::Matrix4d& initial_covariance) {
    x_ = initial_state;
    P_ = initial_covariance;
}

void EKF::predict(double omega, double dt) {
    double x = x_(0);
    double y = x_(1);
    double theta = x_(2);
    double v = x_(3);

    // yeni durumu hesapla (bicycle model denklemleri)
    x_(0) = x + v * std::cos(theta) * dt;
    x_(1) = y + v * std::sin(theta) * dt;
    x_(2) = theta + omega * dt;
    x_(3) = v; // sabit hiz

    // jacobian matrisini hesapla (F_jacobian) = P'yi ileri tasimak icin denklemlerin turevlerini al, F'e yerlestir
    Eigen::Matrix4d F = Eigen::Matrix4d::Identity();
    F(0, 2) = -v * std::sin(theta) * dt; // dx/d(theta)
    F(0, 3) =  std::cos(theta) * dt;      // dx/dv
    F(1, 2) =  v * std::cos(theta) * dt;  // dy/d(theta)
    F(1, 3) =  std::sin(theta) * dt;      // dy/dv

    // 3) Kovaryansi guncelle: P = F * P * F^T + Q
    P_ = F * P_ * F.transpose() + Q_;
}

void EKF::update(const Eigen::Vector2d& measurement) {
    // beklenen olcum, tahmin edilen (x, y)
    Eigen::Vector2d z_pred = H_ * x_;

    // olcum hatasi (y = z - z_tahmin)
    Eigen::Vector2d y = measurement - z_pred;

    // S = H * P * H^T + R
    Eigen::Matrix2d S = H_ * P_ * H_.transpose() + R_;

    // kalman kazanci: K = P * H^T * S^-1
    Eigen::Matrix<double, 4, 2> K = P_ * H_.transpose() * S.inverse();

    // durumu ve belirsizligi guncelle
    x_ = x_ + K * y;
    P_ = (Eigen::Matrix4d::Identity() - K * H_) * P_;
}