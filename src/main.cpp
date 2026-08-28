#include "ekf.hpp"
#include "kalman_filter.hpp"
#include <iostream>
#include <fstream>
#include <random>
#include <cmath>

int main() {
    EKF ekf;
    KalmanFilter kf;

    Eigen::Vector4d x_init;
    x_init << 0.0, 0.0, 0.0, 40.0;
    Eigen::Matrix4d P_init = Eigen::Matrix4d::Identity() * 500.0;
    ekf.init(x_init, P_init);

    Eigen::Vector4d x_init_kf;
    x_init_kf << 0.0, 0.0, 40.0, 0.0;
    kf.init(x_init_kf, P_init);

    // gercek dunya - sensor gurultusu
    Eigen::Vector4d true_state = x_init; // arac konum
    double omega = 0.5; // arac sabit donus hizi (rad/s)
    double dt = 0.05; // 20 Hz
    int steps = 400;

    std::mt19937 rng(42); // seed degeri
    std::normal_distribution<double> noise(0.0, 5.0); // ortalama, standart sapma

    std::ofstream file("data/results.csv");
    if (!file.is_open()) {
        std::cerr << "Hata: data klasoru bulunamadi!\n";
        return 1;
    }
    file << "step,true_x,true_y,meas_x,meas_y,ekf_x,ekf_y,kf_x,kf_y\n";

    for (int i = 0; i < steps; ++i) {
        // araci fizik kurallariyla ilerlet (Ground Truth)
        double theta = true_state(2);
        double v = true_state(3);
        true_state(0) += v * std::cos(theta) * dt; // x += v * cos(theta) * dt
        true_state(1) += v * std::sin(theta) * dt; // y += v * sin(theta) * dt
        true_state(2) += omega * dt; // theta += omega * dt

        // gurultulu sensor olcumu uret (gercek konuma rastgele gurultu ekle)
        Eigen::Vector2d z; // gps/lidar sensorunun okudugu (x, y)
        z(0) = true_state(0) + noise(rng);
        z(1) = true_state(1) + noise(rng);

        ekf.predict(omega, dt);
        ekf.update(z);

        kf.predict(dt);
        kf.update(z);

        // tahminleri al
        Eigen::Vector4d ekf_state = ekf.getState();
        Eigen::Vector4d kf_state = kf.getState();

        file << i << ","
             << true_state(0) << "," << true_state(1) << ","
             << z(0) << "," << z(1) << ","
             << ekf_state(0) << "," << ekf_state(1) << ","
             << kf_state(0) << "," << kf_state(1) << "\n";
    }

    file.close();
    std::cout << "Simulasyon basariyla tamamlandi! Sonuclar data/results.csv dosyasina kaydedildi.\n";

    return 0;
}