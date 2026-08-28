// header baslik dosyasi = degiskenler, fonksiyonlar

#pragma once // dosyayi birden fazla cagirinca hata cikmaz
#define EIGEN_MPL2_ONLY
#include <Eigen/Dense> // matris kutuphanesi

class EKF {
    public:
        EKF();
        void init(const Eigen::Vector4d& initial_state, const Eigen::Matrix4d& initial_covariance); // x = ilk durum ve P = belirsizlik matrisi
        void predict(double omage, double dt); // omega = acisal hiz ve dt = süre
        void update(const Eigen::Vector2d& measurement); // GPS verisi (x, y) ile tahmini guncelleme
        Eigen::Vector4d getState() const { return x_; }

    private:
        Eigen::Vector4d x_;                 // Durum vektoru: [x, y, theta, v] (4x1)
        Eigen::Matrix4d P_;                 // Kovaryans (Tahmin belirsizligi) (4x4)
        Eigen::Matrix4d Q_;                 // Surec gurultusu matrisi (4x4), modele ne kadar guveniyoruz
        Eigen::Matrix<double, 2, 4> H_;     // Olcum gecis matrisi (4 durumdan sadece 2'sini [x,y] olcuyoruz) (2x4)
        Eigen::Matrix2d R_;                 // Sensor gurultusu (Sensör hatasi) (2x2)
};