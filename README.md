# Genişletilmiş Kalman Filtresi (EKF) ile Doğrusal Olmayan Hareket Takibi (C++ / Eigen)

Bu proje, dönen bir aracın (bisiklet kinematiği modeli) gürültülü sensör ölçümlerinden konumunu tahmin eden bir **Genişletilmiş Kalman Filtresi (EKF)** uygulamasıdır. Proje kapsamında EKF, standart (doğrusal) **Kalman Filtresi (KF)** ile kıyaslanmış ve elde edilen performans RMSE metrikleriyle analiz edilmiştir.

---

## 📌 Neden Genişletilmiş Kalman Filtresi (EKF)?

* **Doğrusal Olmayan Dinamikler:** Gerçek araçlar/robotlar dönerken ($\omega$ açısal hızıyla) hareket yönü trigonometrik fonksiyonlara ($\cos\theta, \sin\theta$) bağlıdır; bu durum hareketi doğrusal olmayan hale getirir.
* **Standart KF'in Yetersizliği:** Standart Kalman Filtresi durum geçişlerinin doğrusal olduğunu varsayar ($x = x + v_x \Delta t$). Virajlarda aracın düz gitmeye devam ettiğini öngördüğü için gecikme (lag) yaşar ve viraj dışına savrulur.
* **EKF Çözümü:** EKF, doğrusal olmayan durum denklemini her zaman adımında o anki çalışma noktası etrafında birinci dereceden kısmi türevlerle (**Jacobian matrisi**) doğrusallaştırır.

---

## 📊 Karşılaştırmalı Performans Sonuçları (RMSE Analizi)

| Yöntem / Kaynak | RMSE (Ortalama Hata) | Durum | Açıklama |
| :--- | :---: | :---: | :--- |
| **Ham Sensör Ölçümü** | **7.42 birim** | Referans Gürültü | Simüle edilen Gauss gürültülü sensör verisi ($\sigma = 5.0$). |
| **Standart Kalman Filtresi (KF)** | **8.07 birim** | Başarısız / Gecikmeli | Doğrusal varsayım virajda hatayı artırarak ham sensörden kötü sonuç verdi. |
| **Genişletilmiş Kalman Filtresi (EKF)** | **2.06 birim** | **%74.5 İyileşme** | Jacobian matrisi ve kinematik model ile virajı kusursuz takip etti. |

![Karşılaştırma Grafiği](data/karsilastirma_grafigi.png)

---

## ⚙️ Matematiksel Model

### Durum Vektörü

$$
x = \begin{bmatrix} x & y & \theta & v \end{bmatrix}^T
$$

### Bisiklet Kinematik Hareket Modeli

$$
\begin{aligned}
x_{k+1} &= x_k + v_k \cos(\theta_k) \Delta t \\
y_{k+1} &= y_k + v_k \sin(\theta_k) \Delta t \\
\theta_{k+1} &= \theta_k + \omega \Delta t \\
v_{k+1} &= v_k
\end{aligned}
$$

### Jacobian Matrisi ($F_j$)

$$
F_j = \begin{bmatrix} 
1 & 0 & -v \sin(\theta)\Delta t & \cos(\theta)\Delta t \\
0 & 1 & v \cos(\theta)\Delta t & \sin(\theta)\Delta t \\
0 & 0 & 1 & 0 \\
0 & 0 & 0 & 1 
\end{bmatrix}
$$

---

## 🛠️ Proje Modül Yapısı

```text
ekf_sensor_fusion/
├── include/
│   ├── ekf.hpp              # EKF sınıf arayüzü ve değişkenleri
│   ├── kalman_filter.hpp    # Doğrusal KF sınıf arayüzü
│   └── Eigen/               # Eigen matris kütüphanesi
├── src/
│   ├── ekf.cpp              # EKF predict/update ve Jacobian
│   ├── kalman_filter.cpp    # Standart KF predict/update
│   └── main.cpp             # Simülasyon döngüsü ve CSV veri kaydı
├── data/
│   ├── results.csv          # C++ simülasyon çıktısı
│   └── karsilastirma_grafigi.png # Karşılaştırma grafiği
├── plot_results.py          # RMSE hesabı ve Matplotlib görselleştirme
├── CMakeLists.txt           # Derleme yapılandırması
├── .gitignore
└── README.md