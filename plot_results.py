import pandas as pd
import numpy as np
import matplotlib.pyplot as plt

df = pd.read_csv("data/results.csv")

true_xy = df[["true_x", "true_y"]].to_numpy()
meas_xy = df[["meas_x", "meas_y"]].to_numpy()
ekf_xy  = df[["ekf_x", "ekf_y"]].to_numpy()
kf_xy   = df[["kf_x", "kf_y"]].to_numpy()

def rmse(a, b):
    return np.sqrt(np.mean(np.sum((a - b) ** 2, axis=1)))

r_meas = rmse(meas_xy, true_xy)
r_kf   = rmse(kf_xy, true_xy)
r_ekf  = rmse(ekf_xy, true_xy)

print(f"Ham Sensör RMSE : {r_meas:.2f} birim")
print(f"Standart KF RMSE: {r_kf:.2f} birim")
print(f"EKF RMSE        : {r_ekf:.2f} birim")
print(f"EKF İyileşmesi  : %{(1 - r_ekf/r_kf)*100:.1f}")

plt.figure(figsize=(9, 7))
plt.plot(true_xy[:, 0], true_xy[:, 1], 'k-', label='Gerçek Yörünge', linewidth=2)
plt.plot(meas_xy[:, 0], meas_xy[:, 1], 'r.', alpha=0.2, label='Gürültülü Ölçüm')
plt.plot(kf_xy[:, 0], kf_xy[:, 1], color='orange', label='Standart KF (Doğrusal)', linewidth=1.5)
plt.plot(ekf_xy[:, 0], ekf_xy[:, 1], 'g-', label='EKF (Doğrusal Olmayan)', linewidth=2)
plt.legend()
plt.title("EKF vs Standart KF - Dönen Araç Karşılaştırması")
plt.axis('equal')
plt.grid(True)
plt.savefig("data/karsilastirma_grafigi.png", dpi=150)
plt.show()