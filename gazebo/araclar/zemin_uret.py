"""
zemin_uret.py
Gazebo dünyası için dalgalı deniz tabanı ve kaya ağlarını (OBJ) üretir.
Kullanım: python3 gazebo/araclar/zemin_uret.py   (çıktılar gazebo/models/deniz_tabani/meshes/)
Not: Bu dosya YZ (Claude) desteğiyle yazılmıştır; öğrenci tarafından okunup test edilmelidir.
"""
import os
import numpy as np

KOK = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CIKTI = os.path.join(KOK, "models", "deniz_tabani", "meshes")
os.makedirs(CIKTI, exist_ok=True)
rng = np.random.default_rng(3)

BOY, N = 240.0, 193                      # 240 x 240 Gazebo metresi, 193 x 193 düğüm
x = np.linspace(-BOY / 2, BOY / 2, N)
X, Y = np.meshgrid(x, x)


def yukseklik(X, Y):
    z = 0.45 * np.sin(X / 9.0 + 0.6) * np.cos(Y / 13.0)           # kum dalgaları
    z += 0.25 * np.sin((X + Y) / 4.5)                                # küçük ripple
    z += 0.9 * np.exp(-((X + 45) ** 2 + (Y - 35) ** 2) / 500.0)      # tepecik
    z += 0.7 * np.exp(-((X - 40) ** 2 + (Y + 50) ** 2) / 700.0)
    z -= 0.006 * X                                                    # hafif eğim
    return z


Z = yukseklik(X, Y)
gurultu = rng.normal(0, 0.06, Z.shape)
Z = Z + gurultu


def normaller(V, F):
    n = np.zeros_like(V)
    a, b, c = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
    fn = np.cross(b - a, c - a)
    for i in range(3):
        np.add.at(n, F[:, i], fn)
    return n / np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-9)


def obj_yaz(yol, V, F, ad):
    Nn = normaller(V, F)
    with open(yol, "w") as f:
        f.write(f"# {ad} - zemin_uret.py ile uretildi\no {ad}\n")
        f.writelines(f"v {a:.3f} {b:.3f} {c:.3f}\n" for a, b, c in V)
        f.writelines(f"vn {a:.4f} {b:.4f} {c:.4f}\n" for a, b, c in Nn)
        f.writelines(f"f {a+1}//{a+1} {b+1}//{b+1} {c+1}//{c+1}\n" for a, b, c in F)


V = np.column_stack([X.ravel(), Y.ravel(), Z.ravel()])
idx = np.arange(N * N).reshape(N, N)
a, b, c, d = idx[:-1, :-1].ravel(), idx[:-1, 1:].ravel(), idx[1:, :-1].ravel(), idx[1:, 1:].ravel()
F = np.vstack([np.column_stack([a, b, d]), np.column_stack([a, d, c])])
obj_yaz(os.path.join(CIKTI, "zemin.obj"), V, F, "zemin")

# kayalar: bozulmuş ikosfer (2 alt bölme)
t = (1 + 5 ** 0.5) / 2
iv = np.array([[-1, t, 0], [1, t, 0], [-1, -t, 0], [1, -t, 0], [0, -1, t], [0, 1, t],
               [0, -1, -t], [0, 1, -t], [t, 0, -1], [t, 0, 1], [-t, 0, -1], [-t, 0, 1]], float)
iv /= np.linalg.norm(iv, axis=1, keepdims=True)
iff = np.array([[0, 11, 5], [0, 5, 1], [0, 1, 7], [0, 7, 10], [0, 10, 11], [1, 5, 9], [5, 11, 4], [11, 10, 2],
                [10, 7, 6], [7, 1, 8], [3, 9, 4], [3, 4, 2], [3, 2, 6], [3, 6, 8], [3, 8, 9], [4, 9, 5],
                [2, 4, 11], [6, 2, 10], [8, 6, 7], [9, 8, 1]])
for _ in range(2):
    v = list(map(tuple, iv)); orta = {}; yeni = []
    def m(i, j):
        k = (min(i, j), max(i, j))
        if k not in orta:
            p = (np.array(v[i]) + np.array(v[j])) / 2; v.append(tuple(p / np.linalg.norm(p))); orta[k] = len(v) - 1
        return orta[k]
    for i, j, k in iff:
        a_, b_, c_ = m(i, j), m(j, k), m(k, i)
        yeni += [[i, a_, c_], [j, b_, a_], [k, c_, b_], [a_, b_, c_]]
    iv, iff = np.array(v), np.array(yeni)

KV, KF = [], []
for _ in range(70):
    while True:
        px, py = rng.uniform(-95, 95, 2)
        if np.hypot(px, py) > 6:
            break
    r = rng.uniform(0.3, 1.6)
    s = np.array([rng.uniform(0.8, 1.5), rng.uniform(0.7, 1.2), rng.uniform(0.4, 0.8)]) * r
    v = iv * s * (1 + rng.normal(0, 0.12, (len(iv), 1)))
    pz = yukseklik(np.array(px), np.array(py)) - 0.2 * r
    KF.append(iff + sum(len(k) for k in KV))
    KV.append(v + [px, py, pz])
obj_yaz(os.path.join(CIKTI, "kayalar.obj"), np.vstack(KV), np.vstack(KF), "kayalar")
print("yazıldı:", CIKTI)
