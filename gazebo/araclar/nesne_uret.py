"""
nesne_uret.py
Gazebo dünyası için balık (sürü) ve kayalık ağlarını (OBJ) üretir.
Kullanım: python3 gazebo/araclar/nesne_uret.py
Not: Bu dosya YZ (Claude) desteğiyle yazılmıştır; öğrenci tarafından okunup test edilmelidir.
"""
import os
import numpy as np

KOK = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
rng = np.random.default_rng(11)


def normaller(V, F):
    n = np.zeros_like(V)
    a, b, c = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
    fn = np.cross(b - a, c - a)
    for i in range(3):
        np.add.at(n, F[:, i], fn)
    return n / np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-9)


def obj_yaz(yol, V, F):
    os.makedirs(os.path.dirname(yol), exist_ok=True)
    Nn = normaller(V, F)
    with open(yol, "w") as f:
        f.write("# nesne_uret.py ile uretildi\n")
        f.writelines(f"v {a:.4f} {b:.4f} {c:.4f}\n" for a, b, c in V)
        f.writelines(f"vn {a:.4f} {b:.4f} {c:.4f}\n" for a, b, c in Nn)
        f.writelines(f"f {a+1}//{a+1} {b+1}//{b+1} {c+1}//{c+1}\n" for a, b, c in F)


def kure(nu=16, nv=10):
    V, F = [], []
    for i in range(nv + 1):
        th = np.pi * i / nv
        for j in range(nu):
            ph = 2 * np.pi * j / nu
            V.append([np.cos(th), np.sin(th) * np.cos(ph), np.sin(th) * np.sin(ph)])
    for i in range(nv):
        for j in range(nu):
            a, b = i * nu + j, i * nu + (j + 1) % nu
            c, d = a + nu, b + nu
            F += [[a, c, b], [b, c, d]]
    return np.array(V, float), np.array(F)


# --- balık: +X yönüne bakan iğ biçimli gövde + kuyruk yüzgeci (uzunluk ~1 birim)
V, F = kure()
x = V[:, 0]
V = np.column_stack([0.5 * x, V[:, 1] * 0.09 * (1.0 - 0.35 * (x < 0) * (-x)), V[:, 2] * 0.16 * (1.0 - 0.35 * (x < 0) * (-x))])
kuyruk_V = np.array([[-0.45, 0, 0], [-0.75, 0.0, 0.2], [-0.75, 0.0, -0.2], [-0.45, 0.01, 0], [-0.75, 0.01, 0.2], [-0.75, 0.01, -0.2]])
kuyruk_F = np.array([[0, 1, 2], [3, 5, 4]]) + len(V)
V = np.vstack([V, kuyruk_V]); F = np.vstack([F, kuyruk_F])
obj_yaz(os.path.join(KOK, "models", "balik_surusu", "meshes", "balik.obj"), V, F)

# --- kayalık: tabandan yükselen, birbirine yaslanmış düzensiz kaya kütleleri
KV, KF = [], []
kv, kf = kure(14, 9)
for cx, cy, r, h in [(0, 0, 1.4, 3.6), (1.1, 0.6, 1.0, 2.6), (-1.0, 0.8, 1.1, 2.2), (0.4, -1.1, 0.9, 2.0),
                     (-0.6, -0.7, 0.8, 1.5), (0, 0, 1.0, 4.4)]:
    v = kv * np.array([r, r * rng.uniform(0.8, 1.1), h / 2]) * (1 + rng.normal(0, 0.1, (len(kv), 1)))
    v = v + [cx, cy, h / 2 - 0.3]
    KF.append(kf + sum(len(k) for k in KV)); KV.append(v)
obj_yaz(os.path.join(KOK, "models", "kayalik", "meshes", "kayalik.obj"), np.vstack(KV), np.vstack(KF))
print("balik.obj ve kayalik.obj yazıldı")
