"""
veri_uret.py
Parametre ızgarasını çalıştırır, pencere veri kümesini ve paket özetini kaydeder.
Kullanım: python src/veri_uret.py [tohum]
Not: Bu dosya YZ (Claude) desteğiyle yazılmıştır; öğrenci tarafından okunup test edilmelidir.
"""
import sys, os, itertools, time
import numpy as np
import pandas as pd
from simulasyon import grup_benzet
from oznitelik import pencerele

MESAFELER = [500, 1000, 2000, 3000, 5000]
JSRLER = [-15, -10, -5, 0]
N_KARISTIRMA, N_NORMAL = 500, 3000
RL_DIP = 6.0


def izgara():
    g = []
    for s in ("S1", "S2", "S3"):
        for d, j, o in itertools.product(MESAFELER, JSRLER, ("sakin", "orta")):
            g.append((s, d, j, o, N_KARISTIRMA))
    for d, o in itertools.product(MESAFELER, ("sakin", "orta")):
        g.append(("S0", d, 0, o, N_NORMAL))
    for d, o in itertools.product(MESAFELER, ("orta", "firtinali")):
        g.append(("S4", d, 0, o, N_NORMAL))
    return g


def uret(tohum, rl_dip=RL_DIP, W=10, etiket_esik=0.5):
    rng = np.random.default_rng(tohum)
    pen, pak = [], []
    for gid, (s, d, j, o, n) in enumerate(izgara()):
        k = grup_benzet(s, d, j, o, rl_dip, n, rng)
        p = pencerele(k, W=W, etiket_esik=etiket_esik)
        p = p.assign(grup=gid, senaryo=s, mesafe=d, jsr=j, ortam=o)
        pen.append(p)
        pak.append({"grup": gid, "senaryo": s, "mesafe": d, "jsr": j, "ortam": o, "n": n,
                    "snr_gercek": np.mean(k["snr_gercek_db"]), "sinr_gercek": np.mean(k["sinr_gercek_db"]),
                    "ber": np.mean(k["ber_gercek"]), "pdr_ilk": np.mean(k["ilk_gonderim_ok"]),
                    "teslim_arq": np.mean(k["teslim"]), "gecikme_s": np.mean(k["gecikme_s"]),
                    "rho_pozitif": np.mean(k["rho"] > 0)})
    return pd.concat(pen, ignore_index=True), pd.DataFrame(pak)


if __name__ == "__main__":
    tohum = int(sys.argv[1]) if len(sys.argv) > 1 else 42
    os.makedirs("sonuclar/o9", exist_ok=True)
    t = time.time()
    pen, pak = uret(tohum)
    pen.to_csv(f"sonuclar/o9/pencereler_t{tohum}.csv", index=False)
    pak.to_csv(f"sonuclar/o9/paket_ozeti_t{tohum}.csv", index=False)
    print(f"tohum {tohum}: {len(pen)} pencere, {pak.n.sum()} paket, {time.time()-t:.1f} s")
