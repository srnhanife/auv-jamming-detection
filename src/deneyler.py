"""
deneyler.py
O9 ön çalışması (pilot deney): E1-E5.
Kullanım: python src/deneyler.py            (tüm tohumlar: 42-46)
          python src/deneyler.py hizli      (yalnızca tohum 42)
Çıktılar: sonuclar/o9/ altında CSV, JSON ve PNG dosyaları.
Not: Bu dosya YZ (Claude) desteğiyle yazılmıştır; öğrenci tarafından okunup test edilmelidir.
"""
import sys, os, json, time, warnings
import numpy as np
import pandas as pd
import joblib
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from scipy.special import erfc
from scipy.stats import binomtest
from sklearn.svm import SVC
from sklearn.ensemble import RandomForestClassifier
from sklearn.preprocessing import StandardScaler
from sklearn.pipeline import Pipeline
from sklearn.model_selection import GridSearchCV, GroupKFold, train_test_split
from sklearn.metrics import f1_score, precision_score, recall_score, accuracy_score, confusion_matrix
from sklearn.inspection import permutation_importance

from kanal_modeli import thorp_sogurma, snr_db
from veri_uret import uret
from oznitelik import OZNITELIKLER, eksikleri_doldur

warnings.filterwarnings("ignore")
CIKTI = "sonuclar/o9"
os.makedirs(CIKTI, exist_ok=True)
TOHUMLAR = [42] if (len(sys.argv) > 1 and sys.argv[1] == "hizli") else [42, 43, 44, 45, 46]


# ----------------------------------------------------------------- yardımcılar
def olc(y, yp):
    tn, fp, fn, tp = confusion_matrix(y, yp, labels=[0, 1]).ravel()
    return {"makro_f1": f1_score(y, yp, average="macro"), "kesinlik": precision_score(y, yp, zero_division=0),
            "duyarlilik": recall_score(y, yp, zero_division=0), "far": fp / max(fp + tn, 1),
            "dogruluk": accuracy_score(y, yp)}


def grup_bol(df, tohum, test_orani=0.3):
    """Koşul grubu bazlı, senaryoya göre katmanlı bölme."""
    rng = np.random.default_rng(tohum)
    test = []
    for s, g in df.groupby("senaryo"):
        gr = np.array(sorted(g.grup.unique()))
        rng.shuffle(gr)
        test += list(gr[:max(1, round(test_orani * len(gr)))])
    m = df.grup.isin(test)
    return df[~m].copy(), df[m].copy()


class PdrEsigi:
    """Temel yöntem: pencere PDR < tau ise karıştırma."""
    def __init__(self, tau=0.8): self.tau = tau
    def fit(self, X, y, groups=None):
        en_iyi = (-1, 0.8)
        for tau in np.arange(0.50, 0.951, 0.05):
            f = []
            for tr, va in GroupKFold(5).split(X, y, groups):
                f.append(f1_score(y.iloc[va], (X["F4_pdr"].iloc[va] < tau).astype(int), average="macro"))
            en_iyi = max(en_iyi, (np.mean(f), round(tau, 2)))
        self.tau = en_iyi[1]
        return self
    def predict(self, X): return (np.asarray(X["F4_pdr"]) < self.tau).astype(int)


def svm_ara(X, y, g):
    pipe = Pipeline([("olc", StandardScaler()), ("svm", SVC(class_weight="balanced"))])
    izg = [{"svm__kernel": ["rbf"], "svm__C": [0.1, 1, 10, 100], "svm__gamma": ["scale", 0.01, 0.1, 1]},
           {"svm__kernel": ["linear"], "svm__C": [0.1, 1, 10, 100]}]
    gs = GridSearchCV(pipe, izg, scoring="f1_macro", cv=GroupKFold(5), n_jobs=4)
    gs.fit(X, y, groups=g)
    return gs


def rf_ara(X, y, g, tohum):
    pipe = Pipeline([("olc", StandardScaler()),
                     ("rf", RandomForestClassifier(class_weight="balanced", random_state=tohum, n_jobs=1))])
    izg = {"rf__n_estimators": [100, 300], "rf__max_depth": [5, 10, None], "rf__min_samples_leaf": [1, 5]}
    gs = GridSearchCV(pipe, izg, scoring="f1_macro", cv=GroupKFold(5), n_jobs=4)
    gs.fit(X, y, groups=g)
    return gs


def tahmin_suresi_ms(model, X, tekrar=1000):
    x = X.iloc[[0]]
    for _ in range(20): model.predict(x)
    t = []
    for i in range(tekrar):
        x = X.iloc[[i % len(X)]]
        a = time.perf_counter(); model.predict(x); t.append(time.perf_counter() - a)
    return 1000 * float(np.median(t))


def boyut_kb(model, ad):
    yol = f"{CIKTI}/{ad}.joblib"
    joblib.dump(model, yol)
    kb = os.path.getsize(yol) / 1024
    os.remove(yol)
    return kb


# ----------------------------------------------------------------- E1
def e1():
    rng = np.random.default_rng(42)
    sonuc = {"alfa_12khz": float(thorp_sogurma(12.0)),
             "snr_km": {km: float(snr_db(km * 1000, 12, 150, 4000)) for km in (1, 2, 3, 5)}, "ber": []}
    n = 2_000_000
    for e in range(0, 11, 2):
        bit = rng.integers(0, 2, n)
        y = (2 * bit - 1) + np.sqrt(1 / (2 * 10 ** (e / 10))) * rng.standard_normal(n)
        sim = np.mean((y > 0) != (bit == 1))
        teo = 0.5 * erfc(np.sqrt(10 ** (e / 10)))
        sonuc["ber"].append({"ebn0": e, "sim": float(sim), "teorik": float(teo), "bagil_fark": float(abs(sim - teo) / teo)})
    return sonuc


# ----------------------------------------------------------------- ana akış
def calistir():
    t0 = time.time()
    rapor = {"E1": e1(), "tohumlar": TOHUMLAR}
    sonuclar, e4, e5, mcn = [], [], [], {}
    for tohum in TOHUMLAR:
        pen, pak = uret(tohum)
        pak.to_csv(f"{CIKTI}/paket_ozeti_t{tohum}.csv", index=False)
        tr, te = grup_bol(pen, tohum)
        Xtr, Xte = eksikleri_doldur(tr[OZNITELIKLER], te[OZNITELIKLER])
        ytr, yte, gtr = tr.etiket, te.etiket, tr.grup

        base = PdrEsigi().fit(Xtr, ytr, gtr)
        svm = svm_ara(Xtr, ytr, gtr)
        rf = rf_ara(Xtr, ytr, gtr, tohum)
        modeller = {"PDR eşiği": base, "SVM": svm.best_estimator_, "Random Forest": rf.best_estimator_}
        tahmin = {}
        for ad, m in modeller.items():
            yp = m.predict(Xte); tahmin[ad] = yp
            r = olc(yte, yp)
            s4 = (te.senaryo == "S4").values; s0 = (te.senaryo == "S0").values
            r.update({"tohum": tohum, "model": ad, "far_S4": float(np.mean(yp[s4] == 1)), "far_S0": float(np.mean(yp[s0] == 1))})
            for s in ("S1", "S2", "S3"):
                k = (te.senaryo == s).values & (yte.values == 1)
                r[f"duyarlilik_{s}"] = float(np.mean(yp[k] == 1)) if k.any() else np.nan
            sonuclar.append(r)
        hp = {"tau": base.tau, "svm": svm.best_params_, "rf": rf.best_params_}
        rapor.setdefault("hiperparametre", {})[tohum] = {k: (v if not isinstance(v, dict) else {a: str(b) for a, b in v.items()}) for k, v in hp.items()}
        rapor.setdefault("veri", {})[tohum] = {"pencere": int(len(pen)), "egitim": int(len(tr)), "test": int(len(te)),
                                              "karistirma_orani": float(pen.etiket.mean()),
                                              "test_grubu": int(te.grup.nunique()), "egitim_grubu": int(tr.grup.nunique())}

        if tohum == 42:
            # McNemar (kesin binom): eşleştirilmiş hatalar
            for a, b in (("Random Forest", "SVM"), ("Random Forest", "PDR eşiği"), ("SVM", "PDR eşiği")):
                ea, eb = tahmin[a] != yte.values, tahmin[b] != yte.values
                n01, n10 = int(np.sum(ea & ~eb)), int(np.sum(~ea & eb))
                mcn[f"{a} - {b}"] = {"n01": n01, "n10": n10, "p": float(binomtest(n01, n01 + n10).pvalue) if n01 + n10 else 1.0}

        # ---------------- E4: genelleme ve sızıntı
        Xall, _ = eksikleri_doldur(pen[OZNITELIKLER], pen[OZNITELIKLER])
        ri_tr, ri_te = train_test_split(np.arange(len(pen)), test_size=0.3, random_state=tohum, stratify=pen.etiket)
        for ad, m in (("SVM", svm.best_estimator_), ("Random Forest", rf.best_estimator_)):
            mm = joblib.load(_kopya(m))
            mm.fit(Xall.iloc[ri_tr], pen.etiket.iloc[ri_tr])
            r = olc(pen.etiket.iloc[ri_te], mm.predict(Xall.iloc[ri_te]))
            e4.append({"tohum": tohum, "model": ad, "bolme": "rastgele pencere", **r})
            # S4'süz eğitim
            k = (tr.senaryo != "S4").values
            mm = joblib.load(_kopya(m)); mm.fit(Xtr[k], ytr[k])
            yp = mm.predict(Xte)
            r = olc(yte, yp); r["far_S4"] = float(np.mean(yp[(te.senaryo == "S4").values] == 1))
            e4.append({"tohum": tohum, "model": ad, "bolme": "S4'süz eğitim", **r})
        # bir mesafeyi dışarıda bırakma (RF, SVM; ızgaradan seçilen ayarla)
        for ad, m in (("SVM", svm.best_estimator_), ("Random Forest", rf.best_estimator_)):
            ff = []
            for d in sorted(pen.mesafe.unique()):
                k = (pen.mesafe != d).values
                mm = joblib.load(_kopya(m)); mm.fit(Xall[k], pen.etiket[k])
                yp = mm.predict(Xall[~k]); ff.append(olc(pen.etiket[~k], yp))
            e4.append({"tohum": tohum, "model": ad, "bolme": "mesafe dışarıda", **pd.DataFrame(ff).mean().to_dict()})
        for ad in ("PDR eşiği",):
            k = (tr.senaryo != "S4").values
            b2 = PdrEsigi().fit(Xtr[k], ytr[k], gtr[k]); yp = b2.predict(Xte)
            r = olc(yte, yp); r["far_S4"] = float(np.mean(yp[(te.senaryo == "S4").values] == 1))
            e4.append({"tohum": tohum, "model": ad, "bolme": "S4'süz eğitim", **r})
            yp = base.predict(Xall.iloc[ri_te])
            e4.append({"tohum": tohum, "model": ad, "bolme": "rastgele pencere", **olc(pen.etiket.iloc[ri_te], yp)})

        # ---------------- E5: öznitelik önemi, ablasyon, maliyet
        pi = permutation_importance(rf.best_estimator_, Xte, yte, scoring="f1_macro", n_repeats=10, random_state=tohum, n_jobs=4)
        for f, mu, sd in zip(OZNITELIKLER, pi.importances_mean, pi.importances_std):
            e5.append({"tohum": tohum, "tur": "permutasyon", "oznitelik": f, "deger": mu, "std": sd})
        for f, v in zip(OZNITELIKLER, rf.best_estimator_.named_steps["rf"].feature_importances_):
            e5.append({"tohum": tohum, "tur": "safsizlik", "oznitelik": f, "deger": v, "std": 0})
        kumeler = {"yalnızca F4 (PDR)": ["F4_pdr"],
                   "F1-F8 (v1)": OZNITELIKLER[:8],
                   "F10 hariç": [f for f in OZNITELIKLER if f != "F10_bant_farki"],
                   "F4 hariç": [f for f in OZNITELIKLER if f != "F4_pdr"],
                   "F1,F2 (SNR) hariç": [f for f in OZNITELIKLER if f not in ("F1_snr_ort", "F2_snr_std")],
                   "F7,F8 (Δ) hariç": [f for f in OZNITELIKLER if f not in ("F7_dsnr", "F8_dpdr")],
                   "tümü": OZNITELIKLER}
        for ad, fs in kumeler.items():
            mm = joblib.load(_kopya(rf.best_estimator_)); mm.fit(Xtr[fs], ytr)
            r = olc(yte, mm.predict(Xte[fs])); r["far_S4"] = float(np.mean(mm.predict(Xte[fs])[(te.senaryo == "S4").values] == 1))
            e5.append({"tohum": tohum, "tur": "ablasyon", "oznitelik": ad, "deger": r["makro_f1"], "std": r["far_S4"], "far": r["far"]})
        if tohum == 42:
            mal = {}
            for ad, m in modeller.items():
                if ad == "PDR eşiği":
                    mal[ad] = {"ms": tahmin_suresi_ms(m, Xte), "kb": 0.0}
                else:
                    m.set_params(**({"rf__n_jobs": 1} if ad == "Random Forest" else {}))
                    mal[ad] = {"ms": tahmin_suresi_ms(m, Xte), "kb": boyut_kb(m, ad.replace(" ", "_"))}
                    if ad == "SVM": mal[ad]["destek_vektoru"] = int(m.named_steps["svm"].n_support_.sum())
            rapor["maliyet"] = mal
        print(f"tohum {tohum} bitti ({time.time()-t0:.0f} s)", flush=True)

    S = pd.DataFrame(sonuclar); S.to_csv(f"{CIKTI}/e3_sonuclar.csv", index=False)
    E4 = pd.DataFrame(e4); E4.to_csv(f"{CIKTI}/e4_sonuclar.csv", index=False)
    E5 = pd.DataFrame(e5); E5.to_csv(f"{CIKTI}/e5_sonuclar.csv", index=False)
    rapor["mcnemar_t42"] = mcn
    rapor["sure_s"] = time.time() - t0
    json.dump(rapor, open(f"{CIKTI}/rapor.json", "w"), indent=1, ensure_ascii=False, default=str)
    grafikler(S, E5)
    print(S.groupby("model")[["makro_f1", "far", "far_S4", "duyarlilik"]].agg(["mean", "std"]).round(3))


def _kopya(m):
    yol = f"{CIKTI}/_tmp.joblib"; joblib.dump(m, yol); return yol


def grafikler(S, E5):
    pak = pd.read_csv(f"{CIKTI}/paket_ozeti_t42.csv")
    fig, ax = plt.subplots(1, 3, figsize=(12, 3.8), sharey=True)
    for a, s in zip(ax, ("S1", "S2", "S3")):
        q = pak[(pak.senaryo == s) & (pak.ortam == "sakin")]
        for j in sorted(q.jsr.unique()):
            r = q[q.jsr == j]; a.plot(r.mesafe / 1000, r.pdr_ilk, marker="o", label=f"JSR {j} dB")
        n = pak[(pak.senaryo == "S0") & (pak.ortam == "sakin")]
        a.plot(n.mesafe / 1000, n.pdr_ilk, "k--", label="S0 (normal)")
        a.set_title(s); a.set_xlabel("Mesafe (km)"); a.grid(alpha=0.3)
    ax[0].set_ylabel("PDR (ilk gönderim)"); ax[-1].legend(fontsize=7)
    plt.tight_layout(); plt.savefig(f"{CIKTI}/e2_pdr_mesafe.png", dpi=150); plt.close()
    p = E5[(E5.tur == "permutasyon")].groupby("oznitelik").deger.agg(["mean", "std"]).sort_values("mean")
    plt.figure(figsize=(6, 3.6)); plt.barh(p.index, p["mean"], xerr=p["std"]); plt.xlabel("Permütasyon önemi (makro F1 düşüşü)")
    plt.grid(alpha=0.3, axis="x"); plt.tight_layout(); plt.savefig(f"{CIKTI}/e5_oznitelik_onemi.png", dpi=150); plt.close()


if __name__ == "__main__":
    calistir()
