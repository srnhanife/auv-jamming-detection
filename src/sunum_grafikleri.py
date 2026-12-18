"""
sunum_grafikleri.py
Final sunumu (O12) için grafikler: pilot sonuçlarından (sonuclar/o9) ve Gazebo senaryo
geometrisiyle yapılan etki alanı analizinden.
Kullanım: python src/sunum_grafikleri.py        Çıktılar: sonuclar/sunum/
Etki alanı analizi: alıcı (0,0), verici (2 km, 0); saldırgan 31x31 ızgaranın her noktasına
konur (±6 km), JSR geometriden (SL=150, SL_J=145 dB) hesaplanır, her noktada 200 paket
benzetilir, PDR ve RF (F1-F10, S0-S5 ile eğitilmiş) tespit oranı ölçülür.
Not: Bu dosya YZ (Claude) desteğiyle yazılmıştır; öğrenci tarafından okunup test edilmelidir.
"""
import os, sys, json, time, warnings
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

sys.argv = sys.argv[:1]
from simulasyon import grup_benzet, SL
from kanal_modeli import yol_genlikleri, snr_db
from oznitelik import pencerele, OZNITELIKLER
from veri_uret import uret, RL_DIP
from ek_genis_bant import s5_uret, rf as rf_modeli

warnings.filterwarnings("ignore")
KAYNAK, CIKTI = "sonuclar/o9", "sonuclar/sunum"
os.makedirs(CIKTI, exist_ok=True)
plt.rcParams.update({"font.size": 12, "axes.titlesize": 13, "axes.grid": True, "grid.alpha": 0.3,
                     "figure.dpi": 100, "savefig.dpi": 200, "savefig.bbox": "tight"})
RENK = {"S0": "#2e7d32", "S1": "#c62828", "S2": "#ef6c00", "S3": "#6a1b9a", "S4": "#1565c0", "S5": "#ad1457"}
AD = {"S0": "S0 normal", "S1": "S1 sabit", "S2": "S2 rastgele aralıklı", "S3": "S3 frekans taramalı",
      "S4": "S4 normal (fırtınalı)", "S5": "S5 geniş bant"}
MODEL_RENK = {"PDR eşiği": "#9e9e9e", "SVM": "#42a5f5", "Random Forest": "#1b5e20"}
OZET = {}


def kaydet(ad):
    plt.savefig(os.path.join(CIKTI, ad)); plt.close(); print("  ", ad)


# ---------------------------------------------------------------- G1 kanal doğrulama
def g1():
    r = json.load(open(f"{KAYNAK}/rapor.json"))["E1"]
    fig, ax = plt.subplots(1, 2, figsize=(12, 4.3))
    d = np.linspace(200, 6000, 200)
    ax[0].plot(d / 1000, [snr_db(x, 12.0, 150, 4000) for x in d], color="tab:blue", lw=2.5)
    for k, v in r["snr_km"].items():
        ax[0].plot(float(k), v, "o", color="tab:blue"); ax[0].annotate(f"{v:.1f} dB", (float(k), v),
                                                                       textcoords="offset points", xytext=(5, 6))
    ax[0].set(xlabel="verici–alıcı mesafesi (km)", ylabel="SNR (dB)",
              title="Karıştırma yokken SNR (Thorp, k=1,5, 12 kHz)")
    b = pd.DataFrame(r["ber"])
    ax[1].semilogy(b.ebn0, b.teorik, "-", color="k", label="teorik BPSK")
    ax[1].semilogy(b.ebn0, b.sim, "o", color="tab:red", ms=8, label="benzetim")
    ax[1].set(xlabel="Eb/N0 (dB)", ylabel="BER", title="Benzetim doğrulaması: BER")
    ax[1].legend()
    kaydet("G1_kanal_dogrulama.png")


# ---------------------------------------------------------------- G2 haberleşmeye etki
def g2():
    p = pd.concat([pd.read_csv(f"{KAYNAK}/paket_ozeti_t{t}.csv") for t in range(42, 47)])
    fig, ax = plt.subplots(1, 3, figsize=(16, 4.6))
    kol = [("pdr_ilk", "İlk gönderimde teslim oranı (PDR)"), ("teslim_arq", "ARQ sonrası teslim oranı"),
           ("gecikme_s", "Ortalama paket gecikmesi (s)")]
    for i, (k, t) in enumerate(kol):
        for s in ("S1", "S2", "S3"):
            g = p[p.senaryo == s].groupby("jsr")[k].mean()
            ax[i].plot(g.index, g.values, "o-", color=RENK[s], lw=2.2, label=AD[s])
        for s, ls in (("S0", "--"), ("S4", ":")):
            ax[i].axhline(p[p.senaryo == s][k].mean(), color=RENK[s], ls=ls, lw=2, label=AD[s])
        ax[i].set(xlabel="JSR (dB)", title=t); ax[i].set_xticks([-15, -10, -5, 0])
    ax[0].legend(fontsize=9)
    kaydet("G2_haberlesmeye_etki_jsr.png")
    g = p[p.senaryo.isin(["S0", "S1"])].groupby(["senaryo", "jsr"])[["pdr_ilk", "teslim_arq", "gecikme_s"]].mean()
    OZET["G2"] = g.round(3).reset_index().to_dict("records")

    s1 = p[p.senaryo == "S1"].groupby(["mesafe", "jsr"]).pdr_ilk.mean().unstack()
    fig, ax = plt.subplots(figsize=(7, 4.6))
    im = ax.imshow(s1.values, cmap="RdYlGn", vmin=0, vmax=1, aspect="auto", origin="lower")
    ax.set_xticks(range(len(s1.columns)), [f"{c}" for c in s1.columns])
    ax.set_yticks(range(len(s1.index)), [f"{m/1000:g}" for m in s1.index])
    for i in range(s1.shape[0]):
        for j in range(s1.shape[1]):
            ax.text(j, i, f"{s1.values[i, j]:.2f}", ha="center", va="center", fontsize=10)
    ax.set(xlabel="JSR (dB)", ylabel="verici–alıcı mesafesi (km)", title="S1 sabit karıştırma: PDR")
    ax.grid(False); plt.colorbar(im, label="PDR")
    kaydet("G3_S1_pdr_mesafe_jsr.png")


# ---------------------------------------------------------------- G4-G5 etki alanı haritaları
def alinan(sl, d):
    a = yol_genlikleri(max(d, 50.0), 12.0, rl_dip_db=RL_DIP)
    return sl + 10 * np.log10(np.sum(a ** 2))


def g4():
    print("  etki alanı ızgarası hesaplanıyor (birkaç dakika)...")
    pen, _ = uret(42)
    pen = pd.concat([pen, s5_uret(42, pen.grup.max() + 1)], ignore_index=True)
    kotu = {"F1_snr_ort": pen["F1_snr_ort"].min(), "F2_snr_std": pen["F2_snr_std"].max(), "F3_pilot_ber": 0.5}
    rf = rf_modeli(42).fit(pen[OZNITELIKLER].fillna(kotu), pen.etiket)
    TX, SLJ, N = (2000.0, 0.0), 145.0, 31
    xs = np.linspace(-6000, 6000, N)
    d_tx = np.hypot(*TX)
    S = alinan(SL, d_tx)
    rng = np.random.default_rng(2027)
    sonuc = {}
    for s in ("S1", "S2", "S3", "S5"):
        pdr = np.zeros((N, N)); tes = np.zeros((N, N))
        for i, y in enumerate(xs):
            for j, x in enumerate(xs):
                jsr = float(np.clip(alinan(SLJ, np.hypot(x, y)) - S, -30, 10))
                k = grup_benzet(s, d_tx, jsr, "orta", RL_DIP, 200, rng)
                w = pencerele(k)
                pdr[i, j] = k["ilk_gonderim_ok"].mean()
                tes[i, j] = rf.predict(w[OZNITELIKLER].fillna(kotu)).mean()
        sonuc[s] = (pdr, tes)
    # normal referans: karıştırıcı yok -> PDR ve yanlış alarm
    k = grup_benzet("S0", d_tx, 0, "orta", RL_DIP, 3000, rng)
    pdr0 = k["ilk_gonderim_ok"].mean()
    far0 = rf.predict(pencerele(k)[OZNITELIKLER].fillna(kotu)).mean()
    OZET["S0_referans"] = {"pdr": round(float(pdr0), 3), "rf_yanlis_alarm": round(float(far0), 3)}

    ext = [-6, 6, -6, 6]
    for anahtar, baslik, dosya, cmap in ((0, "Haberleşmeye etki: PDR (saldırganın konumuna göre)",
                                          "G4_etki_alani_pdr.png", "RdYlGn"),
                                         (1, "Tespit: RF'nin karıştırma alarmı verme oranı",
                                          "G5_tespit_alani_rf.png", "Reds")):
        fig, ax = plt.subplots(1, 4, figsize=(19, 5))
        for a, s in zip(ax, ("S1", "S2", "S3", "S5")):
            Z = sonuc[s][anahtar]
            im = a.imshow(Z, extent=ext, origin="lower", cmap=cmap, vmin=0, vmax=1)
            seviye = 0.5 * pdr0 if anahtar == 0 else 0.5
            cs = a.contour(xs / 1000, xs / 1000, Z, levels=[seviye], colors="k", linewidths=2)
            a.plot(0, 0, "s", color="lime", mec="k", ms=11); a.plot(TX[0] / 1000, 0, "o", color="gold", mec="k", ms=10)
            a.set(title=AD[s], xlabel="x (km)"); a.grid(False)
        ax[0].set_ylabel("y (km)")
        fig.colorbar(im, ax=ax, shrink=0.85, label="PDR" if anahtar == 0 else "alarm oranı")
        fig.suptitle(baslik + "  —  ■ alıcı, ● verici (2 km); siyah çizgi: "
                     + ("PDR normalin yarısına düştüğü sınır" if anahtar == 0 else "%50 alarm sınırı"), fontsize=13)
        kaydet(dosya)
    # yarıçaplar: alıcıdan verici yönünün tersine (−x) eksen boyunca
    yari = {}
    orta = N // 2
    for s in sonuc:
        pdr, tes = sonuc[s]
        r = np.abs(xs[:orta + 1])[::-1]
        p_hat, t_hat = pdr[orta, :orta + 1][::-1], tes[orta, :orta + 1][::-1]
        yari[s] = {"etki_yaricapi_km": float(r[p_hat < 0.5 * pdr0].max() / 1000) if (p_hat < 0.5 * pdr0).any() else 0.0,
                   "tespit_yaricapi_km": float(r[t_hat >= 0.5].max() / 1000) if (t_hat >= 0.5).any() else 0.0}
    OZET["yaricap"] = yari
    np.savez(os.path.join(CIKTI, "etki_alani.npz"), xs=xs, **{f"{s}_pdr": v[0] for s, v in sonuc.items()},
             **{f"{s}_rf": v[1] for s, v in sonuc.items()})


# ---------------------------------------------------------------- G6-G8 tespit başarımı
def g6():
    e = pd.read_csv(f"{KAYNAK}/e3_sonuclar.csv")
    m = e.groupby("model")[["makro_f1", "duyarlilik", "far"]].agg(["mean", "std"])
    sira = ["PDR eşiği", "SVM", "Random Forest"]
    fig, ax = plt.subplots(figsize=(10, 4.8))
    gen = 0.26
    for i, (k, t) in enumerate((("makro_f1", "Makro F1"), ("duyarlilik", "Duyarlılık"), ("far", "Yanlış alarm (FAR)"))):
        for j, mod in enumerate(sira):
            v, sd = m.loc[mod, (k, "mean")], m.loc[mod, (k, "std")]
            ax.bar(i + (j - 1) * gen, v, gen, yerr=sd, capsize=4, color=MODEL_RENK[mod], label=mod if i == 0 else None)
            ax.text(i + (j - 1) * gen, v + sd + 0.02, f"{v:.3f}", ha="center", fontsize=10)
    ax.set_xticks(range(3), ["Makro F1 ↑", "Duyarlılık ↑", "Yanlış alarm ↓"]); ax.set_ylim(0, 1.1)
    ax.axhline(0.85, color="k", ls="--", lw=1); ax.text(2.45, 0.86, "H1 hedefi F1 ≥ 0,85", ha="right", fontsize=9)
    ax.set_title("Tespit başarımı (5 tohum ortalaması ± std, koşul grubu bazlı bölme)"); ax.legend()
    kaydet("G6_model_karsilastirma.png")
    OZET["G6"] = {f"{a}_{b}": v for (a, b), v in m.round(3).to_dict().items()}

    fig, ax = plt.subplots(figsize=(10, 4.6))
    kol = [("duyarlilik_S1", "S1 duyarlılık"), ("duyarlilik_S2", "S2 duyarlılık"),
           ("duyarlilik_S3", "S3 duyarlılık"), ("far_S0", "S0 yanlış alarm"), ("far_S4", "S4 yanlış alarm")]
    mm = e.groupby("model")[[k for k, _ in kol]].mean()
    for j, mod in enumerate(sira):
        ax.bar(np.arange(len(kol)) + (j - 1) * gen, mm.loc[mod].values, gen, color=MODEL_RENK[mod], label=mod)
    ax.set_xticks(range(len(kol)), [t for _, t in kol]); ax.set_ylim(0, 1.05); ax.legend()
    ax.set_title("Senaryo bazında: RF fırtınalı normal ortamı (S4) karıştırma sanmıyor")
    kaydet("G7_senaryo_bazinda.png")


def g8():
    e = pd.read_csv(f"{KAYNAK}/e5_sonuclar.csv")
    p = e[e.tur == "permutasyon"].groupby("oznitelik").deger.mean().sort_values()
    a = e[e.tur == "ablasyon"].groupby("oznitelik").deger.mean().sort_values()
    fig, ax = plt.subplots(1, 2, figsize=(15, 4.8))
    ax[0].barh(p.index, p.values, color=["#ad1457" if "F10" in i else "#607d8b" for i in p.index])
    ax[0].set(title="Permütasyon önemi (F1 düşüşü)", xlabel="Δ makro F1")
    ax[1].barh(a.index, a.values, color=["#1b5e20" if i == "tümü" else "#90a4ae" for i in a.index])
    for i, v in enumerate(a.values):
        ax[1].text(v + 0.005, i, f"{v:.3f}", va="center", fontsize=10)
    ax[1].set(title="Ablasyon: öznitelik kümesine göre makro F1", xlim=(0.4, 1.0))
    kaydet("G8_oznitelik_onemi.png")


def g9():
    e = pd.read_csv(f"{KAYNAK}/ek_genis_bant/e4e_sonuclar.csv")
    g = e.groupby(["deney", "model", "oznitelik"])[["makro_f1", "far", "duyarlilik_S5"]].mean().reset_index()
    g["et"] = g.model.str.replace("Random Forest", "RF") + " (" + g.oznitelik + ")"
    fig, ax = plt.subplots(1, 2, figsize=(15, 4.6), sharey=True)
    for a, (dn, gg) in zip(ax, g.groupby("deney")):
        x = np.arange(len(gg))
        a.bar(x - 0.27, gg.makro_f1, 0.27, label="makro F1", color="#1b5e20")
        a.bar(x, gg.duyarlilik_S5, 0.27, label="S5 duyarlılık", color="#ad1457")
        a.bar(x + 0.27, gg.far, 0.27, label="yanlış alarm", color="#9e9e9e")
        a.set_xticks(x, gg.et, fontsize=10); a.set_title(dn); a.set_ylim(0, 1.05)
    ax[0].legend()
    fig.suptitle("Ek deney E4e: geniş bantlı karıştırma (S5) ve F10 bağımlılığı (5 tohum)")
    kaydet("G9_genis_bant_S5.png")


if __name__ == "__main__":
    t = time.time()
    g1(); g2(); g6(); g8(); g9(); g4()
    json.dump(OZET, open(os.path.join(CIKTI, "ozet.json"), "w"), ensure_ascii=False, indent=1, default=float)
    print(f"bitti: {time.time()-t:.0f} s")
