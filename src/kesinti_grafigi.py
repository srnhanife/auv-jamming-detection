"""G14: Kesinti türleri ve S1-S5 farkı (sunum figürü).

Aynı mesafe, aynı JSR ve aynı ortamda S0-S5 benzetilir. Üç şey gösterilir:
  (a) paket şeridi: kaybın zamandaki deseni (sürekli / serpiştirilmiş / periyodik patlama),
  (b) spektrum doluluğu: karıştırıcı hangi frekansları kapatıyor,
  (c) kayıp ölçütleri ve F10 dağılımı: S1 ile S5'in veri kaybı aynı, F10'u farklı.
Tez deneylerini değiştirmez; yalnızca grup_benzet'i okur.
Kullanım: python3 src/kesinti_grafigi.py  -> sonuclar/sunum/G14_kesinti_turleri.png
"""
import os, sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from simulasyon import grup_benzet

D_M, JSR_DB, ORTAM, RL_DIP, N = 2000, 0.0, "orta", 6.0, 300
SIRA = ["S0", "S4", "S2", "S3", "S1", "S5"]
AD = {"S0": "S0 normal", "S4": "S4 fırtına (saldırı yok)", "S2": "S2 rastgele aralıklı",
      "S3": "S3 periyodik tarama", "S1": "S1 sürekli, bant içi", "S5": "S5 sürekli, geniş bant"}
RENK = {"S0": "#16a34a", "S4": "#0ea5e9", "S2": "#f59e0b", "S3": "#8b5cf6", "S1": "#dc2626", "S5": "#db2777"}


def benzet(sen, tohum=11):
    rng = np.random.default_rng(tohum)
    ortam = "firtinali" if sen == "S4" else ORTAM
    return grup_benzet("S0" if sen == "S4" else sen, D_M, JSR_DB, ortam, RL_DIP, N, rng)


def patlamalar(kayip):
    kos, out = 0, []
    for k in kayip:
        if k: kos += 1
        elif kos: out.append(kos); kos = 0
    if kos: out.append(kos)
    return out


def spektrum_bantlari(sen):
    if sen == "S1": return [(10, 14)]
    if sen == "S2": return [(10, 14)]                 # %40 paketlerde açık
    if sen == "S3": return [(6, 18)]                  # 2 kHz'lik dar bant bu aralığı tarar
    if sen == "S5": return [(6, 20)]
    return []


def main():
    kok = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    cikti = os.path.join(kok, "sonuclar", "sunum"); os.makedirs(cikti, exist_ok=True)
    R = {s: benzet(s) for s in SIRA}

    fig = plt.figure(figsize=(16, 10.5))
    gs = fig.add_gridspec(3, 2, height_ratios=[1.25, 1, 1], hspace=0.55, wspace=0.18)
    fig.suptitle(f"Kesinti türleri: kayıp ZAMANDA nasıl dağılıyor, karıştırıcı FREKANSTA nereyi kapatıyor?\n"
                 f"(d = {D_M/1000:.0f} km, JSR = {JSR_DB:.0f} dB, {N} paket; S4 fırtınalı ortam, diğerleri orta ortam)",
                 fontsize=14, fontweight="bold")

    # (a) paket şeritleri
    ax = fig.add_subplot(gs[0, :])
    gost = 150
    for i, s in enumerate(SIRA):
        r = R[s]; y = len(SIRA) - 1 - i
        for p in range(gost):
            if r["ilk_gonderim_ok"][p]: c = "#22c55e"
            elif r["teslim"][p]: c = "#f59e0b"
            else: c = "#dc2626"
            ax.add_patch(Rectangle((p, y + 0.12), 0.92, 0.76, color=c, lw=0))
        ax.text(-2, y + 0.5, AD[s], ha="right", va="center", fontsize=11, color=RENK[s], fontweight="bold")
    ax.set_xlim(0, gost); ax.set_ylim(0, len(SIRA)); ax.set_yticks([])
    ax.set_xlabel("paket sırası (zaman →)")
    ax.set_title("(a) Paket şeridi: kayıp zamanda nasıl dağılıyor?", fontsize=11, loc="left")
    ax.legend(handles=[Rectangle((0, 0), 1, 1, color="#22c55e"), Rectangle((0, 0), 1, 1, color="#f59e0b"),
                       Rectangle((0, 0), 1, 1, color="#dc2626")],
              labels=["ilk gönderimde ulaştı", "ARQ yeniden gönderimle ulaştı", "kayıp (4 gönderim de başarısız)"],
              ncol=3, fontsize=9, loc="lower right", bbox_to_anchor=(1, 1.0), frameon=False)
    for sp in ["top", "right", "left"]: ax.spines[sp].set_visible(False)

    # (b) spektrum doluluğu
    ax = fig.add_subplot(gs[1, 0])
    ax.axvspan(10, 14, color="#38bdf8", alpha=0.25); ax.axvspan(16, 20, color="#94a3b8", alpha=0.25)
    ax.text(12, len(SIRA) - 0.15, "sinyal bandı", ha="center", fontsize=9, color="#0369a1")
    ax.text(18, len(SIRA) - 0.15, "izleme bandı (F10)", ha="center", fontsize=9, color="#475569")
    for i, s in enumerate(SIRA):
        y = len(SIRA) - 1 - i
        for a, b in spektrum_bantlari(s):
            ax.add_patch(Rectangle((a, y + 0.2), b - a, 0.6, color=RENK[s], alpha=0.85 if s != "S3" else 0.35))
        if s == "S3":
            for k in range(6): ax.add_patch(Rectangle((6 + 2 * k, y + 0.2), 2, 0.6, fill=False, ec=RENK[s], lw=0.8))
            ax.text(18.3, y + 0.5, "2 kHz pencere\n25 pakette tarar", fontsize=8, va="center")
        if s == "S2": ax.text(14.3, y + 0.5, "paketlerin %40'ında açık", fontsize=8, va="center")
        if s == "S4": ax.text(4.3, y + 0.5, "karıştırıcı yok; gürültü tüm bantlarda artar", fontsize=8, va="center")
        if s == "S0": ax.text(4.3, y + 0.5, "karıştırıcı yok", fontsize=8, va="center")
    ax.set_xlim(4, 22); ax.set_ylim(0, len(SIRA) + 0.3)
    ax.set_yticks([len(SIRA) - 1 - i + 0.5 for i in range(len(SIRA))]); ax.set_yticklabels(SIRA)
    ax.set_xlabel("frekans (kHz)")
    ax.set_title("(b) Karıştırıcının kapladığı frekanslar", fontsize=11, loc="left")

    # (c) kayıp ölçütleri
    ax = fig.add_subplot(gs[1, 1])
    ilk = [100 * (1 - R[s]["ilk_gonderim_ok"].mean()) for s in SIRA]
    kal = [100 * (1 - R[s]["teslim"].mean()) for s in SIRA]
    x = np.arange(len(SIRA)); w = 0.38
    ax.bar(x - w / 2, ilk, w, color=[RENK[s] for s in SIRA], alpha=0.45, label="ilk gönderim kaybı")
    ax.bar(x + w / 2, kal, w, color=[RENK[s] for s in SIRA], label="kalıcı kayıp (ARQ sonrası)")
    for i, s in enumerate(SIRA):
        pl = patlamalar(1 - R[s]["teslim"]); m = np.mean(pl) if pl else 0
        ax.text(i, max(ilk[i], kal[i]) + 3, f"ort. patlama\n{m:.1f} paket", ha="center", fontsize=8)
    ax.set_xticks(x); ax.set_xticklabels(SIRA); ax.set_ylim(0, 125); ax.set_ylabel("%")
    ax.legend(fontsize=8, loc="upper left")
    ax.set_title("(c) Veri kaybı: S1 ve S5 aynı (≈%100), fark burada görünmez", fontsize=11, loc="left")

    # (d) F10 dağılımı
    ax = fig.add_subplot(gs[2, :])
    veri = [R[s]["bant_farki_db"] for s in SIRA]
    try:
        bp = ax.boxplot(veri, orientation="horizontal", patch_artist=True, widths=0.6, showfliers=False)
    except TypeError:                                   # matplotlib < 3.10
        bp = ax.boxplot(veri, vert=False, patch_artist=True, widths=0.6, showfliers=False)
    for p, s in zip(bp["boxes"], SIRA): p.set_facecolor(RENK[s]); p.set_alpha(0.7)
    ax.set_yticks(range(1, len(SIRA) + 1)); ax.set_yticklabels([AD[s] for s in SIRA])
    ax.invert_yaxis(); ax.axvline(0, color="k", lw=0.6)
    ax.set_xlabel("F10 = sinyal bandı gürültü tabanı − izleme bandı gürültü tabanı (dB)")
    m1, m5 = np.mean(R["S1"]["bant_farki_db"]), np.mean(R["S5"]["bant_farki_db"])
    ax.set_title(f"(d) Ayırt eden özellik F10: S1 ort. {m1:.1f} dB (yalnız sinyal bandı dolu) ↔ S5 ort. {m5:.1f} dB "
                 f"(izleme bandı da dolu → fırtına gibi görünür)", fontsize=11, loc="left")

    yol = os.path.join(cikti, "G14_kesinti_turleri.png")
    fig.savefig(yol, dpi=150, bbox_inches="tight"); print(yol)
    for s in SIRA:
        pl = patlamalar(1 - R[s]["teslim"])
        print(s, f"ilk={100*(1-R[s]['ilk_gonderim_ok'].mean()):.0f}% kalici={100*(1-R[s]['teslim'].mean()):.0f}% "
                 f"patlama={np.mean(pl) if pl else 0:.1f} F10={np.mean(R[s]['bant_farki_db']):.1f}")


if __name__ == "__main__":
    main()
