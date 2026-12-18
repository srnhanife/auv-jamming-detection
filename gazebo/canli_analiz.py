"""
canli_analiz.py
Gazebo (Ignition) üzerinde tez benzetiminin canlı gösterimi.

Ne yapar?
  1. Tezdeki veriyle (S0-S5, veri_uret.uret + ek_genis_bant.s5_uret) bir RF (F1-F10) modeli
     ve PDR eşiği temel yöntemini eğitir (ilk çalıştırmada; sonra önbellekten yükler).
  2. Verici, alıcı ve saldırgan AUV'leri bir senaryo akışı boyunca hareket ettirir:
        S0 normal -> S1 sabit -> S2 rastgele aralıklı -> S3 frekans taramalı
        -> S4 normal (fırtınalı) -> S5 geniş bant
  3. Her adımda araçların konumundan mesafeleri ve JSR'yi hesaplar, paketleri tezdeki
     simulasyon.grup_benzet ile üretir, 10 paketlik pencereden F1-F10 özniteliklerini çıkarır
     ve RF ile PDR eşiğine karıştırma var mı diye sorar.
  4. Araç konumlarını, karıştırıcının etki küresini ve alarm lambasını Gazebo'da günceller;
     SINR/JSR, PDR, RF olasılığı ve senaryo bazında başarımı canlı bir pencerede çizer.
  5. Bitince (veya pencere kapatılınca / Ctrl+C) gazebo/kayitlar/ altına CSV ve PNG kaydeder.

Kullanım (depo kök dizininde):
  python3 gazebo/canli_analiz.py                 # Gazebo açıkken
  python3 gazebo/canli_analiz.py --gazebo-yok    # yalnızca analiz paneli (Gazebo olmadan deneme)
  python3 gazebo/canli_analiz.py --senaryo S1    # tek senaryo
  python3 gazebo/canli_analiz.py --dongu         # akışı sürekli tekrarla

JSR hesabı (geometriden): S = SL + 10log10(sum a_i^2), J = SL_J + 10log10(sum b_i^2),
JSR = J - S; a_i, b_i: kanal_modeli.yol_genlikleri ile verici-alıcı ve saldırgan-alıcı
yatay mesafeleri için üç yolun genlikleri. Diğer tüm varsayımlar Bölüm 3 ile aynıdır.
Not: Bu dosya YZ (Claude) desteğiyle yazılmıştır; öğrenci tarafından okunup test edilmelidir.
"""
import argparse, math, os, re, shlex, shutil, subprocess, sys, time, warnings
from datetime import datetime

KOK = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(KOK, "src"))
os.chdir(KOK)                 # tez modülleri göreli yol (sonuclar/o9) kullanıyor
warnings.filterwarnings("ignore")

import numpy as np
import pandas as pd

ap = argparse.ArgumentParser(description="Tez benzetiminin Gazebo üzerinde canlı gösterimi")
ap.add_argument("--gazebo-yok", action="store_true", help="Gazebo'ya bağlanma, yalnızca paneli göster")
ap.add_argument("--hiz", type=float, default=0.5, help="bir adımın gerçek süresi (s), varsayılan 0.5")
ap.add_argument("--faz-suresi", type=int, default=60, help="her senaryonun adım sayısı, varsayılan 60")
ap.add_argument("--senaryo", choices=["S0", "S1", "S2", "S3", "S4", "S5"], help="yalnızca bu senaryo")
ap.add_argument("--dongu", action="store_true", help="akışı sürekli tekrarla")
ap.add_argument("--tohum", type=int, default=7, help="canlı benzetimin rastgele tohumu")
ap.add_argument("--yeniden-egit", action="store_true", help="model önbelleğini yok say")
ARG = ap.parse_args()
sys.argv = sys.argv[:1]       # tez modülleri içe aktarılırken argv'yi okuyor

import joblib, sklearn
import matplotlib
import matplotlib.pyplot as plt
from matplotlib.patches import Circle

from simulasyon import grup_benzet, SL, T_PAKET
from kanal_modeli import yol_genlikleri
from oznitelik import pencerele, OZNITELIKLER
from veri_uret import uret, RL_DIP
from ek_genis_bant import s5_uret, rf as rf_modeli
from deneyler import PdrEsigi

# ----------------------------------------------------------------- ayarlar
SL_J = 145.0                  # saldırgan kaynak seviyesi (dB re 1 uPa @ 1 m)
DERINLIK = 50.0               # tüm araçlar 50 m derinlikte (kanal_modeli varsayılanı)
ADIM_PAKET = 5                # her adımda 5 yeni paket (pencere kayması, Bölüm 3)
W = 10                        # pencere uzunluğu (paket)
OLCEK_XY, OLCEK_Z = 100.0, 20.0   # yalnızca görsel ölçek (Gazebo metresi başına gerçek metre)
GIZLI = (0.0, 0.0, -10000.0)
ALARM_ESIK = 0.5

ADLAR = {"S0": "S0 Normal haberleşme", "S1": "S1 Sabit karıştırma", "S2": "S2 Rastgele aralıklı",
         "S3": "S3 Frekans taramalı", "S4": "S4 Normal (fırtınalı)", "S5": "S5 Geniş bant"}
# (senaryo, ortam, saldırganın başlangıç ve bitiş noktası: (yarıçap m, açı derece))
AKIS = [("S0", "sakin", (8000, 70), (8000, 70)),
        ("S1", "orta", (8000, 70), (1500, 40)),
        ("S2", "orta", (1500, 40), (2000, -20)),
        ("S3", "orta", (2000, -20), (2500, -80)),
        ("S4", "firtinali", (2500, -80), (8000, -120)),
        ("S5", "orta", (8000, -120), (1500, -170))]
if ARG.senaryo:
    AKIS = [a for a in AKIS if a[0] == ARG.senaryo]
    if ARG.senaryo in ("S0", "S4"):
        AKIS = [(AKIS[0][0], AKIS[0][1], (6000, 60), (6000, 60))]
    else:
        AKIS = [(AKIS[0][0], AKIS[0][1], (6000, 60), (1500, 20))]
RENK = {"S0": "#2e7d32", "S1": "#c62828", "S2": "#ef6c00", "S3": "#6a1b9a", "S4": "#1565c0", "S5": "#ad1457"}


# ----------------------------------------------------------------- model
def model_hazirla():
    yol = os.path.join(KOK, "gazebo", "model_onbellek.joblib")
    if os.path.exists(yol) and not ARG.yeniden_egit:
        d = joblib.load(yol)
        if d.get("sklearn") == sklearn.__version__:
            print("Model önbellekten yüklendi:", yol)
            return d
    print("Model eğitiliyor (S0-S5, tohum 42; yaklaşık 10-30 s)...")
    t = time.time()
    pen, _ = uret(42)
    pen = pd.concat([pen, s5_uret(42, pen.grup.max() + 1)], ignore_index=True)
    kotu = {"F1_snr_ort": float(pen["F1_snr_ort"].min()), "F2_snr_std": float(pen["F2_snr_std"].max()),
            "F3_pilot_ber": 0.5}
    X = pen[OZNITELIKLER].fillna(kotu)
    rf = rf_modeli(42).fit(X, pen.etiket)
    pdr = PdrEsigi().fit(X, pen.etiket, pen.grup)
    d = {"rf": rf, "pdr": pdr, "kotu": kotu, "sklearn": sklearn.__version__, "n_pencere": len(pen)}
    joblib.dump(d, yol)
    print(f"Model hazır: {len(pen)} pencere, PDR eşiği tau={pdr.tau:.2f}, {time.time()-t:.1f} s")
    return d


# ----------------------------------------------------------------- Gazebo köprüsü
class GazeboKopru:
    """ign/gz komut satırı servisleriyle araç konumlarını ve işaretçileri günceller."""

    def __init__(self):
        self.acik = False
        self.cli = "ign" if shutil.which("ign") else ("gz" if shutil.which("gz") else None)
        if self.cli is None:
            print("UYARI: 'ign' veya 'gz' komutu bulunamadı; Gazebo güncellemesi kapalı.")
            return
        self.msg = "ignition.msgs" if self.cli == "ign" else "gz.msgs"
        try:
            cikti = subprocess.run([self.cli, "service", "-l"], capture_output=True, text=True, timeout=15).stdout
        except Exception as e:
            print("UYARI: servis listesi alınamadı:", e)
            return
        m = re.search(r"/world/([^/\s]+)/set_pose\b", cikti)
        if not m:
            print("UYARI: Gazebo dünyası bulunamadı. Önce 'ign gazebo .../tez_simulasyonu.sdf' çalışıyor olmalı\n"
                  "       ve bu terminalde de aynı IGN_PARTITION değeri ayarlı olmalı.")
            return
        self.dunya = m.group(1)
        self.vektor = f"/world/{self.dunya}/set_pose_vector" in cikti
        self.marker = "/marker" in cikti
        self.proc = None
        self.acik = True
        print(f"Gazebo bağlandı: dünya='{self.dunya}', toplu konum servisi={'var' if self.vektor else 'yok'}, "
              f"işaretçi servisi={'var' if self.marker else 'yok'}")

    @staticmethod
    def _poz(ad, x, y, z, yaw=0.0):
        gx, gy, gz_ = x / OLCEK_XY, y / OLCEK_XY, z / OLCEK_Z
        return (f'name: "{ad}" position {{ x: {gx:.3f} y: {gy:.3f} z: {gz_:.3f} }} '
                f'orientation {{ x: 0 y: 0 z: {math.sin(yaw/2):.4f} w: {math.cos(yaw/2):.4f} }}')

    def _servis(self, servis, req_tipi, rep_tipi, req):
        return [self.cli, "service", "-s", servis, "--reqtype", f"{self.msg}.{req_tipi}",
                "--reptype", f"{self.msg}.{rep_tipi}", "--timeout", "2000", "--req", req]

    def _malzeme(self, r, g, b, a=1.0):
        c = f"r: {r} g: {g} b: {b} a: {a}"
        return f"material {{ ambient {{ {c} }} diffuse {{ {c} }} emissive {{ {c} }} }}"

    def _cizgi(self, kimlik, noktalar, renk, tip="LINE_STRIP"):
        nk = " ".join(f"point {{ x: {x/OLCEK_XY:.3f} y: {y/OLCEK_XY:.3f} z: {z/OLCEK_Z:.3f} }}" for x, y, z in noktalar)
        req = f'ns: "tez" id: {kimlik} action: ADD_MODIFY type: {tip} {self._malzeme(*renk)} {nk}'
        return self._servis("/marker", "Marker", "Empty", req)

    def _yazi(self, kimlik, metin, x, y, z, renk=(1, 1, 1)):
        req = (f'ns: "tez" id: {kimlik} action: ADD_MODIFY type: TEXT text: "{metin}" '
               f'scale {{ x: 0.9 y: 0.9 z: 0.9 }} pose {{ position {{ x: {x/OLCEK_XY:.3f} y: {y/OLCEK_XY:.3f} '
               f'z: {z/OLCEK_Z:.3f} }} }} {self._malzeme(*renk)}')
        return self._servis("/marker", "Marker", "Empty", req)

    def _sil(self, kimlik):
        return self._servis("/marker", "Marker", "Empty", f'ns: "tez" id: {kimlik} action: DELETE_MARKER')

    def _calistir(self, komut, bekle=False):
        betik = " & ".join(shlex.join(k) for k in komut) + " & wait"
        p = subprocess.Popen(["bash", "-c", betik], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        if bekle:
            p.wait(timeout=30)
        return p

    def halkalar(self):
        """Alıcı çevresinde 1, 2, 3, 5 km menzil halkaları (araç derinliğinde), bir kez çizilir."""
        if not (self.acik and self.marker):
            return
        komut = []
        for i, r in enumerate((1000, 2000, 3000, 5000)):
            nk = [(r * math.cos(a), r * math.sin(a), -DERINLIK) for a in np.linspace(0, 2 * math.pi, 73)]
            komut.append(self._cizgi(10 + i, nk, (0.55, 0.75, 0.9, 0.6)))
            komut.append(self._yazi(30 + i, f"{r // 1000} km", r * 0.707, r * 0.707, -DERINLIK + 6, (0.7, 0.85, 1)))
        self._calistir(komut, bekle=True)

    def guncelle(self, pozlar, durum=None, adim=0):
        if not self.acik:
            return
        if self.proc is not None and self.proc.poll() is None:
            return                          # önceki güncelleme sürüyor; bu adımı atla
        komut = []
        if self.vektor:
            req = " ".join("pose { " + self._poz(*p) + " }" for p in pozlar)
            komut.append(self._servis(f"/world/{self.dunya}/set_pose_vector", "Pose_V", "Boolean", req))
        else:
            for p in pozlar:
                komut.append(self._servis(f"/world/{self.dunya}/set_pose", "Pose", "Boolean", self._poz(*p)))
        if self.marker and durum is not None:
            z = -DERINLIK
            pdr = durum["pdr"]
            # verici -> alıcı akustik bağlantı: rengi PDR'ye göre yeşilden kırmızıya
            komut.append(self._cizgi(1, [(durum["tx"], durum["ty"], z), (0, 0, z)],
                                     (round(1 - pdr, 2), round(0.3 + 0.7 * pdr, 2), 0.1)))
            # saldırgan -> alıcı karıştırma hattı (yalnızca karıştırıcı açıkken, kesikli)
            if durum["jammer_acik"]:
                nk = []
                for k in range(0, 20, 2):
                    for u in (k / 20, (k + 1) / 20):
                        nk.append((durum["jx"] * (1 - u), durum["jy"] * (1 - u), z))
                komut.append(self._cizgi(3, nk, (1, 0.1, 0.05), tip="LINE_LIST"))
            else:
                komut.append(self._sil(3))
            if adim % 3 == 0:
                komut.append(self._yazi(20, "ALICI", 0, 0, z + 22))
                komut.append(self._yazi(21, "VERICI", durum["tx"], durum["ty"], z + 22, (1, 0.85, 0.2)))
                komut.append(self._yazi(22, "SALDIRGAN" + (" (aktif)" if durum["jammer_acik"] else ""),
                                        durum["jx"], durum["jy"], z + 22, (1, 0.3, 0.3)))
                metin = ascii(f"{durum['senaryo']} | JSR {durum['jsr']:+.0f} dB | PDR {pdr:.2f} | RF {durum['p_rf']:.2f}"
                              + ("  ALARM" if durum["rf"] else ""))
                komut.append(self._yazi(2, metin, 0, 0, z + 40, (1, 0.2, 0.2) if durum["rf"] else (0.6, 1, 0.6)))
        self.proc = self._calistir(komut)


# ----------------------------------------------------------------- yardımcılar
def alinan_guc(sl, d):
    a = yol_genlikleri(max(d, 50.0), 12.0, rl_dip_db=RL_DIP)
    return sl + 10 * np.log10(np.sum(a ** 2))


def saldirgan_konum(bas, bit, oran):
    r = bas[0] + (bit[0] - bas[0]) * oran
    aci = math.radians(bas[1] + (bit[1] - bas[1]) * oran)
    return r * math.cos(aci), r * math.sin(aci)


def verici_konum(adim):
    """Verici 1,5-2,5 km arasında ileri geri gider (120 adımda bir tur)."""
    return 2000 + 500 * math.sin(2 * math.pi * adim / 120.0), 300.0


def ascii(s):
    return s.translate(str.maketrans("çğıöşüÇĞİÖŞÜ", "cgiosuCGIOSU"))


# ----------------------------------------------------------------- panel
class Panel:
    def __init__(self):
        plt.ion()
        self.fig = plt.figure(figsize=(15, 8.5))
        self.fig.canvas.manager.set_window_title("AUV akustik karıştırma - canlı analiz")
        gs = self.fig.add_gridspec(3, 3, height_ratios=[1, 1, 0.75], hspace=0.45, wspace=0.28)
        self.ax_harita = self.fig.add_subplot(gs[0:2, 0])
        self.ax_sinr = self.fig.add_subplot(gs[0, 1:])
        self.ax_pdr = self.fig.add_subplot(gs[1, 1:], sharex=self.ax_sinr)
        self.ax_tablo = self.fig.add_subplot(gs[2, :])
        self.kapandi = False
        self.fig.canvas.mpl_connect("close_event", lambda e: setattr(self, "kapandi", True))

        a = self.ax_harita
        a.set_title("Üstten görünüm (alıcı merkezde)")
        a.set_xlim(-9, 9); a.set_ylim(-9, 9); a.set_aspect("equal")
        a.set_xlabel("x (km)"); a.set_ylabel("y (km)"); a.grid(alpha=0.3)
        for r in (1, 2, 3, 5, 8):
            a.add_patch(Circle((0, 0), r, fill=False, ls=":", color="gray", lw=0.8))
            a.text(r * 0.707, r * 0.707, f"{r} km", fontsize=7, color="gray")
        self.etki = a.add_patch(Circle((0, 0), 1.0, color="red", alpha=0.0))
        self.hat, = a.plot([], [], lw=2, color="green")
        self.iz_j, = a.plot([], [], lw=0.8, color="red", alpha=0.4)
        self.p_rx, = a.plot([0], [0], "s", color="green", ms=10, label="Alıcı AUV")
        self.p_tx, = a.plot([], [], "o", color="gold", mec="k", ms=9, label="Verici AUV")
        self.p_j, = a.plot([], [], "v", color="red", mec="k", ms=10, label="Saldırgan AUV")
        a.legend(loc="lower left", fontsize=8)
        self.harita_yazi = a.text(0.02, 0.98, "", fontsize=8.5, va="top", family="monospace", transform=a.transAxes,
                                  bbox=dict(facecolor="white", alpha=0.85, edgecolor="gray"))

        self.ax_sinr.set_title("Kanal: gerçek SINR ve JSR (pencere ortalaması)")
        self.ax_sinr.set_ylabel("dB"); self.ax_sinr.grid(alpha=0.3)
        self.l_sinr, = self.ax_sinr.plot([], [], color="tab:blue", label="SINR (gerçek)")
        self.l_jsr, = self.ax_sinr.plot([], [], color="tab:red", label="JSR (geometriden)")
        self.ax_sinr.legend(loc="upper right", fontsize=8)

        self.ax_pdr.set_title("Tespit: PDR ve RF karıştırma olasılığı")
        self.ax_pdr.set_xlabel("benzetim zamanı (s)"); self.ax_pdr.set_ylim(-0.05, 1.05); self.ax_pdr.grid(alpha=0.3)
        self.l_pdr, = self.ax_pdr.plot([], [], color="tab:green", label="PDR (pencere)")
        self.l_rf, = self.ax_pdr.plot([], [], color="black", lw=1.6, label="RF olasılığı")
        self.l_gt, = self.ax_pdr.plot([], [], color="red", lw=4, alpha=0.25, drawstyle="steps-post",
                                      label="gerçek etiket (karıştırma=1)")
        self.ax_pdr.legend(loc="upper right", fontsize=8)
        self.ax_tablo.axis("off")
        self.tablo = None
        self.son_faz = None

    def faz_basladi(self, t, s):
        for ax in (self.ax_sinr, self.ax_pdr):
            ax.axvline(t, color="gray", lw=0.8, ls="--")
        for ax in (self.ax_sinr, self.ax_pdr):
            ax.text(t, 0.02, " " + s, transform=ax.get_xaxis_transform(), fontsize=9,
                    color=RENK[s], va="bottom", fontweight="bold", clip_on=True)

    def ciz(self, K, durum):
        d = pd.DataFrame(K)
        t = d.t.values
        self.l_sinr.set_data(t, d.sinr.values)
        self.l_jsr.set_data(t, np.where(d.jammer_acik, d.jsr, np.nan))
        self.l_pdr.set_data(t, d.F4_pdr.values)
        self.l_rf.set_data(t, d.p_rf.values)
        self.l_gt.set_data(t, d.etiket.values)
        bas = t[max(0, len(t) - 150)]          # son 150 pencere görünür
        self.ax_sinr.set_xlim(bas, max(t[-1], bas + 10.0))
        y = np.concatenate([d.sinr.values[-150:], d.jsr.values[-150:][d.jammer_acik.values[-150:]]])
        y = y[np.isfinite(y)]
        if len(y):
            self.ax_sinr.set_ylim(min(y.min(), -20) - 2, max(y.max(), 15) + 2)

        tx, ty, jx, jy = durum["tx"], durum["ty"], durum["jx"], durum["jy"]
        self.p_tx.set_data([tx / 1000], [ty / 1000])
        self.p_j.set_data([jx / 1000], [jy / 1000])
        self.iz_j.set_data(d.jx.values[-300:] / 1000, d.jy.values[-300:] / 1000)
        self.hat.set_data([0, tx / 1000], [0, ty / 1000])
        self.hat.set_color(plt.cm.RdYlGn(durum["pdr"]))
        self.etki.center = (jx / 1000, jy / 1000)
        self.etki.set_alpha(0.18 if durum["jammer_acik"] else 0.0)
        alarm = "KARIŞTIRMA ALARMI" if durum["p_rf"] >= ALARM_ESIK else "normal"
        self.harita_yazi.set_text(
            f"{ADLAR[durum['senaryo']]}  (ortam: {durum['ortam']})\n"
            f"verici-alıcı {durum['d']/1000:.2f} km | saldırgan-alıcı {durum['dj']/1000:.2f} km\n"
            f"JSR {durum['jsr']:+.1f} dB{'' if durum['jammer_acik'] else ' (kapalı)'} | PDR {durum['pdr']:.2f}\n"
            f"RF: {durum['p_rf']:.2f} -> {alarm}")
        self.harita_yazi.set_color("red" if durum["p_rf"] >= ALARM_ESIK else "black")

        # senaryo bazında başarım tablosu
        satir = []
        for s in [a[0] for a in AKIS]:
            g = d[d.senaryo == s]
            if g.empty:
                satir.append([ADLAR[s], "-", "-", "-", "-", "-"]); continue
            poz, neg = g[g.etiket == 1], g[g.etiket == 0]
            f = lambda kol, df: f"{(df[kol] == 1).mean():.2f}" if len(df) else "-"
            satir.append([ADLAR[s], str(len(g)), f("rf", poz), f("rf", neg), f("pdr_t", poz), f("pdr_t", neg)])
        if self.tablo is not None:
            self.tablo.remove()
        self.tablo = self.ax_tablo.table(
            cellText=satir, loc="center", cellLoc="center",
            colLabels=["Senaryo", "Pencere", "RF duyarlılık", "RF yanlış alarm",
                       "PDR eşiği duyarlılık", "PDR eşiği yanlış alarm"])
        self.tablo.auto_set_font_size(False); self.tablo.set_fontsize(9); self.tablo.scale(1, 1.2)
        self.ax_tablo.set_title("Senaryo bazında canlı başarım (S2/S3 içindeki yanlış alarmlar, karıştırıcının o anda "
                                "kapalı ya da bant dışında olduğu pencerelerdir; tezdeki bulguyla aynı)", fontsize=8.5)
        self.fig.canvas.draw_idle()
        plt.pause(0.001)


# ----------------------------------------------------------------- ana döngü
def main():
    M = model_hazirla()
    rf, pdr, kotu = M["rf"], M["pdr"], M["kotu"]
    gz = None if ARG.gazebo_yok else GazeboKopru()
    if gz is not None:
        gz.halkalar()
    panel = Panel()
    rng = np.random.default_rng(ARG.tohum)
    K = []                                  # pencere kayıtları
    t_sim, kip = 0.0, 0
    os.makedirs(os.path.join(KOK, "gazebo", "kayitlar"), exist_ok=True)
    damga = datetime.now().strftime("%Y%m%d_%H%M%S")
    print("Başladı. Durdurmak için grafik penceresini kapatın veya Ctrl+C.")
    try:
        while True:
            for s, ortam, bas, bit in AKIS:
                panel.faz_basladi(t_sim, s)
                tampon, onceki, ofset = None, None, 0
                jx0, jy0 = saldirgan_konum(bas, bit, 0.0)
                for i in range(ARG.faz_suresi):
                    t0 = time.time()
                    oran = i / max(ARG.faz_suresi - 1, 1)
                    jx, jy = saldirgan_konum(bas, bit, oran)
                    tx, ty = verici_konum(kip)
                    kip += 1
                    d, dj = math.hypot(tx, ty), math.hypot(jx, jy)
                    acik = s in ("S1", "S2", "S3", "S5")
                    jsr = float(np.clip(alinan_guc(SL_J, dj) - alinan_guc(SL, d), -30, 10))
                    # S3'ün tarama evresi paket sırasına bağlı: sürekliliği korumak için ofset
                    n = (ofset % 25) + ADIM_PAKET if s == "S3" else ADIM_PAKET
                    k = grup_benzet(s, d, jsr, ortam, RL_DIP, n, rng)
                    k = {a: np.asarray(v)[-ADIM_PAKET:] for a, v in k.items()}
                    ofset += ADIM_PAKET
                    tampon = k if tampon is None else {a: np.concatenate([tampon[a], k[a]])[-W:] for a in k}
                    t_sim += float(np.sum(k["gecikme_s"]))
                    if len(tampon["paket"]) < W:
                        continue
                    tampon["paket"] = np.arange(W)
                    w = pencerele(tampon, W=W).iloc[0].to_dict()
                    w["F7_dsnr"] = 0.0 if onceki is None or np.isnan(w["F1_snr_ort"]) or np.isnan(onceki[0]) \
                        else w["F1_snr_ort"] - onceki[0]
                    w["F8_dpdr"] = 0.0 if onceki is None else w["F4_pdr"] - onceki[1]
                    onceki = (w["F1_snr_ort"], w["F4_pdr"])
                    X = pd.DataFrame([w])[OZNITELIKLER].fillna(kotu)
                    p_rf = float(rf.predict_proba(X)[0, 1])
                    pdr_t = int(pdr.predict(X)[0])
                    kayit = {"t": t_sim, "senaryo": s, "ortam": ortam, "tx": tx, "ty": ty, "jx": jx, "jy": jy,
                             "d": d, "dj": dj, "jammer_acik": acik, "jsr": jsr,
                             "sinr": float(np.mean(tampon["sinr_gercek_db"])), **{f: w[f] for f in OZNITELIKLER},
                             "etiket": int(w["etiket"]), "p_rf": p_rf, "rf": int(p_rf >= ALARM_ESIK), "pdr_t": pdr_t,
                             "pdr": w["F4_pdr"]}
                    K.append(kayit)
                    panel.ciz(K, kayit)
                    if gz is not None:
                        yaw_j = math.atan2(jy - jy0, jx - jx0) if (jx, jy) != (jx0, jy0) else 0.0
                        jx0, jy0 = jx, jy
                        yaw_t = 0.0 if math.cos(2 * math.pi * kip / 120) >= 0 else math.pi
                        pozlar = [("verici_auv", tx, ty, -DERINLIK, yaw_t),
                                  ("saldirgan_auv", jx, jy, -DERINLIK, yaw_j),
                                  ("etki_alani", *((jx, jy, -DERINLIK) if acik else GIZLI)),
                                  ("durum_alarm", *((0, 0, -DERINLIK + 18) if kayit["rf"] else GIZLI)),
                                  ("durum_normal", *(GIZLI if kayit["rf"] else (0, 0, -DERINLIK + 18)))]
                        gz.guncelle(pozlar, kayit, kip)
                    if panel.kapandi:
                        raise KeyboardInterrupt
                    time.sleep(max(0.0, ARG.hiz - (time.time() - t0)))
            if not ARG.dongu:
                break
    except KeyboardInterrupt:
        pass
    if K:
        d = pd.DataFrame(K)
        csv = os.path.join(KOK, "gazebo", "kayitlar", f"demo_{damga}.csv")
        d.to_csv(csv, index=False)
        png = csv.replace(".csv", ".png")
        try:
            panel.fig.savefig(png, dpi=150, bbox_inches="tight")
        except Exception:
            png = "(pencere kapandığı için kaydedilemedi)"
        poz, neg = d[d.etiket == 1], d[d.etiket == 0]
        print(f"\nKayıt: {csv}\nGrafik: {png}")
        print(f"Toplam {len(d)} pencere | RF duyarlılık {(poz.rf == 1).mean() if len(poz) else float('nan'):.3f}, "
              f"yanlış alarm {(neg.rf == 1).mean() if len(neg) else float('nan'):.3f} | "
              f"PDR eşiği duyarlılık {(poz.pdr_t == 1).mean() if len(poz) else float('nan'):.3f}, "
              f"yanlış alarm {(neg.pdr_t == 1).mean() if len(neg) else float('nan'):.3f}")
    if not panel.kapandi:
        print("Pencereyi kapatarak çıkabilirsiniz.")
        plt.ioff(); plt.show()


if __name__ == "__main__":
    main()
