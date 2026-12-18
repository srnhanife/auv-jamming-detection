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
import argparse, json, math, os, re, shlex, shutil, subprocess, sys, threading, time, warnings, webbrowser
from http.server import ThreadingHTTPServer, BaseHTTPRequestHandler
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
ap.add_argument("--mod", choices=["gorev", "akis"], default="gorev",
                help="gorev: lider-takipçi konvoy görevi (varsayılan); akis: S0->S5 senaryo akışı")
ap.add_argument("--panel", choices=["web", "mpl"], default="web",
                help="web: tarayıcıda canlı panel (varsayılan), mpl: matplotlib penceresi")
ap.add_argument("--port", type=int, default=8765, help="web panel portu")
ap.add_argument("--yeniden-egit", action="store_true", help="model önbelleğini yok say")
ARG = ap.parse_args()
sys.argv = sys.argv[:1]       # tez modülleri içe aktarılırken argv'yi okuyor

import joblib, sklearn
import matplotlib
if ARG.panel == "web":
    matplotlib.use("Agg")          # web panelde matplotlib yalnızca sondaki PNG için kullanılır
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
from collections import deque

# Ortam nesneleri ve akustik etkileri (gösterim amaçlı varsayımlar; değerler literatürle doğrulanmalıdır)
KAYALIK = (-7300.0, 0.0, 300.0)   # x, y, etki yarıçapı (m); dünyadaki 'kayalik' modeliyle aynı yer
KAYA_RL_DIP_DB = 2.0                  # kayalık üstünde taban sığ ve sert: dip yansıma kaybı 6 -> 2 dB
                                      # (yansıyan yol güçlenir, çok yollu sönümleme artar; tezdeki RL_dip parametresi)
BALIK_YARICAP = 250.0                 # sürü yarıçapı (m)
BALIK_KAYIP_DB = 3.0                  # yol sürünün içinden geçerse ek kayıp (yüzme kesesi saçılması/soğurma)
SURULER = [("balik_surusu_1", (1100.0, 250.0), 450.0, 90),    # ad, yörünge merkezi, yarıçapı (m), periyot (adım)
           ("balik_surusu_2", (-1800.0, -1400.0), 900.0, 140)]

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

    def _sil(self, kimlik):
        return self._servis("/marker", "Marker", "Empty", f'ns: "tez" id: {kimlik} action: DELETE_MARKER')

    def _calistir(self, komut, bekle=False):
        betik = " & ".join(shlex.join(k) for k in komut) + " & wait"
        p = subprocess.Popen(["bash", "-c", betik], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        if bekle:
            p.wait(timeout=30)
        return p

    def takip_et(self, model, ofset=(-14.0, -10.0, 7.0)):
        """Gazebo kamerasını bir modele kilitler (GUI'de /gui/follow servisi varsa)."""
        if not self.acik:
            return
        try:
            liste = subprocess.run([self.cli, "service", "-l"], capture_output=True, text=True, timeout=15).stdout
        except Exception:
            return
        if "/gui/follow" not in liste:
            print("Not: kamera takibi servisi yok; Entity Tree'de alici_auv'ye sağ tıklayıp 'Follow' seçebilirsiniz.")
            return
        komut = [self._servis("/gui/follow", "StringMsg", "Boolean", f'data: "{model}"')]
        if "/gui/follow/offset" in liste:
            komut.append(self._servis("/gui/follow/offset", "Vector3d", "Boolean",
                                      f"x: {ofset[0]} y: {ofset[1]} z: {ofset[2]}"))
        self._calistir(komut, bekle=True)

    def rota(self, noktalar):
        """Planlanan görev rotasını deniz tabanına yakın ince bir çizgi olarak çizer."""
        if self.acik and self.marker:
            self._calistir([self._cizgi(50, [(x, y, -DERINLIK - 30) for x, y in noktalar], (0.6, 0.85, 1.0, 1.0))],
                           bekle=True)

    def halkalar(self):
        """Alıcı çevresinde 1, 2, 3, 5 km menzil halkaları (araç derinliğinde), bir kez çizilir."""
        if not (self.acik and self.marker):
            return
        komut = []
        for i, r in enumerate((1000, 2000, 3000, 5000)):
            nk = [(r * math.cos(a), r * math.sin(a), -DERINLIK) for a in np.linspace(0, 2 * math.pi, 73)]
            komut.append(self._cizgi(10 + i, nk, (0.85, 0.95, 1.0, 1.0)))
        self._calistir(komut, bekle=True)

    def guncelle(self, pozlar, durum=None, adim=0, hizlar=None):
        if not self.acik:
            return
        if self.proc is not None and self.proc.poll() is None:
            return                          # önceki güncelleme sürüyor; bu adımı atla
        komut = []
        # akıcı hareket: VelocityControl eklentisine gövde hızı ve dönüş hızı gönderilir; Gazebo aradaki
        # karelerde aracı kendisi ilerletir, set_pose yalnızca küçük sapmaları düzeltir
        for ad, vx, wz in (hizlar or []):
            komut.append([self.cli, "topic", "-t", f"/model/{ad}/cmd_vel", "-m", f"{self.msg}.Twist",
                          "-p", f"linear {{ x: {vx:.4f} }} angular {{ z: {wz:.4f} }}"])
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
            rx, ry = durum.get("rx", 0.0), durum.get("ry", 0.0)
            komut.append(self._cizgi(1, [(durum["tx"], durum["ty"], z), (rx, ry, z)],
                                     (round(1 - pdr, 2), round(0.3 + 0.7 * pdr, 2), 0.1)))
            # saldırgan -> alıcı karıştırma hattı (yalnızca karıştırıcı açıkken, kesikli)
            if durum["jammer_acik"]:
                nk = []
                for k in range(0, 20, 2):
                    for u in (k / 20, (k + 1) / 20):
                        nk.append((durum["jx"] * (1 - u) + rx * u, durum["jy"] * (1 - u) + ry * u, z))
                komut.append(self._cizgi(3, nk, (1, 0.1, 0.05), tip="LINE_LIST"))
            else:
                komut.append(self._sil(3))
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


def suru_konum(i, adim):
    ad, (cx, cy), r, T = SURULER[i]
    a = 2 * math.pi * adim / T + i * 2.0
    return cx + r * math.cos(a), cy + r * math.sin(a), a + math.pi / 2


def _nokta_dogru(px, py, ax, ay, bx, by):
    """(px,py) noktasının [a,b] doğru parçasına uzaklığı (m)."""
    dx, dy = bx - ax, by - ay
    u = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / max(dx * dx + dy * dy, 1e-9)))
    return math.hypot(px - (ax + u * dx), py - (ay + u * dy))


def kaya_ustunde(ax, ay, bx, by):
    """Yol kayalığın üstünden geçiyorsa True (dip yansıması güçlenir)."""
    return _nokta_dogru(KAYALIK[0], KAYALIK[1], ax, ay, bx, by) < KAYALIK[2]


def yol_engeli(ax, ay, bx, by, suruler):
    """a -> b yatay yolunu kesen balık sürülerinin toplam ek kaybı (dB) ve adları."""
    kayip, adlar = 0.0, []
    for k, (sx, sy) in enumerate(suruler):
        if _nokta_dogru(sx, sy, ax, ay, bx, by) < BALIK_YARICAP:
            kayip += BALIK_KAYIP_DB; adlar.append(f"balık sürüsü {k+1} -{BALIK_KAYIP_DB:.0f} dB")
    return kayip, adlar


def paket_pozlari(gecmis, tx, ty, rx=0.0, ry=0.0):
    """Son 3 adımın paketlerini verici->alıcı hattı boyunca yerleştirir (yeşil/turuncu/kırmızı havuzlar)."""
    sayac, poz = {"y": 0, "t": 0, "k": 0}, []
    for yas, durumlar in enumerate(reversed(gecmis)):          # yas 0 = en yeni (vericiye yakın)
        for i, d in enumerate(durumlar):
            f = 0.12 + 0.3 * yas + 0.045 * i
            x, y, z = tx * (1 - f) + rx * f, ty * (1 - f) + ry * f, -DERINLIK + 6 * math.sin(3 * f * math.pi)
            if d == "k" and yas >= 1:                            # kaybolan paket hattan sapıp dibe düşer
                x += 120 * yas; y -= 150 * yas; z -= 18 * yas
            if sayac[d] < 15:
                poz.append((f"paket_{d}_{sayac[d]}", x, y, z)); sayac[d] += 1
    for d in sayac:
        poz += [(f"paket_{d}_{j}", *GIZLI) for j in range(sayac[d], 15)]
    return poz


def spektrum(senaryo, rho, paket_no):
    """Bu adımda karıştırıcının kapladığı frekans aralıkları (kHz). Sinyal bandı 10-14, izleme bandı 16-20 kHz."""
    if senaryo == "S1":
        return [[10.0, 14.0]]                                    # bant içi sabit
    if senaryo == "S2":
        return [[10.0, 14.0]] if rho > 0 else []                 # bant içi, rastgele açık/kapalı
    if senaryo == "S3":
        fm = 6.0 + ((paket_no % 25) / 25) * 12.0                 # 2 kHz genişliğinde tarayan karıştırıcı
        return [[fm - 1.0, fm + 1.0]]
    if senaryo == "S5":
        return [[6.0, 20.0]]                                     # geniş bant: izleme bandı da dolu
    return []


KESINTI_TURU = {
    "S0": "Kesinti yok",
    "S1": "Sürekli, bant içi",
    "S2": "Rastgele aralıklı, bant içi",
    "S3": "Periyodik patlamalar (tarama)",
    "S4": "Saldırı yok, doğal gürültü",
    "S5": "Sürekli, geniş bant (izleme bandı da dolu)",
}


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


# ----------------------------------------------------------------- web panel
def _sayi(v):
    if v is None:
        return None
    v = float(v)
    return None if (math.isnan(v) or math.isinf(v)) else round(v, 4)


def _km(y, yp):
    y, yp = np.asarray(y), np.asarray(yp)
    tp, fn = int(((y == 1) & (yp == 1)).sum()), int(((y == 1) & (yp == 0)).sum())
    fp, tn = int(((y == 0) & (yp == 1)).sum()), int(((y == 0) & (yp == 0)).sum())
    def f1(a, b, c):
        return 2 * a / (2 * a + b + c) if (2 * a + b + c) else float("nan")
    return {"tp": tp, "fn": fn, "fp": fp, "tn": tn,
            "f1": _sayi((f1(tp, fp, fn) + f1(tn, fn, fp)) / 2) if len(y) else None,
            "duy": _sayi(tp / (tp + fn)) if tp + fn else None,
            "far": _sayi(fp / (fp + tn)) if fp + tn else 0.0,
            "dog": _sayi((tp + tn) / len(y)) if len(y) else None}


class WebPanel:
    """http://localhost:PORT adresinde canlı izleme paneli (gazebo/panel/index.html)."""
    SERI = ["t", "snr", "sinr", "jsr", "pdr", "teslim", "p_rf", "etiket", "pdr_t"]

    def __init__(self, port, tau, ref_pdr):
        self.durum = {"son": None}
        self.kilit = threading.Lock()
        self.tau, self.ref_pdr = tau, ref_pdr
        html = open(os.path.join(KOK, "gazebo", "panel", "index.html"), "rb").read()
        panel = self

        class Isleyici(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def do_GET(self):
                if self.path.startswith("/veri"):
                    with panel.kilit:
                        govde = json.dumps(panel.durum, ensure_ascii=False).encode()
                    tip = "application/json; charset=utf-8"
                else:
                    govde, tip = html, "text/html; charset=utf-8"
                self.send_response(200)
                self.send_header("Content-Type", tip)
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(govde)

        # 0.0.0.0: WSL içinde çalışırken Windows tarayıcısı da localhost üzerinden erişebilsin
        self.sunucu = ThreadingHTTPServer(("0.0.0.0", port), Isleyici)
        threading.Thread(target=self.sunucu.serve_forever, daemon=True).start()
        self.url = f"http://localhost:{port}"
        print("\n" + "=" * 64 + f"\n  CANLI PANEL: {self.url}\n  Tarayıcı açılmazsa bu adresi Windows'taki Chrome/Edge'e yazın.\n" + "=" * 64 + "\n")
        self.tarayici_ac()

    def tarayici_ac(self):
        """WSL'de Windows tarayıcısını, normal Linux'ta varsayılan tarayıcıyı açar."""
        wsl = "microsoft" in open("/proc/version").read().lower() if os.path.exists("/proc/version") else False
        denemeler = ([["wslview", self.url], ["cmd.exe", "/c", "start", self.url],
                      ["powershell.exe", "-NoProfile", "-Command", f"Start-Process '{self.url}'"]] if wsl
                     else [["xdg-open", self.url]])
        for k in denemeler:
            if shutil.which(k[0]):
                try:
                    subprocess.Popen(k, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                    return
                except Exception:
                    pass
        try:
            webbrowser.open(self.url)
        except Exception:
            pass

    def guncelle(self, K, fazlar, sayac, bitti=False, ek=None):
        d = pd.DataFrame(K)
        son = d.iloc[-1].to_dict()
        g = d.tail(240)
        seri = {k: [_sayi(v) for v in g[k].values] for k in self.SERI}
        seri["jsr"] = [_sayi(v) if a else None for v, a in zip(g.jsr.values, g.jammer_acik.values)]
        tablo = []
        for s in dict.fromkeys(d.senaryo):
            x = d[d.senaryo == s]
            poz, neg = x[x.etiket == 1], x[x.etiket == 0]
            tablo.append({"s": s, "n": len(x), "jsr": _sayi(x.jsr.mean()) if x.jammer_acik.any() else None,
                          "sinr": _sayi(x.sinr.mean()), "kayip": _sayi(x.kayip_db.mean()), "pdr": _sayi(x.pdr.mean()),
                          "teslim": _sayi(x.teslim.mean()), "gecikme": _sayi(x.gecikme.mean()),
                          "rf_duy": _sayi(poz.rf.mean()) if len(poz) else None,
                          "rf_far": _sayi(neg.rf.mean()) if len(neg) else None,
                          "pdr_duy": _sayi(poz.pdr_t.mean()) if len(poz) else None,
                          "pdr_far": _sayi(neg.pdr_t.mean()) if len(neg) else None})
        iz = [[float(a), float(b)] for a, b in zip(d.jx.values[-300:], d.jy.values[-300:])]
        veri = {"son": {k: (_sayi(v) if isinstance(v, (int, float, np.floating, np.integer)) and not isinstance(v, bool)
                            else (bool(v) if isinstance(v, (bool, np.bool_)) else v)) for k, v in son.items()},
                "seri": seri, "fazlar": fazlar, "tablo": tablo, "iz": iz, "adlar": ADLAR, "tau": self.tau,
                "ref_pdr": self.ref_pdr, "sayac": sayac, "bitti": bitti,
                "kaya": list(KAYALIK), "balik_r": BALIK_YARICAP,
                "km": {"rf": _km(d.etiket, d.rf), "pdr": _km(d.etiket, d.pdr_t)}}
        if "rx" in d:
            veri["iz_rx"] = [[float(a), float(b)] for a, b in zip(d.rx.values[-400:], d.ry.values[-400:])]
            veri["iz_tx"] = [[float(a), float(b)] for a, b in zip(d.tx.values[-400:], d.ty.values[-400:])]
        if ek:
            veri.update(ek)
        with self.kilit:
            self.durum = veri


# ----------------------------------------------------------------- ana döngü
def main():
    M = model_hazirla()
    rf, pdr, kotu = M["rf"], M["pdr"], M["kotu"]
    gz = None if ARG.gazebo_yok else GazeboKopru()
    if gz is not None:
        gz.halkalar()
    panel = Panel()
    web = WebPanel(ARG.port, float(pdr.tau), 0.80) if ARG.panel == "web" else None
    paket_gecmis = deque(maxlen=3)
    fazlar, sayac = [], {"gonderilen": 0, "ilk_kayip": 0, "kurtarilan": 0, "kalici": 0, "yeniden": 0, "pencere": 0}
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
                fazlar.append({"t": t_sim, "s": s})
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
                    suruler = [suru_konum(q, kip)[:2] for q in range(len(SURULER))]
                    ek_s, engel_s = yol_engeli(tx, ty, 0, 0, suruler)
                    ek_j, engel_j = yol_engeli(jx, jy, 0, 0, suruler) if acik else (0.0, [])
                    # S3'ün tarama evresi paket sırasına bağlı: sürekliliği korumak için ofset
                    n = (ofset % 25) + ADIM_PAKET if s == "S3" else ADIM_PAKET
                    # engeller: sinyal yolundaki kayıp S'yi, saldırgan yolundaki kayıp J'yi düşürür
                    rl = KAYA_RL_DIP_DB if kaya_ustunde(tx, ty, 0, 0) else RL_DIP
                    if rl != RL_DIP:
                        engel_s = engel_s + ["kayalık üstü: güçlü dip yansıması"]
                    k = grup_benzet(s, d, jsr - ek_j, ortam, rl, n, rng, ek_kayip_db=ek_s)
                    k = {a: np.asarray(v)[-ADIM_PAKET:] for a, v in k.items()}
                    ofset += ADIM_PAKET
                    paket_gecmis.append(["y" if a_ else ("t" if b_ else "k")
                                         for a_, b_ in zip(k["ilk_gonderim_ok"], k["teslim"])])
                    sayac["gonderilen"] += ADIM_PAKET
                    sayac["ilk_kayip"] += int(ADIM_PAKET - k["ilk_gonderim_ok"].sum())
                    sayac["kurtarilan"] += int(((k["teslim"] == 1) & (k["ilk_gonderim_ok"] == 0)).sum())
                    sayac["kalici"] += int(ADIM_PAKET - k["teslim"].sum())
                    sayac["yeniden"] += int(k["gonderim"].sum() - ADIM_PAKET)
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
                             "pdr": w["F4_pdr"], "snr": float(np.mean(tampon["snr_gercek_db"])),
                             "teslim": float(np.mean(tampon["teslim"])), "gecikme": float(np.mean(tampon["gecikme_s"])),
                             "gonderim": float(np.mean(tampon["gonderim"]))}
                    kayit["kayip_db"] = kayit["snr"] - kayit["sinr"]
                    kayit.update({"engel_s_db": ek_s, "engel_j_db": ek_j,
                                  "engel_s": ", ".join(engel_s), "engel_j": ", ".join(engel_j),
                                  "b1x": suruler[0][0], "b1y": suruler[0][1], "b2x": suruler[1][0], "b2y": suruler[1][1]})
                    K.append(kayit)
                    sayac["pencere"] += 1
                    if web is not None:
                        web.guncelle(K, fazlar, sayac)
                    else:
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
                        pozlar += [(ad_, *GIZLI) for ad_ in ("saldirgan_s2", "saldirgan_s3", "saldirgan_s5")]
                        for q in range(len(SURULER)):
                            bx, by, byaw = suru_konum(q, kip)
                            pozlar.append((SURULER[q][0], bx, by, -DERINLIK + (4 if q == 0 else -6), byaw))
                        pozlar += paket_pozlari(paket_gecmis, tx, ty)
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
            if web is not None:
                panel.ciz(K, K[-1])
            panel.fig.savefig(png, dpi=150, bbox_inches="tight")
        except Exception:
            png = "(pencere kapandığı için kaydedilemedi)"
        poz, neg = d[d.etiket == 1], d[d.etiket == 0]
        print(f"\nKayıt: {csv}\nGrafik: {png}")
        print(f"Toplam {len(d)} pencere | RF duyarlılık {(poz.rf == 1).mean() if len(poz) else float('nan'):.3f}, "
              f"yanlış alarm {(neg.rf == 1).mean() if len(neg) else float('nan'):.3f} | "
              f"PDR eşiği duyarlılık {(poz.pdr_t == 1).mean() if len(poz) else float('nan'):.3f}, "
              f"yanlış alarm {(neg.pdr_t == 1).mean() if len(neg) else float('nan'):.3f}")
    if web is not None and K:
        web.guncelle(K, fazlar, sayac, bitti=True)
        print(f"Panel {web.url} adresinde son hâliyle açık. Çıkmak için Ctrl+C.")
        try:
            while True:
                time.sleep(1)
        except KeyboardInterrupt:
            pass
    elif not panel.kapandi:
        print("Pencereyi kapatarak çıkabilirsiniz.")
        plt.ioff(); plt.show()


# ----------------------------------------------------------------- görev modu (lider-takipçi konvoy)
GOREV_WP = [(-8500.0, 0.0), (4000.0, 0.0), (6000.0, -4500.0), (9200.0, -4500.0)]   # lider rotası; WP1'de sağa dönüş
GOREV_V = 60.0                    # lider hızı (m/adım, görsel hızlandırılmış)
GOREV_ARALIK = 1500.0             # takipçinin liderin arkasındaki hedef mesafesi (m)
GOREV_DONUS = math.radians(12)    # takipçinin adım başına en büyük dönüş açısı
# Rota boyunca karşılaşılan saldırganlar (tezdeki S1, S2, S3, S5). Her biri hedef menzile girince açılır.
SALDIRGANLAR = [
    {"ad": "saldirgan_s2", "tip": "S2", "merkez": (-2300.0, 1300.0), "menzil": 2000.0, "sl": 148.0},
    {"ad": "saldirgan_s3", "tip": "S3", "merkez": (200.0, -1400.0), "menzil": 2000.0, "sl": 148.0},
    {"ad": "saldirgan_auv", "tip": "S1", "merkez": (3500.0, 1000.0), "menzil": 2200.0, "sl": 156.0},
    {"ad": "saldirgan_s5", "tip": "S5", "merkez": (7600.0, -3300.0), "menzil": 2000.0, "sl": 150.0},
]
FIRTINA_X = (-6300.0, -4700.0)    # bu aralıkta deniz fırtınalı: ortam gürültüsü yüksek, saldırı yok (S4)
GOREV_SURULER = [((-3800.0, 0.0), 150.0, 60), ((5300.0, -2500.0), 200.0, 70)]
TIP_ADI = {"S1": "sabit", "S2": "rastgele aralıklı", "S3": "frekans taramalı", "S5": "geniş bantlı"}


def _yon_farki(a, b):
    return (b - a + math.pi) % (2 * math.pi) - math.pi


def gorev_main():
    M = model_hazirla()
    rf, pdr, kotu = M["rf"], M["pdr"], M["kotu"]
    gz = None if ARG.gazebo_yok else GazeboKopru()
    if gz is not None:
        gz.rota(GOREV_WP)
        gz.takip_et("alici_auv")
    panel = Panel()
    web = WebPanel(ARG.port, float(pdr.tau), 0.80) if ARG.panel == "web" else None
    rng = np.random.default_rng(ARG.tohum)
    os.makedirs(os.path.join(KOK, "gazebo", "kayitlar"), exist_ok=True)
    damga = datetime.now().strftime("%Y%m%d_%H%M%S")
    K, fazlar, olaylar = [], [], []
    sayac = {"gonderilen": 0, "ilk_kayip": 0, "kurtarilan": 0, "kalici": 0, "yeniden": 0, "pencere": 0}
    paket_gecmis = deque(maxlen=3)
    serit, kesinti = [], {}
    son_ek = {"gorev": True, "rota": GOREV_WP, "firtina": FIRTINA_X}

    def olay(t, metin, tur="bilgi"):
        olaylar.append({"t": round(t, 0), "m": metin, "tur": tur})
        print(f"[t={t:7.0f} s] {metin}")

    try:
        while True:
            # --- başlangıç durumu
            lx, ly = GOREV_WP[0]; lwp = 1
            fx, fy, fyon = lx - GOREV_ARALIK, ly, 0.0
            bilinen = {"x": lx, "y": ly, "wp": lwp, "adim": 0}
            mod, onceki_mod, kaya_onceki, balik_onceki, jam_onceki, alarm_onceki = "FORMASYON", None, False, False, None, False
            firtina_onceki, sessiz, onceki_arac = False, 0, {}
            kosu, kosu_s = 0, "S0"
            komut_bekliyor, komut_kayip_bildirildi = False, False
            hedef, hiz, gecilen_wp, kor_bildirildi = GOREV_WP[1], GOREV_V, None, False
            tampon, onceki, t_sim, adim, bitis = None, None, 0.0 if not K else K[-1]["t"], 0, None
            fazlar.append({"t": t_sim, "s": "S0"}); panel.faz_basladi(t_sim, "S0")
            olay(t_sim, "Görev başladı: lider ve takipçi AUV konvoy hâlinde rotaya çıktı")
            s_onceki = "S0"
            while True:
                t0 = time.time()
                adim += 1
                # --- lider hareketi
                if lwp < len(GOREV_WP):
                    hx, hy = GOREV_WP[lwp]
                    dd = math.hypot(hx - lx, hy - ly)
                    if dd <= GOREV_V:
                        lx, ly = hx, hy; lwp += 1
                        if lwp == 2:
                            olay(t_sim, "Lider dönüş noktasına geldi ve SAĞA DÖN komutunu akustik olarak yayınladı", "komut")
                            komut_bekliyor = True
                        elif lwp < len(GOREV_WP):
                            olay(t_sim, f"Lider WP{lwp - 1} noktasında rota değiştirdi", "komut")
                        elif lwp == len(GOREV_WP):
                            olay(t_sim, "Lider varış noktasına ulaştı")
                            bitis = adim + 90
                    else:
                        lx += GOREV_V * (hx - lx) / dd; ly += GOREV_V * (hy - ly) / dd
                lyon = math.atan2(GOREV_WP[min(lwp, len(GOREV_WP) - 1)][1] - ly, GOREV_WP[min(lwp, len(GOREV_WP) - 1)][0] - lx) \
                    if lwp < len(GOREV_WP) else 0.0
                # --- saldırganlar (bölgelerinde dolaşır, hedef menzile girince karıştırır) ve balık sürüleri
                ja = 2 * math.pi * adim / 80
                sal = []
                for q, sg in enumerate(SALDIRGANLAR):
                    a = ja + q * 1.3
                    x_, y_ = sg["merkez"][0] + 250 * math.cos(a), sg["merkez"][1] + 250 * math.sin(a)
                    sal.append({**sg, "x": x_, "y": y_, "yaw": a + math.pi / 2, "d": math.hypot(x_ - fx, y_ - fy)})
                for sg in sal:
                    sg["acik"] = sg["d"] < sg["menzil"]
                aktifler = [sg for sg in sal if sg["acik"]]
                hedef_sal = min(aktifler, key=lambda z: z["d"]) if aktifler else min(sal, key=lambda z: z["d"])
                for sg in sal:                              # aynı anda yalnızca en yakın aktif saldırgan karıştırır
                    sg["acik"] = sg is hedef_sal and sg["acik"]
                jx, jy = hedef_sal["x"], hedef_sal["y"]
                suruler = []
                for (cx, cy), r, T in GOREV_SURULER:
                    a = 2 * math.pi * adim / T
                    suruler.append((cx + r * math.cos(a), cy + r * math.sin(a), a + math.pi / 2))
                d, dj = math.hypot(lx - fx, ly - fy), hedef_sal["d"]
                acik = hedef_sal["acik"]
                firtina = FIRTINA_X[0] <= fx <= FIRTINA_X[1]
                ortam = "firtinali" if firtina else "orta"
                s = hedef_sal["tip"] if acik else ("S4" if firtina else "S0")
                if firtina and not firtina_onceki:
                    olay(t_sim, "Konvoy fırtınalı bölgeye girdi: ortam gürültüsü yüksek, PDR düşüyor ama saldırı YOK (S4)", "ortam")
                if not firtina and firtina_onceki:
                    olay(t_sim, "Konvoy fırtınalı bölgeden çıktı", "bilgi")
                firtina_onceki = firtina
                if s != s_onceki:
                    fazlar.append({"t": t_sim, "s": s}); panel.faz_basladi(t_sim, s); s_onceki = s
                    tampon, onceki = None, None
                aktif_ad = hedef_sal["ad"] if acik else None
                if aktif_ad != jam_onceki:
                    if jam_onceki is not None:
                        olay(t_sim, "Takipçi karıştırma menzilinden çıktı, saldırgan sustu", "bilgi")
                        kor_bildirildi = False
                    if aktif_ad is not None:
                        olay(t_sim, f"Saldırgan AUV ({s}, {TIP_ADI[s]}) takipçiyi {dj/1000:.1f} km'de tespit etti ve karıştırmaya başladı", "saldiri")
                jam_onceki = aktif_ad
                jsr = float(np.clip(alinan_guc(hedef_sal["sl"], dj) - alinan_guc(SL, d), -30, 15))
                ek_s, engel_s = yol_engeli(lx, ly, fx, fy, [b[:2] for b in suruler])
                ek_j, engel_j = yol_engeli(jx, jy, fx, fy, [b[:2] for b in suruler]) if acik else (0.0, [])
                kaya = kaya_ustunde(lx, ly, fx, fy)
                rl = KAYA_RL_DIP_DB if kaya else RL_DIP
                if kaya:
                    engel_s = engel_s + ["kayalık üstü: güçlü dip yansıması"]
                if kaya and not kaya_onceki:
                    olay(t_sim, "Konvoy kayalığın üstünden geçiyor: taban sığ, dip yansıması güçlü, çok yollu sönümleme arttı", "ortam")
                kaya_onceki = kaya
                if ek_s > 0 and not balik_onceki:
                    olay(t_sim, "Balık sürüsü lider ile takipçi arasındaki ses yoluna girdi (−3 dB)", "ortam")
                balik_onceki = ek_s > 0
                # S3'ün tarama evresi paket sırasına bağlı: sürekliliği korumak için ofset
                n = (adim * ADIM_PAKET % 25) + ADIM_PAKET if s == "S3" else ADIM_PAKET
                k = grup_benzet(s, max(d, 100.0), jsr - ek_j, ortam, rl, n, rng, ek_kayip_db=ek_s)
                k = {a: np.asarray(v)[-ADIM_PAKET:] for a, v in k.items()}
                k = {a: np.asarray(v) for a, v in k.items()}
                durumlar = ["y" if a_ else ("t" if b_ else "k") for a_, b_ in zip(k["ilk_gonderim_ok"], k["teslim"])]
                paket_gecmis.append(durumlar)
                serit.extend(durumlar); del serit[:-100]
                rho_son = float(np.mean(k["rho"]))
                spek = spektrum(s, float(k["rho"][-1]), adim * ADIM_PAKET + ADIM_PAKET - 1)
                # kesinti istatistiği: ilk gönderimde art arda kaybolan paket dizileri (patlama uzunluğu)
                ks = kesinti.setdefault(s, {"paket": 0, "kayip": 0, "kalici": 0, "patlama": 0, "patlama_top": 0, "f10_top": 0.0, "f10_n": 0})
                for ok_, tes_ in zip(k["ilk_gonderim_ok"], k["teslim"]):
                    ks["paket"] += 1
                    if not ok_:
                        ks["kayip"] += 1; kosu += 1
                        ks["kalici"] += int(not tes_)
                    elif kosu:
                        kesinti[kosu_s]["patlama"] += 1; kesinti[kosu_s]["patlama_top"] += kosu; kosu = 0
                    kosu_s = s
                sayac["gonderilen"] += ADIM_PAKET
                sayac["ilk_kayip"] += int(ADIM_PAKET - k["ilk_gonderim_ok"].sum())
                sayac["kurtarilan"] += int(((k["teslim"] == 1) & (k["ilk_gonderim_ok"] == 0)).sum())
                sayac["kalici"] += int(ADIM_PAKET - k["teslim"].sum())
                sayac["yeniden"] += int(k["gonderim"].sum() - ADIM_PAKET)
                t_sim += float(np.sum(k["gecikme_s"])) / ADIM_PAKET * 2   # paketler ardışık değil, periyodik (görsel zaman)
                # --- takipçinin bilgisi: bu adımda en az bir paket ulaştıysa liderin konumu ve hedef noktası güncellenir
                # her adımın ilk paketi seyir/komut paketidir; takipçi yalnızca o ulaşırsa bilgisini günceller
                alindi = bool(k["teslim"][0] == 1)
                if alindi:
                    if komut_bekliyor and lwp >= 2:
                        olay(t_sim, "Takipçi SAĞA DÖN komutunu aldı" + (" (bağlantı geri geldi, rota yeniden hesaplanıyor)"
                             if komut_kayip_bildirildi else ""), "iyi")
                        komut_bekliyor = False
                    bilinen = {"x": lx, "y": ly, "wp": lwp, "adim": adim}
                yas = adim - bilinen["adim"]
                # --- takipçi kararı
                d_bilinen = math.hypot(bilinen["x"] - fx, bilinen["y"] - fy)
                if yas == 0:
                    if d_bilinen > GOREV_ARALIK + 900:
                        mod = "YENİDEN KATILMA"; hedef = (bilinen["x"], bilinen["y"]); hiz = 1.45 * GOREV_V
                    else:
                        mod = "FORMASYON"
                        wp = GOREV_WP[min(bilinen["wp"], len(GOREV_WP) - 1)]
                        hedef = wp if bilinen["wp"] < len(GOREV_WP) else (bilinen["x"], bilinen["y"])
                        hiz = float(np.clip(GOREV_V * (1 + 0.6 * (d_bilinen - GOREV_ARALIK) / GOREV_ARALIK), 0.3 * GOREV_V, 1.4 * GOREV_V))
                        if bilinen["wp"] >= len(GOREV_WP) and d_bilinen < GOREV_ARALIK:
                            hiz = 0.0
                elif yas >= 2:
                    mod = "KÖR SEYİR"
                    wp = GOREV_WP[min(bilinen["wp"], len(GOREV_WP) - 1)]
                    if math.hypot(wp[0] - fx, wp[1] - fy) < 300:
                        gecilen_wp = bilinen["wp"]          # bilinen son hedefe varıldı; yeni komut yok
                    hedef = None if (gecilen_wp == bilinen["wp"] or bilinen["wp"] >= len(GOREV_WP)) else wp
                    hiz = GOREV_V
                    if komut_bekliyor and hedef is None and not komut_kayip_bildirildi:
                        olay(t_sim, "Takipçi dönüş noktasına geldi ama SAĞA DÖN komutu karıştırma yüzünden ulaşmadı: eski rotada düz devam ediyor", "saldiri")
                        komut_kayip_bildirildi = True
                else:
                    pass                                    # tek adımlık kayıpta önceki karara devam
                if mod != onceki_mod and onceki_mod is not None:
                    if mod == "FORMASYON" and onceki_mod == "YENİDEN KATILMA":
                        olay(t_sim, "Takipçi lidere yetişti: formasyon yeniden kuruldu", "iyi")
                    elif mod == "YENİDEN KATILMA":
                        olay(t_sim, f"Takipçi liderin yeni konumunu aldı ({d_bilinen/1000:.1f} km uzakta): yeniden katılma rotası", "iyi")
                    elif mod == "KÖR SEYİR" and not kor_bildirildi:
                        olay(t_sim, "Takipçi liderden paket alamıyor: son bilinen rotada kör seyir", "saldiri")
                        kor_bildirildi = True
                    elif mod == "FORMASYON" and onceki_mod == "KÖR SEYİR" and not acik:
                        olay(t_sim, f"Takipçi rotayı yeniden buldu: lidere {d_bilinen/1000:.1f} km, yeni hedef noktasına dönüyor", "iyi")
                onceki_mod = mod
                if hedef is not None:
                    istenen = math.atan2(hedef[1] - fy, hedef[0] - fx)
                    fyon += float(np.clip(_yon_farki(fyon, istenen), -GOREV_DONUS, GOREV_DONUS))
                fx += hiz * math.cos(fyon); fy += hiz * math.sin(fyon)

                # --- pencere ve tespit (takipçinin alıcısında)
                tampon = k if tampon is None else {a: np.concatenate([tampon[a], k[a]])[-W:] for a in k}
                if len(tampon["paket"]) >= W:
                    tampon["paket"] = np.arange(W)
                    w = pencerele(tampon, W=W).iloc[0].to_dict()
                    w["F7_dsnr"] = 0.0 if onceki is None or np.isnan(w["F1_snr_ort"]) or np.isnan(onceki[0]) \
                        else w["F1_snr_ort"] - onceki[0]
                    w["F8_dpdr"] = 0.0 if onceki is None else w["F4_pdr"] - onceki[1]
                    onceki = (w["F1_snr_ort"], w["F4_pdr"])
                    X = pd.DataFrame([w])[OZNITELIKLER].fillna(kotu)
                    p_rf = float(rf.predict_proba(X)[0, 1]); pdr_t = int(pdr.predict(X)[0])
                    alarm = p_rf >= ALARM_ESIK
                    # günlük için histerezis: aralıklı saldırıda (S2/S3) alarm açılıp kapanır; 8 pencere sessizlikten sonra "bitti" yazılır
                    sessiz = 0 if alarm else sessiz + 1
                    if alarm and not alarm_onceki:
                        olay(t_sim, f"RF KARIŞTIRMA ALARMI (olasılık {p_rf:.2f}); PDR eşiği {'de alarm verdi' if pdr_t else 'alarm vermedi'}", "alarm")
                        alarm_onceki = True
                    if alarm_onceki and sessiz >= 8:
                        olay(t_sim, "RF alarmı sona erdi", "bilgi")
                        alarm_onceki = False
                    kayit = {"t": t_sim, "senaryo": s, "ortam": ortam, "tx": lx, "ty": ly, "rx": fx, "ry": fy,
                             "jx": jx, "jy": jy, "d": d, "dj": dj, "jammer_acik": acik, "jsr": jsr,
                             "sinr": float(np.mean(tampon["sinr_gercek_db"])), **{f: w[f] for f in OZNITELIKLER},
                             "etiket": int(w["etiket"]), "p_rf": p_rf, "rf": int(alarm), "pdr_t": pdr_t,
                             "pdr": w["F4_pdr"], "snr": float(np.mean(tampon["snr_gercek_db"])),
                             "teslim": float(np.mean(tampon["teslim"])), "gecikme": float(np.mean(tampon["gecikme_s"])),
                             "gonderim": float(np.mean(tampon["gonderim"])), "engel_s_db": ek_s, "engel_j_db": ek_j,
                             "engel_s": ", ".join(engel_s), "engel_j": ", ".join(engel_j),
                             "b1x": suruler[0][0], "b1y": suruler[0][1], "b2x": suruler[1][0], "b2y": suruler[1][1],
                             "gorev_mod": mod, "komut_yasi": yas, "komut_bekliyor": komut_bekliyor,
                             "sapma": d, "rho_son": rho_son}
                    ks["f10_top"] += float(w["F10_bant_farki"]); ks["f10_n"] += 1
                    kayit["kayip_db"] = kayit["snr"] - kayit["sinr"]
                    K.append(kayit); sayac["pencere"] += 1
                    if web is not None:
                        kes_ozet = {s_: {"kayip": v["kayip"] / max(v["paket"], 1), "kalici": v["kalici"] / max(v["paket"], 1),
                                         "patlama_ort": v["patlama_top"] / v["patlama"] if v["patlama"] else None,
                                         "patlama_100": 100 * v["patlama"] / max(v["paket"], 1),
                                         "f10": v["f10_top"] / v["f10_n"] if v["f10_n"] else None, "tur": KESINTI_TURU[s_]}
                                    for s_, v in kesinti.items()}
                        son_ek = {"gorev": True, "rota": GOREV_WP, "olaylar": olaylar[-14:], "firtina": FIRTINA_X,
                                  "spektrum": spek, "serit": serit[-100:], "kesinti": kes_ozet, "tur": KESINTI_TURU[s],
                                  "saldirganlar": [{k_: sg[k_] for k_ in ("x", "y", "tip", "menzil", "acik")} for sg in sal]}
                        web.guncelle(K, fazlar, sayac, ek=son_ek)
                    else:
                        panel.ciz(K, kayit)
                if gz is not None and K:
                    son = K[-1]
                    hizlar = []
                    arac_poz = {}
                    for ad, x_, y_, yaw_ in (("verici_auv", lx, ly, lyon), ("alici_auv", fx, fy, fyon)):
                        px_, py_, pyaw_ = onceki_arac.get(ad, (x_, y_, yaw_))
                        yol = math.hypot(x_ - px_, y_ - py_)
                        hizlar.append((ad, yol / OLCEK_XY / max(ARG.hiz, 0.05), _yon_farki(pyaw_, yaw_) / max(ARG.hiz, 0.05)))
                        arac_poz[ad] = (px_, py_, pyaw_)        # bir adım geriden: Gazebo hızla bu adımın konumuna ilerler
                        onceki_arac[ad] = (x_, y_, yaw_)
                    pozlar = [("verici_auv", arac_poz["verici_auv"][0], arac_poz["verici_auv"][1], -DERINLIK, arac_poz["verici_auv"][2]),
                              ("alici_auv", arac_poz["alici_auv"][0], arac_poz["alici_auv"][1], -DERINLIK, arac_poz["alici_auv"][2]),
                              *[(sg["ad"], sg["x"], sg["y"], -DERINLIK, sg["yaw"]) for sg in sal],
                              ("etki_alani", *((jx, jy, -DERINLIK) if acik and s != "S5" and rho_son > 0 else GIZLI)),
                              ("etki_alani_genis", *((jx, jy, -DERINLIK) if acik and s == "S5" else GIZLI)),
                              ("durum_alarm", *((fx, fy, -DERINLIK + 18) if son["rf"] else GIZLI)),
                              ("durum_normal", *(GIZLI if son["rf"] else (fx, fy, -DERINLIK + 18)))]
                    for q, (bx, by, byaw) in enumerate(suruler):
                        pozlar.append((SURULER[q][0], bx, by, -DERINLIK + (4 if q == 0 else -6), byaw))
                    pozlar += paket_pozlari(paket_gecmis, lx, ly, fx, fy)
                    gz.guncelle(pozlar, son, adim, hizlar)
                if panel.kapandi:
                    raise KeyboardInterrupt
                if bitis is not None and (adim >= bitis or (mod == "FORMASYON" and d < GOREV_ARALIK + 200 and adim >= bitis - 80)):
                    olay(t_sim, "Görev tamamlandı", "iyi")
                    break
                time.sleep(max(0.0, ARG.hiz - (time.time() - t0)))
            if not ARG.dongu:
                break
    except KeyboardInterrupt:
        pass
    if K:
        d = pd.DataFrame(K)
        csv = os.path.join(KOK, "gazebo", "kayitlar", f"gorev_{damga}.csv")
        d.to_csv(csv, index=False)
        pd.DataFrame(olaylar).to_csv(csv.replace(".csv", "_olaylar.csv"), index=False)
        print(f"\nKayıt: {csv}")
    if gz is not None and gz.acik:
        gz.proc = None
        gz._calistir([[gz.cli, "topic", "-t", f"/model/{a}/cmd_vel", "-m", f"{gz.msg}.Twist", "-p", "linear { x: 0 }"]
                      for a in ("verici_auv", "alici_auv")], bekle=True)
    if web is not None and K:
        web.guncelle(K, fazlar, sayac, bitti=True, ek={**son_ek, "olaylar": olaylar[-14:]})
        print(f"Panel {web.url} adresinde son hâliyle açık. Çıkmak için Ctrl+C.")
        try:
            while True:
                time.sleep(1)
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    gorev_main() if ARG.mod == "gorev" else main()
