"""
simulasyon.py
O9 (Bölüm 3) yöntemine göre paket düzeyinde benzetim.

Bir "koşul grubu" = senaryo x mesafe x JSR x ortam x dip kaybı.
Her paket için alıcının ölçebildiği büyüklükler (kestirilen SNR, pilot BER,
eşleme ilintisi, CRC sonucu, gecikme) ve benzetimin bildiği gerçek değerler
(gerçek SNR/SINR, rho) ayrı sütunlarda kaydedilir. Gerçek değerler yalnızca
etki analizinde (E2) kullanılır, tespit modellerine VERİLMEZ.

Paket yapısı (256 bit): 32 eşleme + 16 sıra no + 32 pilot + 144 veri + 32 CRC.
Varsayımlar (Bölüm 3):
  - BPSK, Rb = B -> Eb/N0 = SINR; karıştırma alıcıda Gauss gürültüsü gibi
  - çok yollu yayılım yalnızca paket bazında genlik sönümlemesi (ideal denkleştirici, ISI yok)
  - CRC tüm hataları yakalar (paket hatasız ise teslim)
  - dur-bekle ARQ, en fazla 3 yeniden iletim
Not: Bu dosya YZ (Claude) desteğiyle yazılmıştır; öğrenci tarafından okunup test edilmelidir.
"""
import numpy as np
from kanal_modeli import iletim_kaybi, ortam_gurultusu, yol_genlikleri

FC_KHZ = 12.0
B_HZ = 4000
SL = 150.0
C_SES = 1500.0
GOLGELEME_DB = 2.0
N_ESLEME, N_SIRA, N_PILOT, N_VERI, N_CRC = 32, 16, 32, 144, 32
PAKET_BIT = N_ESLEME + N_SIRA + N_PILOT + N_VERI + N_CRC  # 256
T_PAKET = PAKET_BIT / B_HZ          # 64 ms
MAKS_GONDERIM = 4                    # 1 + 3 yeniden iletim
ESLEME_ESIK = 0.5                    # normalize ilinti bu değerin altındaysa paket bulunamaz
S2_OLASILIK = 0.4
S3_BANT, S3_ALT, S3_UST, S3_PERIYOT = 2000.0, 6000.0, 18000.0, 25
FC_DIS_KHZ = 18.0                    # bant dışı izleme bandı 16-20 kHz (v2)
GUC_OLCUM_STD_DB = 0.5               # güç ölçümlerinin kestirim hatası (v2)

ORTAMLAR = {"sakin": (0.5, 5.0), "orta": (0.5, 10.0), "firtinali": (1.0, 15.0)}

def db2lin(x): return 10.0 ** (np.asarray(x, dtype=float) / 10.0)
def lin2db(x): return 10.0 * np.log10(x)


def s3_rho(paket_no, fc_khz=FC_KHZ):
    """S3: karıştırıcı bandının fc±2 kHz bandıyla örtüşme oranı."""
    faz = (np.asarray(paket_no) % S3_PERIYOT) / S3_PERIYOT
    jm = S3_ALT + faz * (S3_UST - S3_ALT)
    s_alt, s_ust = fc_khz * 1000 - B_HZ / 2, fc_khz * 1000 + B_HZ / 2
    ort = np.clip(np.minimum(jm + S3_BANT / 2, s_ust) - np.maximum(jm - S3_BANT / 2, s_alt), 0, None)
    return ort / S3_BANT


def grup_benzet(senaryo, d_m, jsr_db, ortam, rl_dip_db, n_paket, rng, ek_kayip_db=0.0):
    """Bir koşul grubunu benzetir; paket bazında sözlük (sütun dizileri) döndürür.
    ek_kayip_db: verici-alıcı yolundaki engellerin (balık sürüsü, kaya gölgesi) ek kaybı; yalnızca
    gazebo/canli_analiz.py kullanır, varsayılan 0 olduğundan tez deneylerinin sonuçları değişmez.
    JSR, engelsiz ortalama sinyale göre tanımlı kalır."""
    gemi, ruzgar = ORTAMLAR[ortam]
    NL = ortam_gurultusu(FC_KHZ, gemi, ruzgar) + 10 * np.log10(B_HZ)
    a = yol_genlikleri(d_m, FC_KHZ, rl_dip_db=rl_dip_db)
    ort_guc = np.sum(a ** 2)                               # rastgele fazlarda ortalama güç
    S_ort_db = SL + lin2db(ort_guc)                        # ortalama alınan sinyal (dB)
    J_lin = db2lin(S_ort_db + jsr_db) if senaryo in ("S1", "S2", "S3", "S5") else 0.0
    N_lin = db2lin(NL)

    G = MAKS_GONDERIM
    p = np.arange(n_paket)
    # --- karıştırıcı çakışma oranı rho (paket x gönderim)
    if senaryo in ("S1", "S5"):
        rho = np.ones((n_paket, G))
    elif senaryo == "S2":
        rho = (rng.random((n_paket, G)) < S2_OLASILIK).astype(float)
    elif senaryo == "S3":
        rho = np.repeat(s3_rho(p)[:, None], G, axis=1)
    else:
        rho = np.zeros((n_paket, G))
    # bant dışı (16-20 kHz) karıştırma oranı: S1/S2 karıştırıcısı sinyal bandındadır (0); S3 tarar
    rho_dis = s3_rho(p, FC_DIS_KHZ) if senaryo == "S3" else np.zeros(n_paket)
    # S5 (ek deney): geniş bantlı sabit karıştırıcı; 6-20 kHz boyunca düz spektrum,
    # 4 kHz başına alıcıda aynı güç -> izleme bandı da tamamen kaplanır
    if senaryo == "S5":
        rho_dis = np.ones(n_paket)
    # --- çok yollu sönümleme (her gönderimde yansıyan yolların fazı rastgele) + gölgeleme
    faz = rng.uniform(0, 2 * np.pi, (n_paket, G, 2))
    h = a[0] + a[1] * np.exp(1j * faz[..., 0]) + a[2] * np.exp(1j * faz[..., 1])
    S_db = SL + lin2db(np.abs(h) ** 2) + rng.normal(0, GOLGELEME_DB, (n_paket, G)) - ek_kayip_db
    S_lin = db2lin(S_db)
    snr_gercek = S_db - NL
    sinr_gercek = lin2db(S_lin / (N_lin + rho * J_lin))
    sigma = np.sqrt(1.0 / (2.0 * db2lin(sinr_gercek)))   # Eb=1 için gürültü std

    # --- bit düzeyinde BPSK: her gönderimin yumuşak örnekleri
    bit = rng.integers(0, 2, (n_paket, G, PAKET_BIT))
    s = 2.0 * bit - 1.0
    y = s + sigma[..., None] * rng.standard_normal((n_paket, G, PAKET_BIT))
    hata = (y > 0) != (bit == 1)

    es = slice(0, N_ESLEME)
    pil = slice(N_ESLEME + N_SIRA, N_ESLEME + N_SIRA + N_PILOT)
    # eşleme ilintisi: bilinen dizi ile normalize iç çarpım (1 = mükemmel)
    ys, ss = y[..., es], s[..., es]
    ilinti = np.sum(ys * ss, axis=-1) / (np.sqrt(np.sum(ys ** 2, axis=-1)) * np.sqrt(N_ESLEME))
    bulundu = ilinti >= ESLEME_ESIK
    # SNR kestirimi: eşleme + pilot üzerinden genlik ve artık gürültü
    yk = np.concatenate([y[..., es], y[..., pil]], axis=-1)
    sk = np.concatenate([s[..., es], s[..., pil]], axis=-1)
    A = np.mean(yk * sk, axis=-1)
    art = np.var(yk - A[..., None] * sk, axis=-1)
    snr_kest = lin2db(np.maximum(A, 1e-3) ** 2 / (2 * np.maximum(art, 1e-6)))
    pilot_hata = np.sum(hata[..., pil], axis=-1)
    crc_ok = bulundu & (np.sum(hata, axis=-1) == 0)

    # --- v2: boşluk aralığında ölçülen güçler (gerçek alıcıda ölçülebilir)
    NL_dis = ortam_gurultusu(FC_DIS_KHZ, gemi, ruzgar) + 10 * np.log10(B_HZ)
    taban_ic = lin2db(N_lin + rho[:, 0] * J_lin) + rng.normal(0, GUC_OLCUM_STD_DB, n_paket)
    taban_dis = lin2db(db2lin(NL_dis) + rho_dis * J_lin) + rng.normal(0, GUC_OLCUM_STD_DB, n_paket)

    # --- dur-bekle ARQ: ilk başarılı gönderim
    basarili = crc_ok.any(axis=1)
    n_gond = np.where(basarili, np.argmax(crc_ok, axis=1) + 1, G)
    gecikme = n_gond * (T_PAKET + 2 * d_m / C_SES)
    ilk = 0  # alıcının ilk gönderimde gördüğü ölçümler (öznitelikler için)
    return {
        "paket": p,
        "bulundu": bulundu[:, ilk].astype(int),
        "snr_kest_db": np.where(bulundu[:, ilk], snr_kest[:, ilk], np.nan),
        "ilinti": ilinti[:, ilk],
        "pilot_hata": np.where(bulundu[:, ilk], pilot_hata[:, ilk], -1),
        "teslim": basarili.astype(int),
        "ilk_gonderim_ok": crc_ok[:, ilk].astype(int),
        "gonderim": n_gond,
        "gecikme_s": gecikme,
        "taban_ic_db": taban_ic,
        "bant_farki_db": taban_ic - taban_dis,
        # yalnızca etki analizi için (öznitelik DEĞİL)
        "snr_gercek_db": snr_gercek[:, ilk],
        "sinr_gercek_db": sinr_gercek[:, ilk],
        "ber_gercek": hata[:, ilk].mean(axis=-1),
        "rho": rho[:, ilk],
    }
