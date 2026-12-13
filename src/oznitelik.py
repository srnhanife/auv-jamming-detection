"""
oznitelik.py
Paket kayıtlarından 10 paketlik, 5 adımlı pencereler ve F1-F8 öznitelikleri üretir.
Pencere etiketi: penceredeki paketlerin rho>0 oranı >= ETIKET_ESIK ise 1 (karıştırma).
Not: Bu dosya YZ (Claude) desteğiyle yazılmıştır; öğrenci tarafından okunup test edilmelidir.
"""
import numpy as np
import pandas as pd

OZNITELIKLER = ["F1_snr_ort", "F2_snr_std", "F3_pilot_ber", "F4_pdr",
                "F5_gecikme", "F6_ilinti", "F7_dsnr", "F8_dpdr",
                "F9_taban", "F10_bant_farki"]   # F9-F10: v2 (ön çalışma sonrası eklendi)


def pencerele(kayit, W=10, adim=5, etiket_esik=0.5):
    """kayit: tek koşul grubunun paket sözlüğü. Pencere satırlarından DataFrame döndürür."""
    n = len(kayit["paket"])
    satir = []
    onceki = None
    for bas in range(0, n - W + 1, adim):
        sl = slice(bas, bas + W)
        bul = kayit["bulundu"][sl].astype(bool)
        snr = kayit["snr_kest_db"][sl][bul]
        ph = kayit["pilot_hata"][sl][bul]
        f1 = np.mean(snr) if bul.any() else np.nan
        f2 = np.std(snr) if bul.sum() > 1 else np.nan
        f3 = ph.sum() / (32 * bul.sum()) if bul.any() else np.nan
        f4 = kayit["ilk_gonderim_ok"][sl].mean()
        f5 = kayit["gecikme_s"][sl].mean()
        f6 = kayit["ilinti"][sl].mean()
        r = {"F1_snr_ort": f1, "F2_snr_std": f2, "F3_pilot_ber": f3, "F4_pdr": f4,
             "F5_gecikme": f5, "F6_ilinti": f6,
             "F7_dsnr": (f1 - onceki[0]) if onceki is not None and not np.isnan(f1) and not np.isnan(onceki[0]) else 0.0,
             "F8_dpdr": (f4 - onceki[1]) if onceki is not None else 0.0,
             "F9_taban": kayit["taban_ic_db"][sl].mean(),
             "F10_bant_farki": kayit["bant_farki_db"][sl].mean(),
             "etiket": int(np.mean(kayit["rho"][sl] > 0) >= etiket_esik),
             "pencere_bas": bas}
        onceki = (f1, f4)
        satir.append(r)
    return pd.DataFrame(satir)


def eksikleri_doldur(X_egitim, X_test):
    """Tanımsız değerleri eğitim kümesindeki en kötü değerle doldurur (yalnızca eğitimden öğrenilir)."""
    kotu = {"F1_snr_ort": X_egitim["F1_snr_ort"].min(), "F2_snr_std": X_egitim["F2_snr_std"].max(),
            "F3_pilot_ber": 0.5}
    return X_egitim.fillna(kotu), X_test.fillna(kotu)
