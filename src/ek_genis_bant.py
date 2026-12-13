"""
ek_genis_bant.py
Ek deney (E4e): geniş bantlı (barrage) karıştırma ve F10 bağımlılığı.
S5: sinyal bandını ve 16-20 kHz izleme bandını birlikte kaplayan sabit karıştırıcı.
Sorular: (a) S5'i hiç görmemiş model S5'i yakalar mı? (b) S5 eğitime eklenince başarım
ne olur? (c) F10 olmadan başarım ne olur?
Kullanım: python src/ek_genis_bant.py [hizli]
Not: Bu dosya YZ (Claude) desteğiyle yazılmıştır; öğrenci tarafından okunup test edilmelidir.
"""
import sys, os, itertools, json, warnings
import numpy as np, pandas as pd
from sklearn.ensemble import RandomForestClassifier
from simulasyon import grup_benzet
from oznitelik import pencerele, OZNITELIKLER, eksikleri_doldur
from veri_uret import uret, MESAFELER, JSRLER, N_KARISTIRMA, RL_DIP
from deneyler import olc, grup_bol, PdrEsigi

warnings.filterwarnings("ignore")
CIKTI = "sonuclar/o9/ek_genis_bant"
os.makedirs(CIKTI, exist_ok=True)
TOHUMLAR = [42] if (len(sys.argv) > 1 and sys.argv[1] == "hizli") else [42, 43, 44, 45, 46]
F10SUZ = [f for f in OZNITELIKLER if f != "F10_bant_farki"]


def s5_uret(tohum, ilk_gid):
    rng = np.random.default_rng(tohum + 1000)
    pen = []
    for k_, (d, j, o) in enumerate(itertools.product(MESAFELER, JSRLER, ("sakin", "orta"))):
        k = grup_benzet("S5", d, j, o, RL_DIP, N_KARISTIRMA, rng)
        pen.append(pencerele(k).assign(grup=ilk_gid + k_, senaryo="S5", mesafe=d, jsr=j, ortam=o))
    return pd.concat(pen, ignore_index=True)


def rf(tohum):
    # pilotta 5 tohumun 4'ünde seçilen ayar (100 ağaç, derinlik 10)
    return RandomForestClassifier(n_estimators=100, max_depth=10, class_weight="balanced",
                                  random_state=tohum, n_jobs=4)


def kayit(tohum, deney, model, ozn, te, yp):
    r = olc(te.etiket.values, yp)
    s5 = (te.senaryo == "S5").values & (te.etiket == 1).values
    r.update({"tohum": tohum, "deney": deney, "model": model, "oznitelik": ozn,
              "duyarlilik_S5": float(np.mean(yp[s5] == 1)) if s5.any() else np.nan,
              "far_S4": float(np.mean(yp[(te.senaryo == "S4").values] == 1))})
    return r


def calistir():
    satir = []
    for tohum in TOHUMLAR:
        pen, _ = uret(tohum)
        s5 = s5_uret(tohum, pen.grup.max() + 1)
        tr, te = grup_bol(pen, tohum)
        tr5, te5 = grup_bol(s5, tohum)
        te_ek = pd.concat([te, te5], ignore_index=True)
        # (a) S5'i görmemiş model, S5 dâhil test
        for ozn, fs in (("F1-F10", OZNITELIKLER), ("F10 hariç", F10SUZ)):
            Xtr, Xte = eksikleri_doldur(tr[fs], te_ek[fs])
            m = rf(tohum).fit(Xtr, tr.etiket)
            satir.append(kayit(tohum, "a) S5 eğitimde yok", "Random Forest", ozn, te_ek, m.predict(Xte)))
        Xtr, Xte = eksikleri_doldur(tr[OZNITELIKLER], te_ek[OZNITELIKLER])
        b = PdrEsigi().fit(Xtr, tr.etiket, groups=tr.grup)
        satir.append(kayit(tohum, "a) S5 eğitimde yok", "PDR eşiği", "F4", te_ek, b.predict(Xte)))
        # (b) S5 eğitime eklenmiş
        tr_ek = pd.concat([tr, tr5], ignore_index=True)
        for ozn, fs in (("F1-F10", OZNITELIKLER), ("F10 hariç", F10SUZ)):
            Xtr, Xte = eksikleri_doldur(tr_ek[fs], te_ek[fs])
            m = rf(tohum).fit(Xtr, tr_ek.etiket)
            satir.append(kayit(tohum, "b) S5 eğitimde var", "Random Forest", ozn, te_ek, m.predict(Xte)))
        Xtr, Xte = eksikleri_doldur(tr_ek[OZNITELIKLER], te_ek[OZNITELIKLER])
        b = PdrEsigi().fit(Xtr, tr_ek.etiket, groups=tr_ek.grup)
        satir.append(kayit(tohum, "b) S5 eğitimde var", "PDR eşiği", "F4", te_ek, b.predict(Xte)))
        # F10 dağılımı: S0/S4 normal ve S1/S5 karıştırma pencerelerinde
        print(f"tohum {tohum} bitti")
    S = pd.DataFrame(satir)
    S.to_csv(f"{CIKTI}/e4e_sonuclar.csv", index=False)
    ozet = S.groupby(["deney", "model", "oznitelik"])[["makro_f1", "far", "duyarlilik_S5", "far_S4"]].agg(["mean", "std"]).round(3)
    print(ozet)
    ozet.to_csv(f"{CIKTI}/e4e_ozet.csv")
    # F10 dağılımı (tohum 42)
    pen, _ = uret(42); s5 = s5_uret(42, pen.grup.max() + 1)
    hep = pd.concat([pen, s5], ignore_index=True)
    d = hep[hep.senaryo.isin(["S0", "S4"]) | (hep.etiket == 1)].groupby(["senaryo", "ortam"])["F10_bant_farki"].describe()[["mean", "std", "25%", "75%"]].round(2)
    print(d); d.to_csv(f"{CIKTI}/f10_dagilimi_t42.csv")


if __name__ == "__main__":
    calistir()
