# Gazebo canlı gösterim

Tezdeki benzetimi (S0–S5, kanal modeli, F1–F10 öznitelikleri, RF ve PDR eşiği) Gazebo'da
üç AUV ile canlı gösterir. Fizik hesabı Gazebo'da değil, `src/` altındaki tez kodundadır;
Gazebo araçların hareketini, karıştırıcının etki küresini ve alarm lambasını gösterir,
ikinci pencere ise analiz grafiklerini çizer.

## Ekranda ne görülür?

**Gazebo penceresi**
- Yeşil AUV alıcıdır ve merkezde durur. Sarı AUV vericidir ve 1,5–2,5 km arasında gidip gelir. Kırmızı-siyah AUV saldırgandır.
- Saldırganın etrafındaki kırmızı saydam küre karıştırıcının açık olduğunu gösterir.
- Alıcının üstündeki lamba yeşilse durum normaldir, kırmızıysa RF karıştırma alarmı vermiştir.
- İşaretçi servisi varsa verici ile alıcı arasında bir hat ve bir durum yazısı da çıkar. Hattın rengi PDR'ye göre yeşilden kırmızıya döner.
- Ölçek yalnızca görseldir: yatayda 1 Gazebo metresi 100 m'ye, düşeyde 20 m'ye karşılık gelir.

**Analiz penceresi**
- Üstten görünüm haritası.
- Gerçek SINR ve geometriden hesaplanan JSR.
- PDR, RF olasılığı ve gerçek etiket.
- Senaryo bazında canlı duyarlılık ve yanlış alarm tablosu.

## Senaryo akışı

| Sıra | Senaryo | Ortam | Saldırgan |
|---|---|---|---|
| 1 | S0 normal | sakin | 8 km uzakta, kapalı |
| 2 | S1 sabit karıştırma | orta | 8 km'den 1,5 km'ye yaklaşır |
| 3 | S2 rastgele aralıklı | orta | 1,5–2 km |
| 4 | S3 frekans taramalı | orta | 2–2,5 km |
| 5 | S4 normal | fırtınalı | uzaklaşır, kapalı |
| 6 | S5 geniş bant | orta | 8 km'den 1,5 km'ye yaklaşır |

JSR geometriden hesaplanır: JSR = [SL_J + 10log10(Σb²)] − [SL + 10log10(Σa²)], burada SL = 150 dB ve SL_J = 145 dB'dir.
Saldırgan yaklaştıkça JSR yükselir ve tespit kolaylaşır.

## Kurulum (Ubuntu + Ignition Gazebo Fortress)

```bash
cd ~
git clone https://github.com/srnhanife/auv-jamming-detection.git
cd auv-jamming-detection
git checkout gazebo-gorsellestirme
bash gazebo/kurulum.sh          # bir kerelik: python3-venv, python3-tk, pip paketleri
```

## Çalıştırma

Tek komutla çalıştırmak için:

```bash
bash gazebo/baslat.sh                    # tam akış (yaklaşık 3 dakika)
bash gazebo/baslat.sh --senaryo S1       # tek senaryo
bash gazebo/baslat.sh --dongu            # sürekli tekrar (sunumda)
```

İki terminalle çalıştırmak için. Her iki terminalde de aynı `IGN_PARTITION` değeri olmalıdır:

```bash
# Terminal 1
export IGN_PARTITION=tez_demo
ign gazebo gazebo/worlds/tez_simulasyonu.sdf --render-engine ogre

# Terminal 2
export IGN_PARTITION=tez_demo
source .venv/bin/activate
python3 gazebo/canli_analiz.py
```

Gazebo'yu açmadan yalnızca analiz panelini görmek için:

```bash
python3 gazebo/canli_analiz.py --gazebo-yok
```

## Çıktılar

Çalışma bitince ya da pencere kapatılınca şu dosyalar yazılır. Bu dosyalar tez şekli veya sunum için kullanılabilir.

- `gazebo/kayitlar/demo_<tarih>.csv`: her pencere için konumlar, JSR, F1–F10, etiket, RF ve PDR kararları.
- `gazebo/kayitlar/demo_<tarih>.png`: analiz panelinin son hâli.

## Sorun giderme

| Belirti | Çözüm |
|---|---|
| "Gazebo dünyası bulunamadı" | Gazebo açık mı, iki terminalde `IGN_PARTITION` aynı mı? `ign service -l \| grep set_pose` bir satır vermeli. |
| Araçlar kıpırdamıyor ama panel çalışıyor | Gazebo'da sol alttaki ▶ (oynat) düğmesine basın. |
| Gazebo siyah ekran veya çöküyor (sanal makine, WSL) | `--render-engine ogre` ile çalıştırın; gerekirse `export LIBGL_ALWAYS_SOFTWARE=1`. |
| Analiz penceresi açılmıyor | `sudo apt install python3-tk` |
| Araçlar görünmüyor | Gazebo'da fareyle uzaklaşın (tekerlek). Sahne yaklaşık 160 × 160 Gazebo metresidir. |

Not: Bu klasördeki dosyalar YZ (Claude) desteğiyle yazılmıştır; öğrenci tarafından okunup test edilmelidir.
