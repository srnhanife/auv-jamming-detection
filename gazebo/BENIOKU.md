# Gazebo canlı gösterim

Tezdeki benzetimi (S0–S5, kanal modeli, F1–F10 öznitelikleri, RF ve PDR eşiği) Gazebo'da
üç AUV ile canlı gösterir. Fizik hesabı Gazebo'da değil, `src/` altındaki tez kodundadır;
Gazebo araçların hareketini, karıştırıcının etki küresini ve alarm lambasını gösterir,
ikinci pencere ise analiz grafiklerini çizer.

## Ekranda ne görülür?

**Gazebo penceresi**
- Araç gövdeleri gerçek bir AUV'nin, MBARI Tethys LRAUV'nin 3B modelidir (osrf/lrauv, Apache 2.0).
  - Sarı dokulu araç vericidir ve 1,5–2,5 km arasında gidip gelir.
  - Beyaz gövdeli, yeşil bantlı araç alıcıdır ve merkezde durur. Üstünde bir yüzey şamandırası vardır.
  - Koyu gri gövdeli, kırmızı bantlı araç saldırgandır.
- **Akustik donanım:**
  - Vericinin burnunun üstünde sarı-beyaz bir akustik modem var.
  - Alıcının sırtında 4 elemanlı yeşil bir hidrofon dizisi var.
  - Saldırganın sırtında kırmızı bir verici dizisi var.
- **Akustik paketler:** verici–alıcı hattı boyunca akan küreler gösterilir. Kürelerin rengi paketin durumunu gösterir.
  - Yeşil: ilk gönderimde teslim edildi.
  - Turuncu: ARQ yeniden iletimiyle teslim edildi.
  - Kırmızı: kayboldu. Kayıp paket hattan sapıp dibe düşer.
- **Balık sürüleri ve kayalık:** bunlar akustik yolla etkileşir.
  - Bir balık sürüsü verici–alıcı yolunu keserse o yola −3 dB ek kayıp uygulanır.
  - Bir sürü saldırgan–alıcı yolunu keserse bu kayıp karıştırıcıya uygulanır, yani JSR düşer.
  - Yol kayalığın üstünden geçerse taban sığlaşır. Dip yansıma kaybı 6 dB'den 2 dB'ye iner, yani yansıyan yol güçlenir ve çok yollu sönümleme artar.
  - Bu değerler gösterim amaçlı varsayımlardır: `canli_analiz.py` içindeki `BALIK_KAYIP_DB` ve `KAYA_RL_DIP_DB`.
  - Tez deneylerinde ek kayıp 0'dır, bu yüzden pilot sonuçlar değişmez.
- Deniz tabanı dalgalı kum ve kayalardan oluşur. Kamera su altından bakar; yüzey yarı saydam tavan olarak görünür.
- Karıştırıcı açıkken saldırganın çevresinde kırmızı saydam bir etki küresi çıkar.
- Alıcının üstündeki küçük ışık yeşilse durum normaldir. RF alarm verince kırmızı ve haleli olur.
- İşaretçiler:
  - alıcı çevresinde 1, 2, 3 ve 5 km menzil halkaları;
  - verici–alıcı akustik bağlantı hattı (rengi PDR'ye göre yeşilden kırmızıya döner);
  - karıştırıcı açıkken saldırgandan alıcıya kesikli kırmızı hat.
- Araç etiketleri ve durum yazısı da gönderilir. Ancak ogre (1) motorunda yazı işaretçileri bazı sürümlerde görünmeyebilir; bu durumda bilgi analiz panelindedir.
- Ölçek yalnızca görseldir: yatayda 1 Gazebo metresi 100 m'ye, düşeyde 20 m'ye karşılık gelir.

**Canlı izleme paneli (tarayıcı, varsayılan)**
- Betik başlayınca `http://localhost:8765` adresinde koyu temalı bir panel açılır. Tarayıcı kendiliğinden açılmazsa adresi elle açın ve Gazebo penceresinin yanına yerleştirin.
- Üst şeritte anlık değerler var: saldırgan mesafesi, JSR, SINR, karıştırma kaybı (SNR − SINR), ilk gönderim PDR'si, ARQ sonrası teslim ve ARQ kazancı, gecikme, RF olasılığı ve alarm durumu.
- Canlı grafikler:
  - konum haritası;
  - kanal kalitesi (SNR ile SINR arasındaki kırmızı alan karıştırma kaybını gösterir);
  - paket teslimi;
  - tespit: RF olasılığı, gerçek etiket ve PDR eşiği kararı.
- RF ve PDR eşiği için karışıklık matrisleri ve metrikler (makro F1, duyarlılık, yanlış alarm, doğruluk) gösterilir.
- Paket sayaçları ve senaryo bazında özet tablosu da paneldedir.
- Eski matplotlib penceresini kullanmak için betiği `--panel mpl` ile başlatın.

**Analiz penceresi (`--panel mpl`)**
- Üstten görünüm haritası.
- Gerçek SINR ve geometriden hesaplanan JSR.
- PDR, RF olasılığı ve gerçek etiket.
- Senaryo bazında canlı duyarlılık ve yanlış alarm tablosu.

## Görev modu (varsayılan): lider–takipçi konvoy, S0–S5'in hepsi

`bash gazebo/baslat.sh` komutu bu modu çalıştırır. Lider AUV (sarı) rotayı ve komutları akustik paketlerle takipçiye (beyaz-yeşil) iletir. Her adımın ilk paketi seyir/komut paketidir. Takipçi yalnızca o paket ulaşırsa lideri ve komutu öğrenir. Rota boyunca tezdeki bütün senaryolarla karşılaşılır:

| Sıra | Bölge | Senaryo | Ne olur? |
|---|---|---|---|
| 1 | Başlangıç | S0 | Normal haberleşme |
| 2 | Kayalık üstü | S0 | Taban sığ, dip yansıması güçlü, sönümleme artar |
| 3 | Fırtınalı bölge | **S4** | Gürültü yüksek, PDR düşer ama saldırı yok. PDR eşiği yanlış alarm verir, RF vermez |
| 4 | Balık sürüsü | S0 | Ses yolunda −3 dB |
| 5 | Saldırgan 1 | **S2** rastgele aralıklı | Kesik kesik kayıp |
| 6 | Saldırgan 2 | **S3** frekans taramalı | Tarama bandı sinyal bandına geldikçe kayıp |
| 7 | Saldırgan 3 (dönüş noktası) | **S1** sabit | Takipçi kör seyre geçer. **SAĞA DÖN** komutu ulaşmaz, takipçi düz devam eder. Menzilden çıkınca komutu alır ve rotayı yeniden bulur |
| 8 | Saldırgan 4 | **S5** geniş bantlı | İzleme bandı da kaplanır (F10 körleşir) |

Olaylar panelin "Görev" kartında zamanıyla listelenir. Ayrıca `gazebo/kayitlar/gorev_<tarih>_olaylar.csv` dosyasına yazılır. Gazebo kamerası takipçiyi izler; servis yoksa Entity Tree'de `alici_auv` üzerine sağ tıklayıp Follow seçin.

**Akıcı hareket:** Lider ve takipçide VelocityControl eklentisi vardır. Betik her adımda gövde hızını `/model/<ad>/cmd_vel` konusuna gönderir. Böylece Gazebo aracı adımlar arasında kendisi akıcı biçimde ilerletir, kamera takibi de takılmaz. `set_pose` yalnızca küçük sapmaları düzeltir.

## Senaryo akışı (`--mod akis`)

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
# Terminal 1 (depo kök dizininde)
export IGN_PARTITION=tez_demo
export IGN_GAZEBO_RESOURCE_PATH=$PWD/gazebo/models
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

## Deniz tabanını yeniden üretmek

`python3 gazebo/araclar/zemin_uret.py` komutu `gazebo/models/deniz_tabani/meshes/` altındaki OBJ dosyalarını yeniden üretir.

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
| "Unable to find uri[model://...]" | `IGN_GAZEBO_RESOURCE_PATH` ayarlı değil; `baslat.sh` bunu kendisi yapar. |
| Araçlar görünmüyor | Gazebo'da fareyle uzaklaşın (tekerlek). Sahne yaklaşık 160 × 160 Gazebo metresidir. |

Not: Bu klasördeki dosyalar YZ (Claude) desteğiyle yazılmıştır; öğrenci tarafından okunup test edilmelidir.

## Kesinti türü kartı (S1 ile S5 farkı)

Panelin "Kesinti türü" kartı üç şeyi canlı gösterir:

- **Spektrum:** mavi sinyal bandı (10–14 kHz), gri izleme bandı (16–20 kHz), kırmızı karıştırıcının o anda kapladığı frekanslar. S1 yalnız sinyal bandını, S5 ise 6–20 kHz'in tamamını kaplar. S3'te kırmızı pencerenin taradığı görülür.
- **Son 100 paket şeridi:** yeşil ilk gönderimde, turuncu ARQ ile, kırmızı kayıp. S1/S5'te kesintisiz kırmızı, S2'de serpiştirilmiş, S3'te düzenli patlamalar.
- **Karşılaştırma tablosu:** her senaryo için ilk kayıp, kalıcı kayıp, ortalama patlama uzunluğu ve F10.

S1 ile S5'in veri kaybı aynıdır; fark F10'dadır (S1'de büyük, S5'te ≈ 0 dB). Gazebo'da S5'in etki alanı daha büyük, mor bir küreyle (`etki_alani_genis`) gösterilir.

Statik sunum figürü: `python3 src/kesinti_grafigi.py` → `sonuclar/sunum/G14_kesinti_turleri.png`.
