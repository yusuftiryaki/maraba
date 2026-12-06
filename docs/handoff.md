# Proje Devir Teslim Notu (session handoff)

> Bu dosya, projenin o ana kadarki tüm kararlarını ve durumunu taşır.
> Yeni bir Claude session'ı bunu okuyarak kaldığı yerden devam edebilir.
> **Kullanıcı Türkçe konuşuyor — Türkçe yanıt ver.**

## Hedef
Hoverboard parçalarından **dış mekan otonom yer robotu**. Açık alanda
(bahçe/park/tarla) GPS waypoint takibi. Prototip kalitesi — su geçirmezlik vb. yok.

## Kullanıcı profili
Backend yazılım geliştirme uzmanı, **ROS 2 deneyimi var**. Yazılım tarafı risksiz;
riskler fizik/elektrik/RF tarafında. Ek bütçe ~2-3 bin TL.

## Donanım envanteri
- Hoverboard ×2 (birinin bataryası ölü) → 4 hub motor, 2 anakart, 36V 10S batarya
- Raspberry Pi 4, ESP32
- **6 eksenli** IMU (MPU6050 sınıfı — magnetometer YOK)
- GPS **NEO-6M** (~2.5-5 m doğruluk)
- Pi Camera V2, buck converter, çarpma sensörü, butonlar, kablolar

## Anakartlar (kritik)
- **Kart 1 (kullanılacak):** `TXTY150914NNC-6052MAIN_V2.1`, **STM32F103 LQFP64**.
  Yan kart: `TXTY150911NNC-6052BLB_V8.1`.
  *(2026-10-16, fotoğrafla)* **Sarı kasalı** hoverboard'da. Çip üstü
  `ARM STM32 … RCT6` (F103 kısmı karalamanın altında) — GD32 değil gibi, ama
  kesin karar `st-info --probe`. Yanındaki kartın etiketi
  `TXTY150914NNC-6052FB_V2.1` (LQFP48 MCU + küçük QFN IMU, ayak sensörü pad'leri)
  — yukarıdaki `BLB_V8.1` ile aynı kart değil; BLB diğer yarıda olabilir,
  doğrulanmadı. ✅ **SWD = `J4`, ölçüldü (2026-10-16):** çipin sol üstünde 3 yuvarlak
  pad — sol = SWCLK (bacak 49), orta = GND, sağ = SWDIO (bacak 46); 3V3 yok.
  Tablo `bringup-checklist.md` adım 1'de. Pin 1 = çip gövdesindeki nokta
  (sol alt); PCB'deki sol üst beyaz üçgen yanıltıcı.
- **Kart 2 (ertelendi):** *(2026-10-16)* **gri/gümüş kasalı** hoverboard'da;
  alt kartta `GND A B` pad'leri görüldü. Çip yanında 4 delikli pad sırası var
  (Kart 2'nin, Kart 1'in değil — karıştırma). `TSX1-6052-JYV2.0` yan kart etiketi, **GD32**.
  Alt kartında `FLASH` ipek baskılı pad grubu + `A B` padleri var.
- ⚠️ **Araştırma sonucu: TXTY 6052 varyantı hiçbir yerde belgelenmemiş.**
  (EFeru, RoboDurden varyant DB'si, forumlar tarandı — kayıt yok.)
  MCU/firmware seviyesi (unlock, USART rolleri, protokol) tüm STM32F103R
  kartlarında aynı → güvenilir. **Fiziksel pinout'lar (SWD pad sırası,
  hangi konnektör USART2/3, GND/15V/TX/RX sırası, hall sırası) MUTLAKA
  multimetreyle doğrulanmalı** — tahmin yürütülmemeli.

## Alınmış kararlar (gerekçeleriyle)
1. **Form: 4 noktalı statik platform** (2 tahrikli + caster), kendi kendine
   dengelenen DEĞİL. Kontrol basit kalsın, otonomiye odaklanılsın.
2. **2WD önce, STM32 kartıyla.** GD32 kartı ayrı/olgunlaşmamış firmware yolu
   gerektirdiği için **arka aks yükseltmesi olarak ertelendi**. Riski ikiye
   katlamamak için. ESP32 katmanı ikinci kartı sonradan eklemeye açık.
3. **LIDAR yok** — ucuz 2D LIDAR güneşte kötü + bütçe. Katmanlı algı:
   GPS+IMU (uzak) / kamera (orta, zemin segmentasyonu) / çarpma (temas).
   ~~ultrasonik (yakın)~~ katmanı **2026-10-08'de çıkarıldı** (karar 8).
4. ⚠️ **Magnetometer şart (QMC5883L ~100 TL).** 6-eksen IMU + NEO-6M duruyorken
   **yön (heading) veremiyor** (GPS course-over-ground sadece >1 m/s'de anlamlı).
   Direğe, gövdeden **>30 cm** yukarı, motor kablolarından uzağa monte + hard/soft
   iron kalibrasyon. Yedek: GPS ile "yön başlatma manevrası" (5 m düz git, gyro'yu
   çapala).
5. **5 m GPS hatası** → sadece **açık alan, geniş koridor** görevleri. "Kaldırımda
   markete git" bu donanımla mümkün değil (RTK gerekir).
6. **İki hız katmanı:** Pi = yavaş akıllı sensörler (IMU, mag, GPS, kamera →
   lokalizasyon/algı). ESP32 = hızlı refleks (E-stop, çarpma).
   **Pi asla motorlarla doğrudan konuşmaz.**
7. **IMU → Pi I2C** (ESP32'ye değil; denge robotu yapmıyoruz, lokalizasyon Pi'da).
8. ~~**Ultrasonik → ESP32** (refleks katmanı)~~ — **TASARIMDAN ÇIKARILDI
   (2026-10-08, kullanıcı kararı).** Sensör alınmayacak, firmware eklentisi
   yazılmayacak. ⚠️ **Bedeli:** kamera (orta menzil, henüz yazılmadı) ile tampon
   (temas) arasında hiçbir şey kalmıyor. Survey edilmemiş bir engeli robot
   ancak **çarpınca** fark eder — ve çarpma vetosu sadece ileriyi keser,
   sıkışmayı da yığın göremiyor (A3c tuzak 3). Numara, başka yerlerdeki
   "karar 8" atıfları bozulmasın diye korundu.
   *(2026-10-16)* Ara çözüm onaylandı: **tampon temas haritası + insan
   etiketi** (`docs/missions.md` "Robotun kendi tespit ettiği engeller").
   Menzil sensörü kararı ilk saha denemelerinden sonra; kullanıcı ileride
   **derinlik kamerasını** değerlendirecek.
9. **GPS → USB-TTL**, tercihen **FTDI** (ESP32'nin çipiyle VID:PID çakışmasın).
10. ⚠️ **Sahte sensörler elle türetilmiş fiziğe çivilenir, kendi matematiğine
    değil** (2026-07-17, A6'dan sonra alındı). Bir fikstürü kendi formülüyle
    test etmek, onun sadece kendisiyle tutarlı olduğunu kanıtlar. Somut bedeli:
    `fake_bus` alanı aynalıyordu, testin `heading_of`'u aynı işareti geri
    çeviriyordu, 17 test yeşildi ve A2 haftalarca "bozuk" göründü. Kural:
    her sahte sensör için elle hesaplanmış sayılara karşı **en az bir** test
    (`test_field_matches_hand_computed_physics` deseni).
11. ⚠️ **Yönle ilgili her şey SÜPÜRÜLEREK test edilir, tek noktada değil**
    (2026-07-17). Ayna, 90° montaj ofseti ve yanlış declination — üçü de tek bir
    yönde kusursuz görünür, ve tüm testlerimiz yaw=0'da başlıyordu (`sin(0)=0`,
    aynalı ve doğru alan orada birebir aynı). Yön testleri robotu **tam tur**
    döndürmeli (`test_absolute_yaw_holds_through_a_full_turn`).

12. ⚠️ **Engel haritası `map` frame'inde yayınlanır, `sim_world`'de değil**
    (2026-09-08). Bu bir etiket seçimi değil, bir **iddia**: engellerin robotun
    navigasyon yaptığı **aynı datum'da survey edildiğini** söyler. Böylece datum
    hatası ortak-mod olur — haritayı ve robotun kendi konum tahminini birlikte
    kaydırır, yani kapanır. Robotun kendi sensörüyle kurduğu harita **değildir**;
    onun hatası canlı lokalizasyon hatasıdır ve kapanmaz, ayrıca menzil sensörü
    ister (envanterde yok). Ayrım `nav2.yaml`'ın başlığında da yazılı:
    **survey edilmiş** engeli dolanır, **survey edilmemiş** engeli göremez ve
    içine sürer.

13. **Elektronik ve mekanik ayrı beslenir** (2026-10-08, kullanıcı kararı).
    Pi + ESP32 bir **powerbank**'ten, motorlar 36V paketten. Sebep: 42V'a
    dayanan ≥5A buck pahalı ve motor gürültüsü Pi'ın beslemesine hiç girmesin.
    Bedeli: powerbank ayrı şarj edilir ve bitince Pi **uyarısız** kapanır;
    eksiler yine tek ortak GND'de birleşmek zorunda (UART + INA228).

## Güç / E-stop tasarımı
```
Powerbank 5V/≥3A ────────────────→ Pi (+ USB ile ESP32)   [ELEKTRONİK, her zaman açık]
Batarya 36V → [20A/60V sigorta] → [E-stop] → anakart 36V  [MEKANİK: MCU + motorlar]
        eksiler tek ortak GND'de birleşir
```
- **Elektronik ile mekaniğin beslemesi AYRI** (karar 13). Buck yok.
- **MCU'ya ayrı besleme YOK** — anakartın kendi regülatörü 36V'tan üretiyor.
- E-stop → MCU de söner → motorlar **coast** ile durur (aktif fren yok) →
  geri dönüşte **hoverboard güç butonuna basmak gerekir** (self-latch).
- MOSFET köprüleri motor gücüyle aynı 36V barasında → "sadece motoru kes,
  MCU'yu ayakta tut" fiziksel olarak mümkün değil. Bilinçli seçim.
- Tüm GND'ler **tek ortak nokta**da birleşir (UART'ın çalışması buna bağlı).

## A2'de bulunan tuzaklar (hepsi sessizce yanlış davranıyordu, hiçbiri hata vermedi)
1. **`navsat_transform`'un IMU topic'i `imu`, `imu/data` DEĞİL.** `("imu/data",
   "imu/data")` remap'i no-op'tu; düğüm kimsenin yayınlamadığı `/imu`'yu dinledi,
   dönüşümü hiç hesaplamadı, **`/fromLL` dünyadaki her koordinat için (0,0)
   döndürdü**. Hiçbir şey hata vermedi — GPS waypoint'leri sadece başka yere sürdü.
   Kontrol: `ros2 node info /navsat_transform`.
2. **`magnetic_declination_radians` manyetometre yokken 0 olmalı.** Sapma
   *manyetometre* okumasını düzeltir; bizde manyetometre yok, o yüzden 0.112
   koymak map frame'ini 6.4° döndürdü. `/fromLL` ile ölçüldü.
3. **`xy_goal_tolerance` > lookahead mesafesi olamaz.** RPP "hedefe vardım mı"
   sorusunu **takip noktasına** olan mesafeyle kıyaslıyor. Tolerans (1.5) >
   lookahead (0.4) olunca RPP kalıcı olarak "vardım, hedef yönüne döneyim"
   moduna girdi: **linear hız sıfır**, robot yerinde titredi. Belgelenmemiş bağlantı.
4. **`plugins: []` ROS 2'de ifade edilemez** — boş YAML listesi tipini kaybeder,
   `rclcpp` "No parameter value set" ile abort eder. Costmap katmanı istemesek de
   listeye bir şey koymak gerekiyor (`inflation_layer`, şişirecek engel yok).
5. **`default_server_timeout: 20` (ms) iş istasyonu varsayıyor.** Planner ACK'i
   yetiştiremeyince BT, robotun fiziksel olarak vardığı waypoint'i "başarısız"
   saydı. 1000 yapıldı — **Pi 4 bu kutudan yavaş, hızlı değil.**
6. **`stop_on_failure: false` + `missed_waypoints`**: action `SUCCEEDED` döner
   ama waypoint'ler kaçırılmış olabilir. Sadece status'e bakma, `missed_waypoints`'i say.
7. **Kendi sim'imizde frame çakışması:** `sim_node` ground truth'u `map` diye
   yayınlıyordu, ama `navsat`'ın `map`'i datum'un GPS hatasıyla çapalı — iki farklı
   origin aynı ismi taşıyordu. Artık **`sim_world`**.

## A3c'de bulunan tuzaklar (costmap'lere ilk kez gerçek engel konunca)
1. **StaticLayer, harita gelmezse costmap'i hiç hazır etmiyor.** "Engel yoksa
   harita yayınlama" kararı engelsiz her koşuda Nav2'yi tamamen öldürdü — her
   hedef `status 6` ile abort. Boş harita **her zaman** yayınlanmalı: sessizlik
   "engel yok" demek değil, "planlayıcı hiç başlamadı" demek. Bunu yakalayan
   şey **karşıt testti**; kabul testi tek başına yemyeşildi.
2. **Inflation hiç engelle sınanmamıştı.** `inflation_radius: 0.55`
   (robot_radius + 0.15) NavFn için yeterli ama RPP için değil: 1.5 m lookahead
   ile viraj kesiyor ve planlanan yolun **içinden** geçiyor. Ölçülen: robot
   duvar ucuna tam 0.70 m temas mesafesinde sıkıştı. Marj robotun gövdesini
   değil **kontrolcünün viraj kesmesini** de kapatmalı → `1.0` /
   `cost_scaling_factor 2.0`.
3. ⚠️⚠️ **SIKIŞAN ROBOT İÇİN NAV2 "SUCCEEDED" DİYOR.** Çarpışmada tekerlekler
   dönmeye devam ediyor → hall sensörleri komut hızını bildiriyor → odometri
   entegre ediyor → EKF inanıyor (yaw gyro'dan geliyor ama **vx tekerlekten** ve
   onu yalanlayan hiçbir şey yok) → goal checker vardığını görüyor. Sadece
   ground truth hareket etmediğini biliyor. **Gerçek robot da aynen böyle
   davranacak** — kayaya dayanmış hub motorlar sağlıklı 0.5 m/s bildirir.
   `test_an_unsurveyed_obstacle_jams_the_robot_and_nav2_claims_success` bunu
   kalıcı belgeliyor; **düzeltildiği gün test patlar, amacı bu.**
   Çözüm "robot gerçekten hareket ediyor mu" sorusuna ikinci bir görüş ister ve
   adayların hepsi donanıma bağlı: GPS (yaw sorunu bu yığında `ekf_global`'ı
   dışarıda tutuyor), INA228 akımı (SP1 yazılımı hazır, sensör alınmadı),
   tampon (sadece temas, bu duvara dik giriliyor).
4. **`use_collision_detection: false`'ın gerekçesi çürüdü.** Kapalı olma sebebi
   "costmap boş, kontrol her zaman geçer" idi — ve geçmeyen bir kontrol,
   olmayandan **kötüdür**, çünkü kontrol gibi okunur. Costmap dolunca açıldı.
5. **`wait_for_server` bir hazır olma kontrolü DEĞİL.** Nav2 action server'ını
   CONFIGURE'da açıyor ama ACTIVATE'e kadar hedefi reddediyor; ikisi client'tan
   ayırt edilemiyor. Sabit uykuyla kurulan test yükte kararsızlaştı ("Nav2
   rejected the goal" — navigasyon hatası gibi okunur, aslında yarıştır).
   Kabul edilene kadar tekrar denenmeli.
   ⚠️ **Devamı (A3e, 2026-09-08): tekrar denemek de yetmedi.** 20 sn uyku +
   45 sn hedef tekrarı, suite A3e ile uzayıp Nav2'den önce **iki Gazebo dünyası**
   kalkmaya başlayınca çöktü: tam suite'te 4 Nav2 testinden **2'si patladı**,
   aynı dosya **tek başına 4/4 geçerken**. Ayırt edici deney buydu; yoksa
   "navigasyon bozuldu" diye okunuyordu.
   **Gerçek çözüm:** `lifecycle_manager_navigation/is_active` — tahmin değil,
   cevap. Ölçüldü: servis manager başlar başlamaz görünüyor (yani **varlığı
   bir şey ifade etmiyor**), çağrı ise geçişler bitene kadar **bloke ediyor**
   (boş makinede 4.3 sn) ve sonra `True` dönüyor. `Nav2Stack` artık uyumuyor,
   bunu bekliyor; hedef tekrarı sadece yedek olarak duruyor.

## A3'te bulunan tuzaklar (fizik ilk kez GERÇEKTEN koşunca)
A3a "yazılmış" görünüyordu: kod, SDF, launch, birim testleri, hepsi yeşil. Fizik
bir kez bile koşturulmamıştı ve **aşağıdakilerin tamamı sessizce yanlıştı.**

1. ⚠️⚠️ **Gazebo DiffDrive'ın `/odometry`'si GROUND TRUTH DEĞİL.** Tekerlek
   joint açılarından yaptığı ölü hesap — yani tam olarak hall sensörlerinin
   muadili. Tekerlekler boşta dönerken de mesafe saymaya devam eder.
   **Ölçüldü:** eski modelde `/odometry` **5.47 m** derken gerçek poz
   **3.8e-9 m** idi; robot hiç kımıldamamıştı. Önceki oturumun elle bakıp
   "model GERÇEKTEN SÜRÜYOR (x: 0 → 14.2 m)" notu **bu yüzden yanlıştı**.
   Ground truth artık ayrı bir `OdometryPublisher`'dan geliyor. İkisi tek
   topic'e düşerse `/ground_truth` ile `/odom` **tanım gereği** uyuşur ve bu
   dünyada ölçülen her lokalizasyon sayısı totolojiye döner.
2. **`<pose>`'suz bir `<link>` model orijininde durur ve joint'in `<pose>`'u
   çocuğunu TAŞIMAZ.** İki tekerlek de orijinde, gövde kutusunun içine gömülü,
   hiçbir şeye değmiyordu; okuyanın "tekerlek yerleşimi" sandığı `<pose>`'lar
   joint'lerin üzerindeydi. Gazebo yine de onları hız kontrolüyle döndürdü,
   DiffDrive yine de odometri yayınladı. Yüzeydeki her işaret ("sim koşuyor,
   model spawn oluyor, odometri artıyor") çalışan bir robota benziyordu.
3. **`bridge.yaml` ile SDF farklı topic isimleri söylüyordu** ve köprü bunu
   şikâyet etmez: GZ→ROS tarafı sessiz kalır, ROS→GZ tarafı her komutu yutar.
   Köprünün tamamı hiçbir şeye bağlı değildi. Artık `test_gazebo_config.py` iki
   dosyayı birlikte ayrıştırıp karşılaştırıyor — **Gazebo'suz, 0.06 saniyede.**
4. **`/clock` köprülenmemişti VE `use_sim_time` hiçbir yerde set edilmiyordu.**
   İkisi aynı anda eksik olduğu için ikisi de görünmedi: `/clock` olmadan sim
   zamanına ayarlı bir düğüm asılı kalır ve biri fark ederdi. `use_sim_time`
   argümanı description/localization/nav2'de vardı, **`robot.launch.py` onu hiç
   tanımlamıyordu**; şimdi köprü ve battery dahil her düğüme geçiyor.
   ⚠️⚠️ **GERÇEK ROBOTTA ASLA `true` OLMAZ** (varsayılan `false`). Sebebi
   **ölçüldü** (`use_sim_time=True`, `/clock` yayınlayan yok, 4 sn):
   **rclpy timer'ı 0 kez tetiklendi.** Yani `_tx_tick` hiç koşmaz — köprü
   komut da göndermez, odometri de, diagnostics de. Motorlar durur (ESP32'nin
   200 ms watchdog'u devreye girer), *yani güvenli tarafa düşer*; ama
   drivetrain düğümü **sessizce tamamen ölmüştür** ve sebebini söyleyen hiçbir
   log yoktur. Robot durur ve neden durduğunu kimse bilmez.
   ⚠️ Not: burada bir kez "son `/cmd_vel` gönderilmeye devam eder" diye
   yazılmıştı — **yanlıştı, ölçülmeden yazılmıştı.** Timer koşmadığı için
   tekrar gönderim de yok. Sonuç (robotta asla açma) aynı, gerekçe değil.
   Ölçüm artık test:
   `test_sim_time_without_a_clock_silences_the_bridge_instead_of_freezing_it`
   (hoverboard_bridge). Karşıt kontrol de yapıldı — `use_sim_time` kapalıyken
   aynı timer 4 sn'de **80 kez** tetikleniyor, yani test boş değil. İleride
   rclpy donmuş saatte timer koşturmaya başlarsa test patlar, ve o gün bu uyarı
   yorumdan çıkıp `bridge_node`'a gerçek bir korumaya dönüşmek zorunda.
5. **"RTF 2-3" iddiası yanlıştı.** `/stats`'tan ölçüldü: `<physics>` elementi
   hiç yokken bile step **1 ms**, gerçekleşen RTF **1.0000**. `empty.sdf`'e
   yine de açık `<physics>` konuldu — davranışı değiştirmiyor, sayıyı
   Gazebo sürüm yükseltmesinin sessizce kaydıramayacağı hale getiriyor.
6. **gz-sim, contact sensörünün topic'ini KENDİ üretir ve SDF'teki `<topic>`'u
   yok sayar.** Gerçek isim `/world/<dünya>/model/<model>/link/<link>/sensor/
   <sensör>/contact`, yani dünya veya model adını değiştirmek
   `/collision_truth`'u sessizce kör eder. `test_gazebo_config.py` ismi
   kopyalamak yerine yeniden kuruyor.
7. **İki `gz` sunucusu hata değil, sessiz felakettir.** İkisi de
   `/world/empty/...` üzerinde cevap verir: engel bir dünyaya spawn olur, robot
   ötekinde sürer, köprü hangisini bulduysa ona bağlanır. Bu yaşandı — test
   "x=4.93'te durdu, 2.15 bekleniyordu" dedi ve bozuk fizik gibi okundu.
   Fixture artık aynı anda tek dünyaya izin veriyor ve önce kalıntı arıyor.
8. **`/odom` ile `/ground_truth`'un en yeni mesajları AYNI ANA ait değil.**
   `/odom` pty gidiş-dönüşünün gecikmesini taşır; 1 m/s'de iki örnek ~10 ms ve
   ~10 mm ayrı düşüyordu — ölçülmek istenen patinajla aynı büyüklükte ve
   makul görünen bir işarette. İkisi tek damgaya interpole ediliyor; bu
   düzeltme patinajsız kontrol koşusunu **−19 mm'den −2 mm'ye** taşıdı.
   (Bu arada köprüde sistematik bir odometri sapması olduğu şüphesi de böyle
   çürüdü: sapma benim ölçüm kusurumdu.)

### A3'te ölçülen sayılar (Gazebo, fizik VAR)
Tam zincir: `/cmd_vel` → `hoverboard_bridge` → pty → `Esp32Sim` →
`GazeboBackend` → Gazebo → hall → `/odom`, `/ground_truth`'a karşı.

| Ölçüm | Değer |
|---|---|
| Durdan **adım** komutla 2.5 m'de patinaj, v=0.25 / 0.5 / 1.0 m/s | **+8.4 / +35.0 / +143.4 mm** |
| Elle türetilen alt sınır `v²/(2·μ·g)`, μ=0.5 | 6.4 / 25.5 / 102.0 mm |
| Ölçülenin sınıra oranı | 1.31 / 1.37 / 1.41 (her hızda aynı) |
| Aynı 2.5 m, aynı 1.0 m/s, ama **rampalı** (karşıt test) | **−2.4 mm** |
| 3 tekrarın yayılımı | < 2 mm |
| 8 yönde gerçek rota ile burun yönü farkı | **0.02°** |
| Engele çarpma noktası (elle: 3.0 − 0.5 − 0.35) | **2.1500 m** |
| Sıkışmışken 6 sn'de: gerçek / `/odom` | **0.0000 m / +2.97 m** |
| ~8 m karede ham `/odom` poz hatası (patinajın asıl bozduğu şey) | **0.077 m** (kararlı: 0.074–0.082) |
| Aynı karede EKF poz hatası (boş makine, 4 koşu) | **0.095 m** (kinematik: 0.083 m) — gz 8.11.0 + `ax` açık; güncel: 0.073–0.079 m (A3e, 2026-10-15) |
| Aynı karede EKF yaw hatası | **3.9°** (kinematik: 4.3°) — güncel: 3.2–3.4° |
| Patinaj: pencere seyirde biterse / duruşu içerirse | **+0.1367 m / +0.0126 m** |

> **Patinajın neden alt sınırı elle türetilebiliyor:** DiffDrive joint'leri hızla
> sürdüğü için adım komutta temas yüzeyi anında `v`'ye fırlar, gövde ise hâlâ
> durur — patinaj başlar. Sürtünme gövdeyi en fazla `a = μ·g` ile hızlandırabilir
> (bu, tahrikli tekerleklerin ağırlığın TAMAMINI taşıdığı hal; bizimkiler
> taşımıyor, hızlanınca yük arka caster'a biner). Patinaj gövde `v`'ye ulaşınca
> biter: tekerlek `v·t` rapor ederken gövde `v·t/2` gitmiştir, fark `v²/(2a)`.
> `μ·g` bunu **bir tavan hızlanma** yaptığı için sonuç bir **alt sınır**, uydurma
> bir eğri uydurması değil. Ölçülenin sınıra oranının her hızda 1.4 çıkması da
> tam olarak yük transferi açığının imzası.
>
> **Karşıt test neden ŞART:** patinaj tek başına "odometri fazla sayıyor"
> demekten ibaret ve bunu bir tekerlek yarıçapı / birim-başına-rpm ölçek hatası
> da yapar. Ayıran şey **sabit mesafede** ölçmek: ölçek hatası her hızda AYNI
> fazlalığı verir, sürtünme patinajı `v²` ile büyür. Ölçülen oranlar 4.17 ve
> 4.10 (beklenen 4.0); ölçek hatası 1.0 verirdi. İkinci karşıt test rampa: aynı
> hız, aynı mesafe, sadece lastikten sahip olmadığı kuvvet istenmiyor → patinaj
> 60 kat küçülüyor ve işareti dönüyor.
>
> ⚠️ **PATİNAJ EKF'E NEDEN NEREDEYSE HİÇ MAL OLMUYOR — ve bu neden bir
> rahatlama DEĞİL.** Kalkışta tekerlek fazla sayar; duruşta, tekerlek sıfıra
> komut edilirken gövde hâlâ hareket ettiği için **aynı mekanizma ters yönde**
> çalışır ve az sayar. Ölçüldü (aynı sürüş, tek fark ölçüm penceresi):
> seyirde biten pencerede **+136.7 mm**, duruşu da içeren pencerede
> **+12.6 mm** — frenleme **%91'ini geri veriyor**. Başlayıp duran her
> manevrada büyük ölçüde götürür, bu yüzden 8 m karede EKF hatası 0.083 → 0.095
> m'ye çıkmakla kalıyor ve hâlâ **jiro bias'ı baskın** (yaw hatası 3.9° ≈
> 0.1 dps × 35 sn), patinaj değil.
> **Götürmeyen tek yönlü patinaj:** boşta dönen tekerlek, yokuşta patinaj,
> ya da engele dayanmış robot. Sonuncusu ölçüldü: 6 sn'de `/odom` **+2.97 m**
> hayali yol saydı. Yığında bunu görebilen hiçbir şey yok (A3c tuzak 3).
>
> ✅ **KAPANDI (2026-10-15) — eski "AÇIK SORU":** aynı kare bazen 0.08 m,
> bazen 0.487 / 1.368 / 1.522 m veriyordu (tekerlek 0.080 m, RTF 1.00, hızlar
> nominal). En güçlü aday **gz-sim 8.11.0** (upstream #3834): ~628 rad/s'lik
> tek örnekli jiroskop sıçraması → rastgele yön adımı (kanıtlanmadı, o
> koşularda kayıt yok; yeterlilik bir vekille gösterildi). Ayrıntı ve ölçümler
> "ŞU AN NEREDEYIZ" altında, A3e bölümünde. Bu tablodaki sayılar o eski
> ortamdan (gz 8.11.0, `ax` açık); güncelleri orada.

## Yol boyunca yapılan ÖNEMLİ düzeltmeler (tekrarlanmasın)
1. ⚠️ **Flash sırasında batarya BAĞLI olmalı.** (Önce "bağlama" denmişti, YANLIŞ.)
   Kart self-latch ile besleniyor, MCU gücünü 36V'tan alıyor. **ST-Link'in
   3.3V'undan kartı besleme — anakart öldürür.** Motor riski bataryayı sökerek
   değil, **tekerlekleri havada tutarak** yönetilir.
2. ⚠️ **E-stop polaritesi fail-safe yapıldı.** NC kontak → GND, INPUT_PULLUP.
   Kapalı(çalışıyor)=LOW, **açık (basılı VEYA kablo kopuk)=HIGH=DUR**.
   Önceki hali kablo kopunca "güvenli" sanıyordu.

## Repo durumu
```
docs/bringup-checklist.md   STM32 kartı flash prosedürü (multimetre doğrulama noktalarıyla)
docs/wiring-map.md          Kaba bağlantı haritası (güç + Pi + ESP32 + MCU + sensörler)
docs/devcontainer.md        Dev ortamı + USB/flashing (ST-Link container'dan, ESP32 container ya da Pi'dan)
docs/deployment.md          Pi deployment planı (8 adım)
docs/handoff.md             bu dosya
docs/missions.md            görev katmanı: saha dosyası, görev tipleri, aşamalar (TEK kaynak)
firmware/esp32_bridge/      platformio.ini + src/main.cpp  (pio run ile derlenir)
ros2/src/hoverboard_bridge/ ESP32 seri köprü düğümü (Python) + protokol + ESP32 beyni
ros2/src/mpu6050_driver/    IMU sürücüsü (Jazzy'de yok, kendimiz yazdık) + sahte I2C
ros2/src/robot_sim/         iki dünya (kinematik + Gazebo fiziği) + ground truth + sahte IMU/mag/GPS + engel haritası + yığın testleri
ros2/src/robot_sim/gazebo/  empty.sdf (dünya + fizik), hoverbot.sdf (model), bridge.yaml (ROS-GZ eşlemesi)
ros2/src/qmc5883l_driver/   manyetometre sürücüsü + sahte I2C (mutlak yönün tek kaynağı)
ros2/src/ina228_driver/     INA228 register seviyesi akım sürücüsü + sahte I2C
ros2/src/robot_missions/    saha dosyası (site.geojson) okuyucu + site_map_server → /obstacle_map
ros2/src/battery_manager/   SoC tahmini + yetkili /battery yayıncısı + SP5 battery_supervisor (eve dön / dock / şarj)
ros2/src/robot_bringup/     launch + ekf.yaml + urdf
.devcontainer/              Dockerfile + devcontainer.json
scripts/deploy.sh           push → Pi'da pull + colcon build
scripts/ci.sh               CI'ın koştuğu her şey (unit / firmware / stack / nav2 / gazebo)
.github/workflows/ci.yml    sadece ci.sh'ı çağırır; ROS işleri devcontainer imajının içinde
```
ESP32 köprüsü (`src/main.cpp`) hazır: watchdog (Pi 200ms susarsa dur), fail-safe
E-stop latch, **çarpma refleksi**, hoverboard 0xABCD protokolü, Pi'a feedback
(ölçülen hız/voltaj/temp/güvenlik durumu).

### Çarpma refleksi (GPIO26) — yönlü veto
**Latch YOK.** Çarpma varken **ileri veto** edilir; **geri ve dönüş serbest**
kalır, kontak bırakılınca (100 ms kararlı) kendi kendine açılır. Gerekçe: latch'li
bir çarpma sensörü robotu dokunduğu şeye yaslanmış halde kilitler ve kurtulmak
için Pi'la el sıkışma gerektirir; veto ise Nav2'nin hiçbir şey yapmadan geri
çekilmesine izin verir ve çarpmayı asla kötüleştiremez.
- Kablolama **NC** (E-stop'la aynı fail-safe): kopuk kablo = ileri reddedilir.
- Debounce **asimetrik**: tehlikeye anında geçer (debounce yok), güvenliye
  100 ms kararlı-temiz sonrası döner. Kontak zıplaması vetoyu çarpmanın
  ortasında söndüremesin diye.
- ROS: `/bumper` (std_msgs/Bool) + `/diagnostics` (WARN, ERROR değil — robot
  bozuk değil, bir şeye dokunuyor ve kendi gücüyle çıkabilir).
- ⚠️ `BUMP_BLOCKS_POSITIVE_SPEED` sabiti tezgahta doğrulanmalı — ters çıkarsa
  veto robotu çarptığı şeye bindirir. Detay: `docs/wiring-map.md` 3c.

**Ultrasonik refleksi YOK ve olmayacak** — 2026-10-08'de tasarımdan çıkarıldı
(karar 8). ESP32'nin refleks katmanı E-stop + çarpmadan ibaret.

### Batarya izleme (SP1)
`ina228_driver` ve `battery_manager` yazılımı donanımsız tamamlandı. INA228,
köprünün ham `/battery_raw` voltajını ve Pi I2C akımını birleştirerek tek yetkili
`/battery` mesajını yayınlar; INA228 yoksa düğüm voltaj-yalnız moda düşer
(`current` ve `percentage` = NaN, diagnostics WARN). SoC açılışta dinlenim
voltajından başlar, akımı coulomb sayar ve tam şarj kuyruğunda %100'e sıfırlanır.

INA228 kartı **elde** (2026-10-08) ve üzerinde `R002` = 2 mΩ şönt var; harici
şönt alınmıyor, config `shunt_ohms: 0.002`. Henüz takılmadı. `shunt_ohms`,
`invert_current` ve `capacity_ah` gerçek paket üzerinde kalibre edilmelidir; şöntün BMS içindeki
ortak eksi hattı multimetreyle doğrulanmadan bağlanmamalıdır. SP1, motor komut
yoluna ve ESP32 seri protokolüne dokunmaz.

### ROS 2 workspace (kuruldu, donanımsız doğrulandı)
**Mimari kararı:** kinematiği+odometriyi **kendi Python düğümümüz** yapıyor,
ros2_control/diff_drive_controller **kullanılmadı**. Gerekçe: en hızlı yoldan
sürülebilir robot (yol haritası adım 4) + protokol hata ayıklaması tek dosyada.
`protocol.py` bilinçli olarak rclpy'den bağımsız — 4WD/2. kart gündeme gelirse
ros2_control `SystemInterface`'i onun üstüne sarılır, düğüm teleop aracı olarak kalır.

| Dosya | İş |
|---|---|
| `hoverboard_bridge/protocol.py` | `PiCommand` (10 B) / `EspFeedback` (16 B) pack/unpack + checksum + resync eden çerçeve ayrıştırıcı. `main.cpp` ile **byte-byte aynı olduğu doğrulandı** (struct'lar firmware'den söküldü, gcc referans byte'larıyla karşılaştırıldı). ⚠️ uint8 bayraklar checksum'da **ikişerli** 16-bit kelimeye katlanıyor → yeni bayrak eklerken yanına pad gerekir. |
| `hoverboard_bridge/bridge_node.py` | `/cmd_vel` → ters kinematik → seri; `EspFeedback` → `/odom`, `/joint_states`, `/battery`, `/diagnostics`. `~/clear_estop` servisi (std_srvs/Trigger). |
| `hoverboard_bridge/command_limits.py` | ROS'suz: NaN → dur, SI tavanları (v/ω birlikte ölçeklenir), teker başına ham sınır. Her girdide toplam (taşma, ≤0/NaN sınır → dur). |
| `hoverboard_bridge/nav_cmd_gate.py` | `/cmd_vel_nav` → `/cmd_vel_nav_gated` (→ twist_mux → `/cmd_vel`), yalnızca `ekf_local` sağlıklıyken; karar `estimate_problem()` ROS'suz. |
| `hoverboard_bridge/esp32_sim.py` | **ESP32'nin beyni**, tekerleksiz: protokol + watchdog + E-stop + çarpma vetosu + mixer. Arka uç takılabilir (`Backend` protokolü). ROS'suz. |
| `hoverboard_bridge/fake_esp32.py` | ince CLI: `esp32_sim` + `LagBackend`. Dünyası/pozu yok — "çerçeveler ve güvenlik doğru mu" sorusunu cevaplar. `ros2 run hoverboard_bridge fake_esp32` |
| `robot_sim/world.py` | ROS'suz kinematik dünya: tekerlek komutu → ölçülen rpm + **ground truth poz**. Arc entegrasyonu (Euler değil). Fizik YOK. |
| `robot_sim/sim_node.py` | dünyayı koşturur; `/ground_truth` (frame **`sim_world`**), sahte `/imu/data_raw`, `/imu/mag`, `/gps/fix`, latch'li `/obstacle_map` (frame **`map`** — karar 12) ve `/collision_truth` yayınlar. GPS hatası Ornstein-Uhlenbeck (beyaz değil — beyaz gürültü EKF'te fazla güzel ortalanırdı). `ros2 run robot_sim sim_node` |
| `robot_sim/obstacle_map.py` | `GridSpec` + `build_obstacle_grid` + `parse_obstacle_params`. Grid geometrisinin **tek kaynağı**. Harita **çıplak** engeli işaretler; robot yarıçapını costmap inflation ekler, iki kez şişirilmez. |
| `mpu6050_driver/mpu6050.py` | register seviyesi MPU6050 (ROS'suz, I2C bus enjekte edilir) |
| `mpu6050_driver/imu_node.py` | **`/imu/data_raw`** + `/imu/temperature` + `/diagnostics`; açılışta gyro bias kalibrasyonu. ⚠️ `data_raw`, `data` değil: ROS geleneğinde `/imu/data` orientation taşır, bu düğüm taşımıyor (`orientation_covariance[0] = -1`). |
| `mpu6050_driver/fake_bus.py` | **sahte I2C chip** — register seviyesinde, config register'larını geri çözüp ölçekliyor |
| `qmc5883l_driver/qmc5883l.py` | register seviyesi QMC5883L. ⚠️ **little-endian** — aynı bus'taki MPU6050 big-endian. Karıştırmak hata vermez, sadece yönü döndürür; testle çivili. |
| `qmc5883l_driver/mag_node.py` | `/imu/mag`; hard/soft iron uygular, OVL örneklerini düşürür, kalibrasyonsuzken bağırır. **Yön HESAPLAMAZ** — çıplak pusula okuması sadece robot düzken yöndür; eğim telafisi madgwick'in işi. |
| `qmc5883l_driver/fake_bus.py` | sahte I2C chip; hard iron + 12-bit kuantizasyon modeller. Dünya alanını **hesaplamaz**, `earth_field`'dan alır. |
| `qmc5883l_driver/earth_field.py` | Simüle dünya alanının **tek tanımı** (`field_in_body_frame`). A6'nın kalan borcu buydu; `sim_node` ve `fake_bus` ikisi de kendi kopyasını taşıyordu. Sürücü paketinde duruyor çünkü sürücü sim'siz de deploy edilebilmeli. |
| `robot_bringup/config/ekf.yaml` | çift-EKF + navsat_transform, gerekçeleri yorumda |
| `robot_bringup/config/nav2.yaml` | RPP + rotation shim + NavFn; **static_layer** `/obstacle_map`'i okur. Başlıkta survey edilmiş / edilmemiş engel ayrımı. |
| `robot_bringup/config/hoverboard_bridge.yaml` | düğüm parametreleri, **CALIBRATE** işaretleriyle |
| `robot_bringup/urdf/robot.urdf.xacro` | 2 tahrik + 2 caster + sensör frame'leri (direkte mag/GPS) |
| `robot_bringup/launch/` | `robot` (üst), `teleop`, `localization`, `sensors`, `description` |

**Doğrulanan (sahte ESP32 + sahte I2C'ye karşı, gerçek donanım YOK):**
protokol byte uyumu · `/cmd_vel` 0.4 m/s → ölçülen 0.389 · E-stop latch'liyken
tekerlek dönmüyor · `clear_estop` sonrası dönüyor · `/cmd_vel` kesilince
`cmd_timeout` sıfırlıyor · SIGINT/SIGTERM'de temiz çıkış (systemd için) ·
IMU 100 Hz, gyro bias kalibrasyonu sahte chip'in bias'ını tam buluyor ·
URDF parse + tüm launch'lar yükleniyor ·
**çarpma vetosu yönlü olduğu kanıtlandı** (çarpma varken ileri 0.000, geri -0.389;
bırakınca el sıkışmasız ileri döner) · **E-stop regresyonu:** E-stop hâlâ *her iki*
yönü kesiyor (veto tek kapı hâline gelmemiş) ·
**EKF füzyonu karşıt testle kanıtlandı:**
IMU açıkken EKF yaw = gyro (0.0004), kapalıyken = tekerlek (0.4838); vx her iki
durumda tekerlekten geliyor.

> ⚠️ **EKF yaw'da gyro'yu tekerleğe göre ~500× ağırlıklandırıyor** (gyro varyansı
> 1e-4 vs tekerlek vyaw 0.05). Bu **kasıtlı ve doğru**: patinajda tekerlekten
> türetilen yaw çöptür. Ama `gyro_variance_floor` sahada titreşimle birlikte
> fazla iyimser kalabilir — EKF çıktısı zıplarsa önce onu yükselt.

**Launch varsayılanları kasten "en az donanım":** sadece bridge + URDF.
Sensörler ve lokalizasyon opt-in.
Donanımsız tam yığın:
`ros2 run hoverboard_bridge fake_esp32` + `ros2 launch robot_bringup robot.launch.py
esp32_port:=/tmp/fake_esp32 use_localization:=true use_imu:=true fake_imu:=true`

⚠️ **Tüm bunlar simülasyon.** Gerçek kartta/chip'te hiçbiri denenmedi;
`cmd_per_rpm`, `steer_sign`, `invert_left/right`, `wheel_separation`,
`battery_scale` **kalibre edilmemiş tahminler** (TXTY kartı belgesiz — tahmin
yürütülemez). Sahte I2C chip gerçek MPU6050'nin **sıcaklık kayması, clipping,
eksenler arası duyarlılık, I2C glitch'leri ve motor titreşimini** modellemiyor —
yani matematik doğru, sensörün iyi olduğu kanıtlanmadı.

**IMU eksen yönü kararı:** sürücü ham veriyi chip'in kendi ekseninde `imu_link`
olarak yayınlıyor; montaj yönü **URDF'teki `imu_joint` rpy'ında** tarif edilecek
(robot_localization tf ile base_link'e döndürüyor). Eksenleri sürücüde de
"düzeltme" — dönüşüm iki kez uygulanır.

## Deployment kararları
- Pi **sıfır** → **Ubuntu Server 24.04 64-bit** yüklenecek.
- ROS 2 **Jazzy native** (apt), container değil.
- Dev döngüsü: **Pi'da git pull + colcon build** (`scripts/deploy.sh`).
- Dev makine ↔ Pi **aynı DDS ağı** (`ROS_DOMAIN_ID=42`).
  Dev makine **native Ubuntu** (2026-10-16'dan beri, WSL2 değil):
  `--network=host` doğrudan LAN'da, eski WSL2 mirrored-networking adımı gereksiz.
- ⚠️ udev ile sabit isim: `/dev/esp32`, `/dev/gps` (ikisi de USB-serial,
  numaraları kayar). Aynı çip kullanırlarsa VID:PID çakışır → farklı çip al.

## Yol haritası — İKİ İZ

> Eski harita tek sıralı listeydi ve yazılımı donanım sırasına zincirliyordu.
> Gerçek şu: simülasyon varsa yazılım, donanım gelmeden adım 6'ya kadar
> ilerleyebilir. İki ize ayrıldı. **İz B'nin sırası atlanmaz; İz A paralel gider.**

### İz A — Yazılım (donanımsız, şimdi yapılabilir)
- ✅ **A1. Kinematik dünya + entegrasyon testleri repoda** — **BİTTİ**
  - `esp32_sim.py` (beyin) / arka uç ayrımı yapıldı; `fake_esp32` ince CLI oldu
  - `robot_sim` paketi: `world.py` (ground truth) + `sim_node.py` (sahte IMU/GPS)
  - Entegrasyon testleri repoda: E-stop, çarpma vetosu, watchdog, EKF vs ground truth
  - **Ölçülen:** ~8 m karede EKF hatası **0.08 m (%1)**, 35 sn'de yaw **4.3°**
- ✅ **A2. Nav2 config** — **BİTTİ, GPS waypoint takibi uçtan uca doğrulandı**
  - `config/nav2.yaml` + `launch/nav2.launch.py`: RPP + rotation shim, NavFn,
    rolling costmap. Testte doğrulandı: hedef verilince robot **gerçekten gidiyor**
    (ground truth ile ölçüldü, `test_nav2.py`).
  - **GPS waypoint ölçüldü:** L rotası (6 m doğu + 4 m kuzey) → `status 4
    SUCCEEDED, missed=0, gerçek hata 0.73 m`. Uzun süre "bloke" görünüyordu;
    sebep Nav2 değil, **simülatörün aynalı manyetometresiydi** (A6).
  - ⚠️ ~~**Costmap'ler boş** → Nav2 bir yol takipçisi, engelden kaçınıcı
    değil~~ — **A3c'de değişti.** Costmap'ler artık bir **a priori survey
    haritası** taşıyor ve Nav2 ondaki engelleri gerçekten dolanıyor (ölçüldü:
    2.00 m sapma). Ama menzil sensörü hâlâ yok, yani **survey edilmemiş** engel
    görünmez: haritaya girilmemiş ağaca hâlâ güvenle sürer. Ayrım kritik.
- ✅ **A3. Gazebo arka ucu — BİTTİ, fizik uçtan uca ölçüldü (2026-09-08).**
  Aynı `fake_esp32`'nin arkasına takılıyor (mimari kararı aşağıda): fizik,
  patinaj ve engel dünyası. Detaylar aşağıdaki A3 dilimlerinde (a–e).
- ✅ **A4. Manyetometre sürücüsü** — **yazıldı** (`qmc5883l_driver` + madgwick),
  yaw sorunu çözüldü. Chip hâlâ alınmadı; sahte I2C'ye karşı doğrulandı.
- ✅ **A6. Aynalı manyetometre hatası** — sim'deki tek eksi işareti; A2'yi ve
  A4'ün "kanıtını" sahte kılmıştı. Düzeltildi + tam-tur regresyon testi eklendi.
- ✅ **SP3–SP5. İşaretçi → docking → eve dönüş** — **yazıldı, sim'de uçtan uca
  ölçüldü (2026-10-16)**. Detay "ŞU AN NEREDEYIZ" altında. SP6 (istasyon
  donanımı) İz B'de.
- ✅ **SP1. Batarya izleme yazılımı** — INA228 register sürücüsü, sahte I2C,
  coulomb sayan SoC ve sensör yokken voltaj-yalnız `/battery` modu yazıldı;
  launch'ta köprü `/battery_raw`, `battery_monitor` `/battery` yayınlıyor.
- ✅ **A3a. Gazebo arka uç ilk dilim** — `GazeboBackend`, `hoverbot.sdf`,
  `bridge.yaml`, `gazebo.launch.py` ve birim testleri yazıldı.
  ⚠️ Bu dilim **hiç fizik koşturmadan** yazılmıştı ve içindeki her şey
  sessizce yanlıştı (aşağıdaki A3 tuzakları). Ders: "kod yazıldı" ile "çalışıyor"
  arasındaki farkı sadece kabul testi kapatır.
- ✅ **A3b. Slip modeli (kinematik)** — `KinematicWorld` `slip_factor` ile
  tekerlek hız kaybını modelleyebiliyor; varsayılan `0.0`.
  ⚠️ Bu **elle verilen bir sayı**, fizikten çıkmıyor: ne kadar patinaj olacağını
  sen söylüyorsun. Gazebo backend'inde `slip_factor` **reddediliyor** — orada
  patinaj sürtünme, kütle ve yük transferinden çıkar ve tek düğme
  `hoverbot.sdf`'teki tekerlek `mu`'su.
- ✅ ~~Gazebo `gz-sim-diff-drive-system` plugin'i container'da kurulu değil~~ —
  **YANLIŞ, düzeltildi (2026-09-08):** plugin
  `/opt/ros/jazzy/opt/gz_sim_vendor/lib/gz-sim-8/plugins/` altında **kurulu**,
  `gz sim` 8.11.0 headless koşuyor.
- ✅ **A3d. Fizik kabul testi — BİTTİ (2026-09-08).** `/cmd_vel` → köprü → pty →
  `Esp32Sim` → Gazebo → `/odom`, ground truth'a karşı ölçüldü. Model geometrisi
  baştan yazıldı (tekerlekler gerçekten yere değiyor), ground truth ayrı bir
  `OdometryPublisher`'dan geliyor, `/clock` + `use_sim_time` zinciri kuruldu,
  engeller Gazebo'ya spawn ediliyor. **`test_gazebo_physics.py` (6 kabul testi,
  ~2.5 dk) + `test_gazebo_config.py` (8 statik test, 0.06 sn).**
  Ölçülen sayılar ve bulunan tuzaklar aşağıda ayrı bölümde.
- ✅ **A3e. EKF'in patinaja karşı hatası — BİTTİ, ölçüldü (2026-09-08).**
  `test_gazebo_localization.py` kinematik testin **birebir aynı** karesini fizik
  dünyasında sürüyor (3 taze yığın): EKF **0.095 m / 3.9°**, kinematik dünyada
  **0.083 m / 4.3°** (o günün ortamı; 2026-10-15'te gz 8.15.0 ve `ax` kapalı:
  **0.073–0.079 m / 3.2–3.4°** ve 0.080–0.082 m / 4.3°). Yani patinaj 8 metrede ~1 cm'e mal oluyor ve tahmin
  bilesin diye: **hata hâlâ jiro bias'ından, patinajdan değil.**
  Bu rahatlatıcı sonucun sebebi ayrı bir testle izole edildi
  (`test_slip_from_speeding_up_is_given_back_when_slowing_down`): aynı sürüş,
  tek fark ölçüm penceresi → seyirde biten pencere **+136.7 mm**, duruşu içeren
  pencere **+12.6 mm**. **Frenleme %91'ini geri veriyor.**
  ⚠️ Bu bir "patinaj önemsizmiş" sonucu DEĞİL: götürmeyen tek yönlü patinaj
  (boşta dönen tekerlek, yokuş, sıkışma) kapsam dışı ve yığın onu göremiyor.
  ⚠️ Kendi Gazebo dünyasını alır (modül kapsamlı fixture). Sebep ölçüldü:
  dakikalarca sürülmüş paylaşılan bir yığında aynı kare bir koşuda 18°, sonraki
  koşuda 3.3° yaw hatası verdi — EKF'in biriken yaw sapması sonraki her yer
  değiştirmeyi döndürüyor.
- ✅ **A3c. Obstacle/collision — BİTTİ, uçtan uca ölçüldü (2026-09-08).**
  `KinematicWorld` dairesel engelde duruyor; `obstacle_map.py` engelleri
  OccupancyGrid'e çeviriyor; `nav2.yaml`'ın her iki costmap'inde `static_layer`
  `/obstacle_map`'i okuyor; NavFn duvarı dolanıyor.
  **Ölçülen (ground truth):**
  | senaryo | sapma | en yakın geçiş | hedef hatası |
  |---|---|---|---|
  | survey edilmiş duvar | **2.00 m** | **1.06 m** (temas 0.70) | 0.69 m |
  | engelsiz (karşıt test) | **0.29 m** | — | — |
  Karşıt test şart: sapmanın sebebinin engel olduğunu, kontrolcünün kendi
  salınımı olmadığını ayırt eden tek şey o. Bulunan tuzaklar aşağıda ayrı
  bölümde — biri Nav2'yi engelsiz durumda tamamen öldürüyordu.
  ✅ ~~**Gazebo'da engel YOK**~~ — **A3d'de kapandı:** engeller artık
  `gazebo_obstacles.py` ile aynı ayrıştırılmış listeden hem OccupancyGrid'e hem
  Gazebo geometrisine dönüyor, `sim_node` gazebo backend'inde engeli reddetmiyor.
  Ölçülen: robot elle hesaplanan **2.1500 m**'de duruyor (3.0 − 0.5 − 0.35).
- ✅ **A5. CI — ÇALIŞIYOR (2026-10-14).** İlk koşuda robot_localization
  3.8.3'ün başlatılmamış bellek hatasını yakaladı (EKF 1e148'e ıraksıyordu).
  Detay "ŞU AN NEREDEYIZ" altında.

### İz B — Donanım (sıra atlanmaz)
1. **~~ST-Link al~~ (geldi 2026-10-16) → anakartı flash'la** (STM32, EFeru FOC) — **tüm izin kilidi**, en riskli adım
   — sihirbaz hazır: `./scripts/b1_flash.sh` (2026-11-12; önce `--prova`)
2. **ESP32 tezgah testi** — protokol + çarpma refleksi gerçek kartla
3. **Şasi** — en sıkıcı, en uzun
4. **KALİBRASYON** — `cmd_per_rpm`, `steer_sign`, `invert_left/right`,
  `wheel_separation`, `battery_scale`, `BUMP_BLOCKS_POSITIVE_SPEED`,
  `shunt_ohms`, `invert_current`, `capacity_ah`; INA228 şönt yerleşimi de
  multimetreyle doğrulanacak. Docking için: kamera iç parametreleri
  (`camera_calibration`), `marker_size`, `external_detection_translation_x`
  (işaretçi ↔ dock'lu base_link), `docking_threshold`, `charging_threshold`,
  batarya eşikleri (`return_soc`/`critical_soc`, voltaj yedeği)
5. **Gerçek teleop** — burada sürülebilir robot olur
6. **Gerçek sensörler** — IMU montajı + `imu_joint` rpy ölçümü, GPS, mag,
   kamera + işaretçi (`use_camera:=true` → `/detected_dock_pose`; güneşte dene)
7. **Sahada Nav2 + engelden kaçınma**

### İzlerin birleştiği yer: B4
Sim'in parametreleri şu an **tahmin**. B4'te ölçülen sabitler sim'e girince
sim'in tahminleri anlamlı olur. Sim'i şimdi kurmak = kalibrasyon günü hazır olmak.

### ⚠️ Simülasyonun kanıtlamadığı şeyler (fazla güvenme)
Bu projenin kullanıcı profili notu şunu diyor: *"Yazılım tarafı risksiz; riskler
fizik/elektrik/RF tarafında."* **Simülasyon bu risklerin hiçbirini azaltmaz.**
Belgesiz TXTY kartının kaprisleri, GPS multipath, hub motorlarının
manyetometreyi bozması, UART gürültüsü — hiçbiri sim'de yok.

⚠️ **Patinaj artık Gazebo backend'inde VAR, ama sayı hâlâ tahmin.** A3d
patinajın *mekanizmasını* getirdi (sürtünme limiti, yük transferi) ve bunu
yazılımın patinaja nasıl davrandığını sınayacak kadar gerçek kıldı. Ne kadar
patinaj olacağını belirleyen `hoverbot.sdf`'teki `mu = 0.5` ise `robot_radius`
gibi **belgelenmiş bir tahmin** — çim/toprak üstünde kauçuk. Gerçek sayı B4'ten
gelir. Yani: "yığın patinajla başa çıkıyor" denebilir, "bahçede %3 odometri
hatası olur" denemez. Sim zaten düşük
riskli olan yazılımı sağlamlaştırır ve kalibrasyon gününü hızlandırır.
**İz A ne kadar ilerlerse ilerlesin, B1 projenin darboğazı olarak kalır.**

⚠️ **Dahası: sim'in KENDİSİ hata kaynağı.** A6 bunu pahalıya öğretti — simülatör
dünyanın manyetik alanını aynalıyordu ve tüm testler yeşilken A2'yi haftalarca
"bozuk" gösterdi. Sim bir yalan söylediğinde, ölçtüğün her şey o yalanı ölçer.
Korunma yolları (A6'dan çıkanlar):
- **Fikstürü kendi matematiğiyle test etme.** Testin yardımcısı fikstürün
  hatasını tersine çeviriyorsa, ikisinin birbiriyle uyuştuğunu kanıtlarsın.
  Elle türetilmiş sayılara çivile (`test_field_matches_hand_computed_physics`).
- **Tek bir çalışma noktasında test etme.** Ayna, 90° montaj ofseti ve yanlış
  declination — üçü de tek bir yönde kusursuz görünür. **Süpür** (tam tur).
- **Elle koşulan ölçüm kanıt değildir.** A4'ün tablosu elle alınmıştı ve yanlıştı.
  Ölçebiliyorsan teste çevir; çeviremiyorsan kanıtlamış sayma.

### Sim mimarisi kararı: tek sahte ESP32, iki arka uç
```
        /cmd_vel
            ↓
   hoverboard_bridge     ← GERÇEK kod, her iki dünyada da devrede
            ↓ pty / 0xABCD çerçeveleri
      fake_esp32 (protokol + watchdog + E-stop + çarpma vetosu)
         ╱        ╲
  --backend=kinematic   --backend=gazebo
   (hızlı, CI, ground    (kütle, sürtünme,
    truth, patinaj YOK)   PATİNAJ, engel)
```
**A3d'den sonra ikisi de gerçek.** Gazebo tarafında topic ayrımı kritik:
```
  DiffDrive       → /model/hoverbot/wheel_odometry   TEKERLEK ne dedi (hall muadili)
  OdometryPublisher → /model/hoverbot/ground_truth   robot NEREDE (cevap anahtarı)
  contact sensor  → .../chassis_contact/contact      gövde bir şeye DEĞDİ mi
```
İlk ikisi **ayrı eklentiler olmak zorunda**; aradaki fark patinajın ta kendisi.
Tek kaynağa düşerlerse `/ground_truth` ile `/odom` tanım gereği uyuşur.
**Gerekçe:** Gazebo'nun kendi diff_drive eklentisini kullansaydık `hoverboard_bridge`,
seri protokol, watchdog ve çarpma vetosu simülasyonda **hiç çalışmazdı** — yani
robotta koşacak kodun bir kısmı hiç sınanmazdı. Bu kurguda protokol tek yerde
kalır ve gerçek yığın her iki dünyada da devrededir.

> **İstisna — IMU sürücüsü sim'de baypas edilir.** `sim_node` `/imu/data`'yı
> doğrudan ground truth'tan üretir; `mpu6050_driver` devreye girmez. Sebebi:
> o sürücünün değeri register seviyesinde ve zaten `fake_bus` ile birim test
> edilmiş — sim'de tekrar sınamak bir şey eklemez. Bilinçli bir boşluk.
>
> ⚠️ **Bunun bir bedeli var, A1'de bizzat ısırdı:** sürücüyü baypas edince
> `sim_node` çipin **ham çıktısını** değil, sürücünün **yayınladığı** şeyi
> modellemek zorunda. İlk halinde çipin ham 2.4 dps gyro bias'ını yayınlıyordu
> ve onu kimse çıkarmıyordu (gerçekte sürücü kalibre ediyor) → EKF 35 saniyede
> **100° saptı**. Doğrusu: `imu_gyro_residual_bias_dps` = kalibrasyon **sonrası
> artık** bias (varsayılan 0.1 dps).

### A1'in ölçtüğü sayılar (kinematik dünya, fizik YOK)
| Ölçüm | Değer |
|---|---|
| ~8 m karede EKF poz hatası | **0.083 m** (yolun %1'i) |
| 35 sn'de yaw hatası | **4.3°** |
| Yaw hatasının kaynağı | 0.1 dps artık gyro bias × 35 sn ≈ 3.5° — **neredeyse tamamı** |

> **Bu sayıları fazla okuma.** Patinaj yok, kütle yok, devrilme yok. "Matematik
> doğru bağlanmış" der; "robot bahçede iyi lokalize olur" DEMEZ. Patinaj gerçek
> odometri hatasının en büyük tek kaynağı ve bu dünyada hiç yok.
>
> **Ama bir şeyi net gösteriyor:** yaw sapmasının tamamı gyro artık bias'ının
> integralinden geliyor. 6-eksen IMU'da mutlak heading'i hiçbir şey gözlemlemiyor,
> yani bias ne kadar küçük olursa olsun **sonsuza kadar birikiyor**. Karar 4'ün
> "manyetometre en yüksek getirili harcama" demesinin sebebi artık bir sayı.
> `test_yaw_drifts_without_a_magnetometer` bunu kalıcı olarak belgeliyor.

## ŞU AN NEREDEYIZ / SIRADAKİ İŞ
*(son güncelleme: 2026-12-05 — istasyon ağı robot tarafı (#64); orchadOS robot kaydı konuları (`orchados_topics`); 2026-12-02 — filo ajanı (orchadOS robot köprüsü); 2026-11-20 — Bluetooth kumanda; 2026-11-12 — B1 flash sihirbazı + checklist düzeltmeleri; 2026-10-26 — kit soketi K1/K2 + #47/#48; 2026-10-18 — 5. aşama tasarımı + 5a web teleop; 2026-10-16 — görev katmanı 1. aşama; twist_mux (PR #5) ve
SP3–SP5; altındaki "A5'ten önceki durum" sayıları 2026-09-08'den)*

### 🆕 İstasyon ağı — robot tarafı (2026-12-05): `docs/missions.md` "İstasyon ağı"
orchadOS istasyon ağı tasarımının paketi C (dal `feat/station-network`, PR
#64). Sitenin `dock` üyesi (orchadOS `order.dock`): supervisor o istasyona,
onaylı yolunu sıkı izleyerek döner ve aynı yoldan ters çıkar; son orchadOS
istasyonu `~/.robot/last_dock.json`'da hatırlanır. Yeni görev `transit`
(rota `follow_path` ile `map`'te, yanal sapma > `max_offset_m` → `off_route`,
`transit_far`, sonda yanaşma). Ajan: `state.dock`, `state.transit`,
`unsupported_mission`; ⚠️ bulunan hata: orchadOS'un `params.work_width_m`'si
her siparişi `start_refused` yaptırıyordu (düzeltildi). Büyük sitede survey
haritası robotu izleyen bir pencere. Simülatörde `extra_dock_poses`, kabul
testi `test_station_network.py` (`dock` aşaması). CI'da `dock` dahil bütün
aşamalar geçti. **Açık:** gerçek NEO-6M ile yol
sapması ölçülmedi; robotta ilaçlama (dolum gidişi) yok.

### 🆕 orchadOS robot kaydı konuları (2026-12-05): `docs/kit-soketi.md` "Robot kaydı"
orchadOS'un kiti robotun üstündeyken robotun konularını kendi
`ros2 bag record`'una ekliyor ve zemin fiziği çıkarıyor (sözleşme orchadOS
`docs/arayuzler.md` "Robot kaydı", dal `claude/simulasyon-sahneleri`).
`robot_kit` paketine **salt dinleyen** `orchados_topics` düğümü eklendi
(`robot.launch.py`, `use_orchados_topics:=true` varsayılan; robotta ve
simülatörde): `/joint_states` → `/maraba/wheel_state` (`wheel_left/right`,
rad/sn, ileri ikisi artı, `effort` boş), `/battery` → `/battery_state`
(boşalırken eksi), olaylar → `/maraba/events` (`jam`, `estop`, `stop` =
çarpma, `link_lost/restored` = Pi↔ESP32). `/cmd_vel` ve `/imu/data_raw` zaten
sözleşmeye uyuyor, kopyalanmadı. Komut yoluna dokunmaz.
- ⚠️ Donanımda açık: hall ölçeği ve `invert_*`, INA228 işareti, MPU6050
  montajı (`imu_joint` rpy sıfır kalmalı, yoksa IMU gövde çerçevesinde değil).
- ⚠️ DDS: `robot.service` etkileşimsiz kabukta başladığı için `.bashrc`'deki
  `ROS_DOMAIN_ID=42` servise büyük ihtimalle ulaşmıyor; kit kaydı için
  `~/robot.env`'e yazılmalı (Pi'da doğrulanmadı, değiştirilmedi). Kitin
  tarafı `LOCALHOST`'tan `SUBNET`/`ROS_STATIC_PEERS`'a alınmalı (orchadOS
  `services/kit-recorder/README.md` "Robot kaydı").

### 🆕 Filo ajanı — orchadOS robot köprüsü (2026-12-02): `docs/missions.md` "Filo ajanı"
orchadOS'un operasyonu "Robota gönder" deyince sipariş (saha dosyası +
`coverage` görevi) robota gelir; `robot_fleet_agent` paketindeki `fleet_agent`
düğümü onu `mission_runner`'da çalıştırır, durumu, izi ve sonucu geri gönderir.
Protokol `orchados.robot/1` orchadOS'ta (`docs/arayuzler.md` "Robot görev
protokolü"); vektörlerin kopyası `ros2/src/robot_fleet_agent/protocol/v1/`
(tek taraflı değiştirilmez). Açmak: `use_fleet_agent:=true` + `~/robot.env`
(`deployment.md` Adım 11). orchadOS tarafı: tasarım
`docs/superpowers/specs/2026-12-02-robot-koprusu-design.md`. Dal
`feat/fleet-agent`, **yalnız simülasyonda**; gerçek robotta ve RTK ile hiç
koşmadı.
- **Kararlar:**
  - Kararlar ROS'suz `agent_policy.py`'de (runner_policy düzeni); düğüm
    yalnız yapıştırıcı. Ağ çağrıları ayrı iş parçacığında (`fleet-link`,
    `link.py`), robot yan etkileri sırayla ayrı iş parçacığında
    (`fleet-calls`); yürütücüde ağ ya da servis beklenmez.
  - Kalıcı yol Supabase RPC'leri (`robot_*`), canlı kanal (Realtime,
    `robot:<robot_id>`) en iyi gayret: komutlar canlı kanaldan hemen, yoksa
    bir sonraki sorguda (`poll_s` 15) gelir. Kanal yeniden katılınca hemen
    sorgu (kaçan yayınlar).
  - Saha dosyası sipariş süresince ajanındır: yedek
    `~/.robot/fleet/site.before.geojson`, sipariş kapanınca geri konur ve
    yeniden yüklenir. Bütün durum `state_dir` (`~/.robot/fleet`):
    `agent.json`, `outbox/`, yedek. (orchadOS tasarımı `fleet_outbox`
    diyordu; uygulamada `~/.robot/fleet/outbox`.)
  - Yazmadan önce diske (Persist → InstallSite/StartMission/CallRunner);
    kurulum ortasında yeniden açılırsa sipariş geri alınır ve
    `agent_restarted` ile reddedilir, StartMission'dan sonra runner karar
    verir.
  - Yerel denetim kalır (Pi'ın sayfası, kumanda): yerel duraklat/sürdür yalnız
    durum olarak gider; yerel iptal `order_result` `aborted`, `message`
    `local_abort` (orchadOS bunu `robot_mission.reason`'a yazar).
  - `seq` saatten (`max(son + 1, şimdi ms)`); ajan saat eşitlenmeden başlamaz.
  - İz: `/gps/filtered`'dan saniyede bir nokta, 60 noktada ya da 60 sn'de bir
    parça; `fix` hep `gps` (`navsat_transform` fix türünü taşımıyor).
- **Tuzaklar (hepsi kodda ⚠️ ile işaretli):**
  - ⚠️ **Ajan asla kendiliğinden sürdürmez.** Yeniden açılışta runner görevi
    `PAUSED` getirir; ajan `paused` bildirir, operatörün `resume`'unu bekler.
    Robot ulaşılamazken kuyruğa girmiş eski bir `resume` o operatör değil
    (`robot_fetch_order` bekleyen her komutu yaşına bakmadan verir): sipariş
    geri yüklendiyse ilk sorgu bitene kadar gelen her yeni `resume`
    `agent_restarted` ile reddedilir; `pause`/`abort` uygulanır.
  - Runner yalnız `NORMAL`'da başlatır. Supervisor `DOCKED_IDLE`'dayken ajan
    siparişi alır, önce `battery_supervisor/resume` ile istasyondan çıkarır
    (`undocking` evresi; saha dosyasına `NORMAL`'dan sonra dokunulur; çıkış
    olmazsa `undock_failed`), `CHARGING`'de `charging` ile reddeder
    (2026-12-03; `docked` artık üretilmez). Kendi çıkardığı robotun siparişi
    sonradan reddedilirse `return_home` çağırır.
  - ⚠️ **Cevapsız `start` önce iptal edilir**, sonra `start_refused`: geç
    kabul edilen bir başlatma eski saha geri konduktan sonra izlenmeyen görev
    olurdu.
  - ⚠️ **"Harita hazır" `OK` değil.** `site_map_server` yeni harita çıkana
    kadar eski durumunu yayınlar. Sayılan: kendi yenilememizin cevabından
    sonra damgalı, `published` doğru ilk durum; seviye `WARN` olabilir ama
    yalnız harita çizilmişse (`docks.yaml`'da istasyon var, sahada yok;
    orchadOS sahaları v1'de istasyon taşımaz). "navsat bekleniyor" `WARN`'u
    asla. `site_map_server`'ın kendi yenilemesi atlandıysa kapı kapalı kalır
    (`map_timeout`).
  - Supervisor `RETURNING`/`DOCKING`/`UNDOCKING`'te saha yenilemesini
    reddeder; geri koyma sonrası yenileme uygun fazda ve tick'te tekrar
    denenir (2 sn'den 30 sn'ye), geçene kadar yeni sipariş başlamaz.
  - Başlatmadan önce yayınlanmış bir runner durumu cevaptan sonra gelebilir:
    `IDLE`/`DONE`/`FAILED` siparişi ancak runner onun üstünde çalışırken
    görüldüyse bitirir. Runner `PLANNING`'i başlatmanın içinde, cevaptan önce
    yayınlar: başlatma sürerken görülen çalışma durumu sayılır, runner'ın
    kabul ettiği `abort` da. Son çare: hiç çalışırken görülmeyen sipariş
    runner 10 sn boşken `failed` (`not_started: …`).
  - `order_id`'si o anki sipariş olmayan komut uygulanmaz; önce sunucuya
    sorulur (sipariş henüz alınmamış olabilir), sonra `not_current_order`.
    Yalnız komuttan **sonra başlamış** bir sorgu sayılır: `FetchNow` kuşak
    numarası taşır, bağlantı her sonuçla sorgu başlamadan önce istenen en
    yüksek kuşağı bildirir (sürmekte olan 15 sn'lik sorgu sayılmaz).
  - Yalnız mesajın kendi reddi kesin: `22023`, `P0001`, `P0002` loglanıp
    atılır. Öteki her şey (ağ, 5xx, `42501` robot devre dışı, `PGRST202`/404
    şema yenilenirken, başka 4xx, giriş hataları) geçişi durdurur, outbox'ta
    bekler. (Önceki karar `42501`'i kesin sayıyordu; bir devre dışı bırakma
    bütün birikimi, iz parçaları ve sonuç dahil, siliyordu.)
  - Disk yazılamazsa (Persist başarısız) aynı partideki InstallSite,
    StartMission, CallRunner("resume") yapılmaz, politikaya başarısız diye
    cevaplanır; ⚠️ `abort` ve `pause` her zaman gider (dolu disk robotu
    durdurmayı engellememeli);
    `fleet-calls`'ta beklenmedik bir hata da eşleşen başarısız cevabı verir
    (yenileme kuyruğu ve kapılar takılmasın).
  - Bağlantı geri çekilmesi 1 sn'den 60 sn'ye çıkar ve canlı kanal yeniden
    katılınca sıfırlanmaz: kesintiden sonra ilk RPC 6–16 sn sürdü (canlı
    kanal ~2 sn). Küçük iyileştirme adayı. Canlı kanalın kendi geri çekilmesi
    (1 sn'den 30 sn'ye) yalnız ≥ 30 sn bağlı kalmış bir oturumdan sonra
    sıfırlanır: hemen düşüren bir sunucu her saniye bağlantı ve sorgu almaz.
  - `robot.launch.py` ajanı düşünce 5 sn sonra yeniden başlatır (`respawn`).
  - Test: ROS kaynaklıyken modül düzeyinde `pytest.skip` aynı koşudaki öteki
    dosyaları da atlatıyordu ("collected 0 items / 1 skipped");
    `pytestmark = skipif` kullan. `--deselect` kimlikleri paket köküne göre
    (`test/test_fleet_e2e.py::…`); `scripts/fleet_e2e.sh -k <kelime>` çalışır.
  - Sim: `site_to_sim` geçilmez bölgeyi 0,4 m ızgarada r 0,3 dairelerle
    doldurur, çokgenden 0,3 m taşar; planlayıcının 0,5 m payıyla bölge
    yanındaki sıra uçları simülatörde katı engelin içinde kalır (gerçekte
    geçilmez bölge duvar değil). Taşmayan dolgu (ızgarayı r kadar içeri al)
    bunu kaldırır; değiştirilmedi.
- **Testler:** birim (`unit`, ROS'suz: politika, bağlantı, outbox, protokol
  vektörleri, saha değişimi, taşıma, düğüm kuralları); kendi CI işi `agent`
  aşamasında `test_fleet_agent_stack.py` (sahte merkez `fake_center.py`, canlı
  kanal kapalı; `mission`'a eklenince o iş 45 dk sınırına dayandı); elle
  `fleet` aşaması (`scripts/fleet_e2e.sh`, gerçek yerel orchadOS,
  `test_fleet_e2e.py`, TCP vekiliyle ağ kesintisi, ~5 sa; taşımanın canlı
  testi `test_transport_live.py` de burada: başka aşamada yalnız atlanırdı,
  `stack` ise atlamayı hata sayar). orchadOS
  fikstürü: orada `pnpm db:robot-sim` (`testing.seed_robot_sim`); robot
  `robot@example.com`.
- **Ölçülen (2026-12-02, yerel orchadOS, sessiz GPS, `cut_width` 0,5 m):**
  - Kapsama: `coverage-v1` **%67,76**, gerçek konumdan **%67,84**, fark
    **0,08 puan** (eşik 5 puan).
  - Komut: canlı kanalla `pause`/`resume` **28 ms**; kanal kapalıyken
    `resume` bir sonraki sorguda **11,3 sn**.
  - Yeniden başlatma: `paused` **6,1 sn** sonra; 30 sn kendiliğinden
    sürmedi; operasyonun `resume`'undan sonra `done`.
  - 60 sn ağ kesintisi: robot `RUNNING` kaldı; geri gelince ilk durum
    **6,0 sn**, canlı kanal **1,5 sn**; hiçbir parça kaybolmadı.
  - NEO-6M: **kısmi koşu**, 311 ara noktanın 66'sında kararla durduruldu;
    bildirilen konumlar çimin **9 m'ye kadar** dışında.
  - Sahte merkezle (`test_fleet_agent_stack.py`): sipariş → `done` 206/207 sn,
    `pause` (sorgu 5 sn) 3,9/4,2 sn, yeniden açılışta `paused` 2,2/6,5 sn.
- **Bilinen zayıflıklar / açık işler:**
  - Kapsama ~%68: runner ağaç ve geçilmez bölge kenarlarında takılıp ara
    nokta atlıyor, "3 waypoints in a row failed" ile kendini duraklatıyor.
    Test yalnız bu duraklatmada operatör yerine `resume` gönderiyor: sessiz
    koşuda 10, yeniden başlatma koşusunda 4 kez. Geçilmez bölge kısmı sim
    artefaktı (yukarıda), **ağaç çevresindeki dolanmaların üç kez başarısız
    olması gerçek bir Nav2 zayıflığı gibi duruyor**: ayrı bakılmalı.
  - Bir koşu ~1,5–2 saat (nokta başına 20–30 sn × 311 nokta).
  - Gerçek robotta, gerçek Supabase projesinde ve RTK ile denenmedi; NEO-6M
    izinden kapsama biçilen yeri söylemez.

### 🆕 Bluetooth kumanda (2026-11-20): `docs/superpowers/specs/2026-11-20-bluetooth-kumanda-design.md`
Bahçede envanter taraması elle yapılsın diye VR-PARK BLE kumandayla sürüş
(web teleop'a ek; varsayılan kapalı `use_joystick:=true`). Kod: `robot_missions`
`joystick_gate.py` (ROS'suz kapı) + `joystick_source.py` (evdev + BlueZ pil) +
`joystick_teleop.py` (düğüm); `robot_bringup/config/joystick.yaml`; twist_mux
`joystick` girişi öncelik **110** (web 100'ün üstünde); web başlığında 🎮 rozeti;
`robot_learning` `/cmd_vel_joy` karelerini `joystick` (insan sürüşü) etiketler.
Canlılık kumandanın kendi `REL` akışından (BLE supervision timeout 6 s olduğu
için Linux kopuşuna güvenilmez). Simülatörde: 0,2 m/s'de çubuk susunca ilk sıfır
0,263 s, süzülme 0,072 m. Pi kurulumu `deployment.md` Adım 10, saha listesi
`missions.md` 5a-ek.
- **Açık işler:** (1) `A B C D` + tetik tuş kodları ölçülmedi → `speed_up/down_button`
  boş. (2) Kumanda kapat-açınca / uykudan sonra `@+D` kalıyor mu — ölçülmedi.
  (3) Gerçek durma mesafesi 0,6 m/s'de ölçülmedi (hedef < 0,25 m); Wi-Fi
  birlikteliği menzili de. (4) Aralıklı test:
  `test_disconnect_mid_drive_stops_and_reconnect_needs_rearm` "0,15 s içinde sıfır"
  assert'i 14 koşuda 1 kez düştü (soğuk başlangıç, yeniden üretilemedi; hata
  artık zaman çizelgesi basıyor) — tekrarlarsa araştır. (5) **B1 flash hâlâ
  donanım darboğazı**; kumanda ondan bağımsız, ama gerçek tekerlek testi B1'e bağlı.
- **Kapatılan takip işleri (birleştirme öncesi):** (a) `BatteryPoller`
  kaçan-kick yarışı: zaman aşımında `_wake` artık temizlenmiyor. (b) Periyodik
  pil okuması başarısız olursa NaN yazılmıyor, son okuma korunuyor (BLE
  kopuşunda bilinen-düşük pil "bilinmiyor"a dönmesin; bu, Linux evdev düğümünü
  geç silse bile pil bypass'ını kapatır). (c) Kumanda MAC'i artık repoda değil:
  Pi'da `~/robot.env` → `MARABA_JOYSTICK_MAC`, `robot.service`
  `EnvironmentFile`, `robot.launch.py` `joystick_mac` (Pi'da bir kez
  `install_service.sh`). (d) BlueZ HoG'un kopuşta düğümü silip silmediği
  hâlâ **sahada** gözlenecek (missions.md madde 7–8); artık yalnız `ARMED`
  kalma davranışını etkiliyor, pili değil.

### 🆕 B1 flash sihirbazı (2026-11-12): `./scripts/b1_flash.sh`, `tools/b1_flash/`
B1 donanım darboğazı olduğu için tezgah günü hazırlığı yapıldı (donanıma
dokunulmadı). Tek kaynak hâlâ `docs/bringup-checklist.md`; sihirbaz onu
12 adımda yürütür: güvenlik → araçlar → J4 bağlantısı → chipid + **CPUID**
(0x411FC231 değilse DUR) → RDP unlock (yazılı "SIL" onayı, güç kes-ver,
`mdw 0x08000000` = ffffffff ile doğrulama) → EFeru klonu → `config.h`
denetimi/düzeltmesi → derle → flash → UART tel ölçümü (TX'i **yalnız
dinleyerek** bulur) → tekerlek + **timeout testi** (ölçülür; >1.2 sn = DUR)
→ rapor (`.b1_flash/`, gitignore'da). `--prova [--otomatik]`: sahte ST-Link +
sahte kart + sahte zamanla baştan sona prova. 53 test, CI `unit` aşamasında.
- **Checklist düzeltmeleri (EFeru `main` kaynağı okunarak):** varyant
  `config.h`'den değil **PlatformIO env'inden** (`-e VARIANT_USART`;
  `default_envs` hepsi yorumda → env'siz `pio run` 10 varyantı derler);
  `CTRL_MOD_REQ` varsayılanı **VLT_MODE** (elle SPD_MODE); akım limitleri
  motor başına → 20 A sigorta için **I_MOT_MAX 8 / I_DC_MAX 10** (kural
  I_DC = I_MOT + 2); **J4'te NRST yok** — "Connect Under Reset" gerekirse
  LQFP64 bacak 7'nin izi multimetreyle bulunmalı; "USART3 5V toleranslı"
  notunun kaynağı yok (doğrulanmadı).
- **Kaynaktan doğrulanan güvenlik davranışı:** `SERIAL_TIMEOUT 160` (≈0.8 s)
  dolunca `util.c` OPEN_MODE + komut 0 → tekerlek serbest döner; feedback
  `cmd1/cmd2` 0'a düşer (sihirbaz bunu ölçer).
- ⚠️ **`ENABLE_ODOMETRY` açılırsa feedback 18 → 22 bayt** olur ve ESP32
  `HoverFeedback` bozulur; sihirbaz config'te de UART'ta da yakalar.
- `config.h` denetimi küçük bir önişlemciyle yapılıyor (HOVERCAR/SKATEBOARD
  `#undef CTRL_MOD_REQ` yapıyor — ilk `#define`'ı grep'lemek yanlış varyantı
  okur). Gerçek EFeru `config.h`'ye karşı denendi: uyarısız, beklenen 3 satır.
- ⚠️ CPUID eşiği (r1p1 = gerçek ST) STM32F10x erratasından; klon ayrımında
  tek kanıt bu + OpenOCD "UNEXPECTED idcode". Gerçek kartta henüz koşmadı.

### 🆕 Kit soketi — orchadOS tarama kiti (2026-10-25/26): `docs/kit-soketi.md`
Kullanıcı istekleri: robot kitsiz bağımsız; kit için hazır soket, takılınca
kitli mod; kit v1 LiDAR'sız, v2 LiDAR'lı; repolar ayrı; kitle hız limiti
değişmesin; ağaç haritası yalnız başlangıç tahmini (robot denetler, değiştirmez);
ilk envanter insanla. Tek kaynak kit-soketi.md; burada yalnız durum:
- ✅ K1 (#42, #43): `robot_kit` paketi (çip, mod, F9P, NTRIP, GPS seçici,
  kamera shim protokolü), görev kapısı + kit kaybında duraklama, web rozeti.
- ✅ K2a–d (#43–#45): `orchard_grid` görevi; RTK fixed / taze gövde
  düzeltmesi varken satırlar `map`'te; devrilme payı (Gazebo: arka 16,4°);
  gövdelere göre konum + ağaç denetimi; RTK'sız (gövdeli) tarama.
- ✅ #47: **kitli modda hızlanma rampası** (kullanıcı onayı 2026-10-26): köprü
  `kit/state` present iken yalnız hızlanmayı `kit_max_linear_accel` 1,5 m/s²
  ile sınırlıyor, yavaşlama/durma hiç; Gazebo'da basamak kalkışta burun
  1,25° → 0,06°. **Gerçek Insta360 shim'i** (`robot_kit/shim/`,
  `scripts/build_camera_shim.sh`; SDK `~/repos`'taki zip, repoya girmez):
  x86-64'te derlendi, kamera yokken "no camera found"; ⚠️ gerçek kamerayla
  ve Pi'da hiç koşmadı.
- ✅ #48: **NEO-6M'de eğik uzun satırlar çözüldü — sebep pusula değil GYRO
  kaymasıydı** (odom'da düz satır yerde yay; sapma mesafenin karesiyle).
  4 m'den uzun odom satırları 4 m parçalarla, her parça map→odom yaw'ıyla
  yeniden yönleniyor; 18 m'de p95 0,86–1,26 → 0,35–0,49 m. ⚠️ Kısa satırlara
  da uygulayınca kaya çimi %69'a düşüyordu (yalnız uzunlara). CI'a yeni
  `orchard` aşaması (mission 45 dk'yı aşıyordu). 6g DAgger 1. tur: ağaç
  etrafı **cw çözüldü** (6 koşunun 5'i).
- **Kullanıcı kararı (2026-10-26):** RTK'sız gövdeli taramada kenarlardaki
  kayma (koridor p95 0,23–0,79 m, kararsız) **önemli değil**, EKF ayarı
  yapılmayacak; testte yalnız ölçülüyor.
- 6g DAgger 2. tur (2026-10-26): 5 koşu iyi (hata 1,4–4,1 cm), **saha 22 ccw
  hâlâ gövdeye dayanıyor** — ağacı eğitim dağılımının dışında (yanda, kalın);
  hedefli sahalar gerekir (learning.md 6g).
- ✅ orchadOS (2026-10-27): çipe manifest yazan araç (`services/kit-chip`,
  `orchados-kit write/read/from-calibration`); 3 vektör bayt bayt aynı,
  yalnız sahte sysfs'te denendi. `calib_id` = orchadOS veritabanının artan,
  değişmez uint32'si. Belgedeki frame boyutu düzeltildi (25 B, toplam 102 B;
  #50); plakaya dönme anahtarı şartı eklendi. Soket parçaları seçildi (#51):
  Binder 09 0132 00 12 (robot) / 99 5129 40 12 (kit), DS2431+.
- Açık: gerçek gövde dedektörü; tüm
  donanım adımları (K3, deployment.md Adım 9).
- ⚠️ **Container rebuild `~/.robot`'u ve /tmp'yi siliyor** (politikalar,
  bölümler, venv'ler bir kez gitti); veri setleri ve eğitim çıktıları
  Kaggle'da (`hoverbot-*`) duruyor.

### 🆕 Görev katmanı (2026-10-16) — tasarım + 1. aşama: `docs/missions.md`
Kullanıcı istekleri: laptoptan haritada alan seçip **alan kaplama** (çim
biçme, çoğunlukla bu) ya da **devriye** görevi vermek; görev tipleri çoğalacak.
Alanlar hem **masada haritadan çizilecek** hem **öğret-kaydet** ile kaydedilecek.
**RTK yok** (kullanıcı kararı: NEO-6M'in hatasına katlanılacak); kesim aparatı
**misinalı**, `cut_width` parametrik. Tasarım, kararlar ve 5 aşama
`docs/missions.md`'de — orası tek kaynak, burada tekrarlanmıyor.
- ✅ **1. aşama:** `robot_missions` paketi + `site_map_server`. Gerçek robotta
  `/obstacle_map`'i yayınlayan **hiçbir şey yoktu** → sahada Nav2 her hedefi
  sessizce abort ederdi (A3c tuzak 1). Artık site.geojson → `/fromLLArray` →
  harita; ölçüldü (gerçek navsat_transform ile ≤ 0.074 m, Nav2 lat/lon'la
  çizilmiş yasak bölgeyi dolanıyor).
- ⚠️ **`/fromLL` dönüşüm hazır değilken hata VERMİYOR:** (0,0,0) /
  boş dizi dönüyor (robot_localization 3.8.3 kaynağından). missions.md karar 5.
- ⚠️ **Sim GPS'i antenin değil base_link'in konumunu bildiriyordu** (0.15 m,
  robotla dönen hata). Düzeltildi; ayrıntı missions.md.
- ⚠️ **Yığınlı PR tuzağı:** #6–#8 arka arkaya birleştirilince taban dallarına
  gitti, main'e değil (main'de SP3–SP5, süpürme, watchdog yoktu). PR #9 hepsini
  main'e getiriyor. Ders: yığınlı PR'da bir önceki birleşince sonrakinin
  tabanını main'e çevir (GitHub bunu ancak taban dalı SİLİNİRSE kendisi yapar).
- ✅ **2. aşama — planlayıcı** (coverage boustrophedon + kenar turu, patrol,
  route, goto; kayıtlı görev tipleri). `python3-shapely` Dockerfile'a ve `unit`
  CI aşamasına eklendi. Ayrıntı ve ölçümler missions.md.
- ✅ **3a — `mission_runner`** (yürütme, disk, şarjdan sonra devam, kaplama
  ölçümü). Ölçülen: sessiz GPS'te 4 × 3 m çimin **%95–96**'sı, 0.00 m dışarı;
  NEO-6M'le **%19–70** (desen başlangıçtaki GPS hatası kadar kayıyor — karar
  1'in bedeli). Kaplama satırları `navigate_to_pose` ile DEĞİL, `odom`'da
  doğrudan `follow_path` ile (neden: missions.md tablosu). Yeni CI aşaması
  `mission`. ⚠️ nav2.yaml'da artık iki goal checker → bütün BT'ler checker
  adını vermeli (`behavior_trees/`, `test_nav2_profiles.py`).
- ✅ **3b — ev = sahanın istasyonu** (supervisor `site_file`, `/fromLLArray`;
  DockRobot pozla). Kabul testi `test_mission_dock.py`: biç → LOW → sahanın
  istasyonu → şarj → FULL → undock → devam → DONE. ⚠️ Yolda: SoC tahmincisi
  sayılan SoC 1.0'a dayanmışsa FULL'ü hiç bildirmiyordu → robot istasyonda
  sonsuza kadar kalırdı (gerçek robotta da; düzeltildi).
- ✅ **3c — tampon temas haritası.** Basış → haritaya hemen + diske lat/lon
  (siteye değil) → satırlar etrafından kesilir; çarpan robot önce düz geri
  çekilir (`cmd_vel_nav`; Nav2 backup kendi izini çarpışma sayıp düşüyordu).
  Ölçülen: survey edilmemiş kayada 0 çarpışma, %75 kesim (kaya ~1 m çim
  götürüyor). Ayrıntı missions.md 3c.
- ✅ **4. aşama — web arayüzü** `http://<robot>:8080/` (çizim, görev formu,
  canlı durum, tespit onayı). ⚠️ Giriş yok — robotu güvenmediğin ağa bağlama.
- **5. aşama — öğret-kaydet + öğrenme modu (tasarım 2026-10-18).** Kullanıcı
  istekleri: sayfadan sürerek sınır/rota/istasyon/**etiketli nokta** (`poi`,
  serbest metin + öneri listesi) kaydı; ve **taklit ile öğrenme verisi** —
  "öğrenme modu"nda robotun tüm durumu + sensörleri rosbag2/MCAP bölümleri
  olarak kaydedilecek. Öğrenilecek şey "tüm görev" (kenar dibi, ağaç etrafı,
  yabani ota yönelme) → kamera merkezde, varsayılan açık, gizlilik kısıtı yok;
  depolama için donanım serbest (USB 3 SSD önerildi). Tasarım: missions.md
  "5. aşama" (5a/5b) ve **`docs/learning.md`** (5c/5d).
  - ✅ **5a — sayfadan teleop** (ölü adam 0.3 s, kira 2 s, tavan 0.6 m/s /
    1.0 rad/s, ölçüldü: sayfa susunca robot 0.12 m'de duruyor).
  - ✅ **5b — öğret-kaydet** (iz şekli `odom`'dan, yeri ortalanan map→odom'dan;
    NEO-6M'de şekil 0.11 m, kayma 1.4–2.7 m; `poi` türü). ⚠️ İlk sürüm GPS
    örneklerini kaydediyordu ve NEO-6M'le kendini kesen izler çıkardı.
  - ✅ **5c — öğrenme modu kaydedici** (`robot_learning`; rosbag2/MCAP;
    sayfada Öğrenme sekmesi). ⚠️ Kaydedici başladıktan 3–4 sn sonra abone
    oluyor → sayfa "HAZIRLANIYOR" diyor, hazır olunca REC. Çökmede kapanmış
    bölmeler `reindex` ile geri geliyor (ölçüldü).
  - ✅ **5d — dışa aktarma** (`ros2 run robot_learning episode_export`:
    bölüm → npz + mp4 + meta.json; etiket = (t, t+1/fps] içindeki komut,
    tekerlekten önce geldiği ölçüldü). Parquet/LeRobot değil: pyarrow yok,
    algoritma seçilmedi.
  - **6. aşama — beceri öğrenme (plan 2026-10-18, learning.md):** ilk beceri
    kenar dibi takibi; uzman ayrıcalıklı betik (Nav2 değil); algoritma BC →
    ACT → (gerekirse) Diffusion; eğitim bulutta (Colab/Kaggle). Dilimler 6a–6e.
    - ✅ 6a — ayrıcalıklı kenar uzmanı + ölçüt (yığında 1.9 cm, %94 kenar).
    - ✅ 6b — kenar sim kamerasında (çim/toprak, palet rastgele) + `edge_batch`
      ile rastgele sahalarda toplu uzman bölümü. ⚠️ 5° aşağı bakan kamera
      kenar takibi için zayıf; ikinci kamera sim'de ölçülebilir.
    - ✅ 6c — `learning/to_lerobot.py` + `eval_offline.py` + `train_edge.ipynb`
      (LeRobot 0.6.1 sabit; dev container'da uçtan uca koşuldu). ⚠️ ACT
      varsayılan bloğu 10 sn kör sürüş → 20/5. Model 52M, paket 190 MB.
    - ✅ Kaggle (hesap `yusuftiryaki`, anahtar `~/.claude`'da): 18 uzman
      bölümü, T4'te 5 000 adım ACT (~14 dk), checkpoint `~/.robot/policies/`.
    - ✅ Sıkışma tespiti (`jam_monitor`) — alan dışında biçme boşluğu kapandı.
    - ✅ 6d-1 `policy_gate` (twist_mux 20), ✅ 6d-2 `policy_node` + kapalı
      çevrim (`policy_eval`): görülmemiş sahalarda kenarı takip ediyor,
      dışarı çıkmıyor; hata uzmanın 2–3 katı ve **çok yavaş** (learning.md).
    - ✅ 6d-3 yavaşlığın sebebi: **copycat** — durumdaki tekerlek hızını
      kopyalıyordu (hız sıfırlanınca %51 duruyor). Durum artık yalnız ivme
      (`imu.ax, imu.ay`), sütunlar paketteki özetten okunuyor. Kenar hatası
      uzman düzeyine indi (2.9–3.9 cm), ama köşelerde sağa-sola titriyor
      (dk'da 27 yön değişimi) ve bir sahada dışarı yöneldi (kapı durdurdu).
      Checkpoint `~/.robot/policies/act_edge_18_acc` (Kaggle `hoverbot-edge-train-cam`).
    - ✅ 6d-4 titremenin sebebi: **yön belirsizliği** (bölümlerin yarısı ccw,
      yarısı cw; ACT görev metnini kullanmıyor). Durumda `edge.dir` (+1/−1,
      bölüm notundan; `policy_node -p direction:=`). Saha 20/22: 150 s'de
      ~1.7–1.9 tur, uzman hızında, hata 3.6–7.7 cm. Saha 21 iki yönde de
      dışarı (kenar başlangıca 2.1 m — eğitimdekilerden yakın); kapı durdurdu.
      Checkpoint `~/.robot/policies/act_edge_18_dir` (Kaggle `hoverbot-edge-train-dir`).
    - ✅ 6d-5 otomatik DAgger (`dagger_batch`): politika sürer, uzman etiketler,
      uzun yerinde dönüşte uzman devralır; uzman arkadaki hedefe hep içe döner
      (1. turda çelişkili etiketler politikayı yerinde döndürdü). 2. tur
      (18 uzman + 20 DAgger, 10k adım): 6 koşunun 5'inde ~1.6–2 tur, saha 21
      çözüldü, hiç dışarı yok; **20 cw hâlâ takılıyor**. Checkpoint
      `~/.robot/policies/act_dagger2` (Kaggle `hoverbot-edge-train-dagger2`).
    - ✅ 6e ikinci kamera deneyi (aşağı bakan 110°, Pi Kamerası'nın yerine,
      aynı veri/adım): belirgin kazanç yok (saha 21'i DAgger'sız çözdü, 20'de
      kötü, hata daha iyi değil). **Öneri: şimdi alma**, gerçek bölümlerden
      sonra yeniden bak. DAgger 3. tur toplandı, eğitilmedi (gerek yok).
    - ✅ 6f ağacın etrafından dolaşma (sim, `--task tree`): uzman temiz,
      politika **öğrenemedi** — dönüşte ağaç ön kameranın dışında. ccw'de
      gövdeye sürdü (sıkışma → kapı durdurdu), cw'de uzaklaştı. Yana bakan /
      360° algı ya da klasik yol gerekir (learning.md 6f).
    - **Sıradaki:** Pi 4'te çıkarım süresi (donanım gelince). Donanım
      tarafında B1 (flash) hâlâ darboğaz.
  - ✅ `robot.service` artık repoda (`deploy/robot.service`, `site_file:=`
    ile); Pi'da `./scripts/install_service.sh --now`, `deploy.sh` kurulu kopya
    farklıysa uyarır (deployment.md adım 8).

### A5 (CI) — çalışıyor, ve ilk koşuda gerçek bir hata yakaladı
`scripts/ci.sh` her şeyi koşturur, `.github/workflows/ci.yml` sadece onu
çağırır; CI'ın yaptığı şey dev container'da aynı komutla tekrarlanır.
PR #1 (A5) birleşti; PR #2 aşağıdaki düzeltmeleri taşıyor; düzeltmeden sonraki ilk CI koşusu 6/6 yeşil (önceki üç koşunun hepsinde EKF en az bir yığında ıraksamıştı).

| aşama | nerede | ne | süre (CI) |
|---|---|---|---|
| `unit` | çıplak runner | her paketin testi, ROS path'ten **çıkarılmış** | ~30 sn |
| `firmware` | çıplak runner | `pio run` (~/.platformio önbellekli) | ~1 dk |
| `image` | buildx + Actions cache | `.devcontainer/Dockerfile` | ilk sefer ~8 dk, sonra ~1 dk |
| `stack` | devcontainer imajı | build + ağır dosyalar hariç her test | ~4 dk |
| `nav2` | devcontainer imajı | build + `test_nav2.py` | ~4 dk |
| `gazebo` | devcontainer imajı | build + iki Gazebo dosyası | ~5 dk |
| `dock` | devcontainer imajı | build + `test_docking.py` (SP3–SP5, 2 yığın) | ~5 dk |
| `sweep` | devcontainer imajı | build + `test_docking_sweep.py` (11 yanaşma, 1 yığın) | ~12 dk |

Bilinçli kararlar:
- **ROS işleri Dockerfile'dan build edilen imajda koşar**, workflow'da
  tekrarlanan bir paket listesinde değil.
- **ROS aşamalarında SKIP = HATA** (junit'ten sayılır; patladığı doğrulandı).
- **`stack` = "HEAVY listesinde olmayan her test dosyası"**, glob ile tek tek
  listelenir — `--ignore` ile DEĞİL (aşağıda launch_testing).
- **Uçuş kaydedici** (`CI_BAG=1`): her ROS aşaması EKF girdi/çıktısını mcap'e
  kaydeder; iş kırmızıysa `logs-<aşama>` artifact'inde gelir.
- `docs/**` ve `*.md` değişiklikleri CI'ı tetiklemez.
- GitHub erişimi: token `~/.claude/hoverboard-github-token`'da, repo-yerel git
  credential helper onu kullanır (VS Code'un ilettiği hesap `yusuf-tiryaki`,
  repoya yazamıyor). PR'ları ve CI loglarını Claude REST ile açar/okur.

### ⚠️⚠️ A5'in bulduğu: robot_localization 3.8.3 başlatılmamış bellek okuyor
İlk CI koşusunda `ekf_local` açılışın **ilk 33 ms**'inde **10¹⁴⁸**'e ıraksadı
(vx 1e148, konum kovaryansı 1e281–1e297) ve Nav2 her hedefi bıraktı (planner:
`worldToMap failed: -2147483648`). Hiçbir uyarı/log yok.
- **Sebep:** Jazzy'nin apt sürümü 3.8.3 (Pi'da da bu kurulacak)
  `angular_acceleration_`, `last_state_twist_rot_`, `last_diff_time_`'ı hiç
  başlatmıyor; `prepareAcceleration` her ivme ölçümüne
  `imu_konumu × angular_acceleration_` ekliyor. IMU `base_link`'in üstünde →
  heap'te ne varsa `ax`'e giriyor. Upstream'de a8318cc3 (#945) ile düzeltilmiş;
  **hiçbir Jazzy sürümünde yok**; 3.9.0–3.9.4 ve 3.10.0 da hâlâ hatalı.
- **Kanıt:** valgrind memcheck (ros-jazzy-robot-localization-dbgsym ile)
  `ekf_local`'da her koşuda `ekf.cpp:82`'de başlatılmamış değer buluyor;
  `ax` kapalıyken **0 hata**. Dört bağımsız çürütme denemesinden geçti.
- **Düzeltme:** `ekf.yaml`'da iki filtrede de `ax` KAPALI (gerekçe dosya
  başlığında). `test_ekf_config.py` tuzak: ivmeölçer füzyonu ya da
  `publish_acceleration` geri gelirse ve kurulu sürüm `KNOWN_FIXED`'de (bugün
  boş) değilse patlar. ROS'suz da koşar.
- **Bedeli ölçülmedi** (beklenen: ihmal edilebilir, vx tekerlekten). Bu
  dosyadaki **tüm EKF doğruluk sayıları `ax` AÇIKKEN ölçüldü.**
- **Neden aylarca görünmedi — ders:** heap içeriğine bağlı. Geliştirme
  makinesinde 52 açılışta 0, CI'da açılışların çoğunda. robot_localization'ın
  kendi `debug` çıktısı açılınca KAYBOLDU (heisenbug). Başlatılmamış belleği
  zamanlamadan bağımsız bulan araç valgrind; "yerelde tekrarlanmıyor" bir
  sonuç değil, bir ipucudur.
- ⚠️ **Pi:** `ros-jazzy-robot-localization` düzeltmeli sürüm gelene kadar
  sabitlenmeli (`apt-mark hold`) — tuzak testi yalnızca CI'da koşar.

### A5'in yolda bulduğu diğer şeyler
- **launch_testing 3.4.12 pytest'in `--ignore`'unu bozuyor:**
  `pytest_ignore_collect`'ten (tryfirst, firstresult) `None` yerine `False`
  döndürüyor. Ağır testler `stack`'te de koştu, hiçbir şey patlamadı, aşama
  130 yerine 566 sn sürdü. CI imajında temel imajdan gelen 3.4.11 var; temel
  imaj güncellendiği gün CI'da da olurdu. `ci.sh` artık dosyaları listeliyor.
- **"ROS'suz da koşarlar" `robot_sim` için yanlıştı:** `test_gazebo_backend.py`
  modül seviyesinde `nav_msgs` import ediyordu → collection hatası. Düzeltildi;
  `unit` aşaması zorluyor.
- **Hook** ROS path'ten çıkarılarak koşuyor (önceden `robot_sim`'de her
  düzenlemede collection hatası veriyordu ve 90 sn zaman aşımı yığınları yetim
  bırakabiliyordu).
- **`/dev/shm` dolması:** SIGKILL ile öldürülen her yığın ~2.7 MB Fast DDS
  segmenti sızdırıyor; container'ın 64 MB'ı dolunca her şey sessizce UDP'ye
  düşüyor. Temizlik: `fastdds shm clean`.
- **Dev container paketleri 2026-10-14'te yükseltildi** (gz-sim 8.15.0,
  Nav2 1.3.13, robot_localization 3.8.3 rebuild). Bir sonraki rebuild zaten
  bunu getirecekti.

### ✅ SP3–SP5 (2026-10-16) — düşük batarya → görevi bırak → eve dön → yanaş → şarj
```
/battery ─► battery_supervisor ─► cancel-all (görevler) ─► NavigateToPose(staging) ─► Spin(dock'a dön)
                │                                        ─► DockRobot (opennav_docking, işaretçiyle)
                └─► nav_lock (twist_mux, öncelik 50: Nav2'yi keser, teleop'u ASLA)
kamera ─► image_proc track_marker_node ─► /detected_dock_pose ─► docking_server ─► /cmd_vel_nav ─► kapı ─► mux
```
Durumlar (`battery_manager/supervisor_policy.py`, ROS'suz, 34 birim testi):
`NORMAL → RETURNING → DOCKING → CHARGING → DOCKED_IDLE`, `~/resume` ile
`UNDOCKING → NORMAL`; KRİTİK (NORMAL/RETURNING/DOCKING/UNDOCKING'de) ve her
adım hatası → `SAFE_STOP` (latch'li, `~/resume` açar). Durum `~/state`'te
(latched), `/diagnostics`'te.

**Ölçülen (sim, ground truth; `test_docking.py`, yeni `dock` CI aşaması):**
gerçek istasyon (0, −3) güneye bakıyor; survey **0.3 m yanlış** (docks.yaml).
Görev 12 m doğuya; SoC 0.30'un altına x≈5.7 m'de düştü → görev CANCELED →
yanaşma bitti: dock'a göre **−0.032 m boyuna / +0.0007 m yanal / −2.7° yaw**,
survey edilen konuma göre −0.30 m yanal (işaretçi düzeltti), `/battery` +2.0 A,
`nav_lock` tutuluyor; `resume` → kilit önce kalkıyor, robot kontaklardan
1 m+ geri çıkıyor. Karşıt yol: işaretçi görünmezse `FAILED_TO_DETECT_DOCK` →
SAFE_STOP, robot 3 sn'de < 2 cm, **teleop yine döndürüyor**.

Kararlar ve tasarım dokümanından sapmalar (gerekçeli):
- ⚠️ **Staging'i ve dönmeyi supervisor yapıyor, DockRobot değil.** Nav2'nin
  goal checker'ı bilerek gevşek (1.0 m, **her yön**). DockRobot'un kendi
  staging navigasyonu aynı checker'ı kullanıyor ve robot işaretçiye sırtı
  dönük varınca **initial perception retry'sız düşüyor** (docking_server.cpp:
  `doInitialPerception` retry döngüsünün dışında). Supervisor: staging →
  survey edilmiş dock'a doğru Spin → `DockRobot(navigate_to_staging_pose=false)`.
- ⚠️ **Ölçüldü: ilk yaklaşma genelde bir kez düşüyor, retry kurtarıyor.**
  Gevşek checker robotu staging'in ~1 m yanında bırakıyor (ölçülen:
  (1.05, −1.06), hedef (0.3, −1.5)); graceful controller dock eksenine oturmak
  için yana kıvrılıyor ve işaretçi 62°'lik görüşten çıkıyor ("Lost detection").
  docking_server'ın retry'ı **tespit edilen** dock'tan staging'i hesaplayıp
  oraya hassas gidiyor ve ikinci deneme oturuyor. ~10 sn'ye mal oluyor; daha
  iyisi ya ayrı hassas goal checker (iki checker = her BT'de
  `goal_checker_id` şart) ya da daha uzak staging. Şimdilik bilinçli kabul.
- **docking_server da kapıdan geçer** (`cmd_vel` → `/cmd_vel_nav`): son
  yaklaşmayı ekf_local'e göre sürüyor. `test_nav2`'nin rota assert'i artık üç
  sunucuyu bekliyor — ilk yerel koşuda bu assert yeni yayıncıyı yakaladı.
- **"Dur" = görev iptali + twist_mux kilidi**, motor yoluna yeni kapı yok
  (tasarımdaki "yeni kapı eklemez" korunuyor; kilit mux'ın kendi mekanizması).
  Kilit SAFE_STOP, CHARGING ve DOCKED_IDLE'da tutulur — istasyondaki robot
  bir görev gelince kontaklardan kendini sökmeye kalkmasın diye. Teleop (100)
  kilidin (50) üstünde: düşük bataryalı robot elle eve sürülebilir.
- **CHARGING/DOCKED_IDLE'da KRİTİK durdurmaz** (tasarım "her durumda"
  diyordu): %8'de şarj olan robot doğru şeyi yapıyor; SAFE_STOP hiçbir şeyi
  iptal etmeden ERROR basardı.
- **Şarj kaybı:** CHARGING'de paket 10 sn **DISCHARGING** ise (akım < −0.05 A)
  SAFE_STOP "kontak/şarj aleti kayıp". Akımın şarj eşiğinin altına inmesine
  bakılmıyor — CV kuyruğunda akım zaten 0.5 A'nın altına iner, yanlış alarm olur.
- **SP4 INA228 ister.** Voltaj-yalnız modda `/battery` akımı NaN →
  `SimpleChargingDock` asla "şarj oluyor" demez → `FAILED_TO_CHARGE`. Supervisor
  ise voltaj yedeğiyle (30 sn filtre, hücre 3.50/3.30 V) yine eve döner.
- **Voltaj yedeği yük düşüşüne karşı:** 5 sn 33 V (yokuş) / 10 sn 37.5 V
  döngüsü 10 dk boyunca OK kalıyor; filtre 0.5 sn yapılınca aynı test 704
  örnekte alarm veriyor (karşıt test yapıldı). Debounce 3 sn tek başına
  yetmiyor.
- **Bilinen boşluk:** RETURNING sırasında bir görev istemcisi yeni hedef
  gönderirse supervisor'ın staging navigasyonunu ezer. Sadece LOW anında bir
  kez iptal ediliyor (v1).
- `undock`: docking_server 1.3.13 robot "dock'ta değil" derse hedefi kendisi
  sonuçlandırmadan dönüyor; nav2_util'in SimpleActionServer'ı onu **ABORT**
  ediyor ("Current goal was not completed successfully"). Yani kontak zaten
  ayrılmışken `resume` → UNDOCK başarısız → SAFE_STOP; bir `resume` daha
  NORMAL'e alır. Sim'de tetiklenmedi.

- ⚠️ **CI'da bir kez `test_without_the_wall…` 0.69 m saptı** (sınır 0.5). Bag'den:
  Nav2'nin ilk komutu yığın başladıktan **14 / 32 / 52 / 72 sn** sonra geldi
  (testten teste); 72 sn'lik olanda robot dururken jiro'nun 0.1°/s artığı EKF'i
  **7°** döndürmüştü → "düz çizgi" 9° yanlış yönde sürüldü. ~20 sn'lik
  basamaklar `_await_nav2`'nin `is_active` çağrı bütçesinin (20 sn) boşa
  yanmasına benziyor (çıkarım: fixture turlarını loglamıyordu) — eski
  yöneticiye giden istek cevapsız kalıyor. `NAV2_CALL_S` 20 → **5 sn**. Not:
  bu, durarak beklenen her saniyenin yaw'a mal olduğu bir yığın; Nav2 testleri
  başlangıç süresine bu yüzden duyarlı.

#### ✅ Her yönden süpürme (2026-10-16, `test_docking_sweep.py`, CI aşaması `sweep`)
Tek yığın, istasyon (4, 0) doğuya bakıyor; robot 11 başlangıçtan
`~/return_home` ile eve dönüyor (yeni servis: "şimdi şarja git"), sonra
`~/resume` ile çıkıyor. 8 yön × 4 m (önü, yanları, **arkası**) + 2/8 m.
**Sonuç: 11/11 kontakta**, dock'a göre boyuna −0.040…+0.020 m, yanal ≤ 4 mm,
yaw ≤ 2.3°, 11–49 sn. Toplam 6 "Failed dock detection" retry'ı (ilk yaklaşma
düşüp retry'la oturan bilinen desen). Tablo her koşuda loga basılıyor.

Yolda bulunanlar (üçü de gerçekti, ikisi düzeltildi):
1. ⚠️⚠️ **İstasyon survey haritasında değilse robot ona çarpıyor.** Karşıt
   koşu (`dock_in_survey:=false`): istasyonun ötesindeki bir noktaya giderken
   robot düz içinden geçti, **kendi kontaklarına oturdu**, şarj akımı görünce
   supervisor CHARGING'e geçip kilitledi; sıkışma (A3c tuzak 3) EKF'i **3 m**
   kaydırdı ve sonraki **6 durumun hepsi** düştü. Artık sim istasyonu haritaya
   çiziyor (docks.yaml'daki **survey** pozunda; fizik gerçek pozda), gövde
   0.30 m çapında (tahmin, SP6). ⚠️ **Gerçek robotta `/obstacle_map`'i
   yayınlayan bir şey henüz yok** — survey haritası kurulurken istasyon
   içine girmeli (docks.yaml başlığında yazılı).
2. **İstasyon haritaya girince yanaşma denetleyicisi onu engel saydı:**
   "Collision detected at (3.99, 0.00)" — dock'a 1 cm kala, 11'den 7'sinde
   FAILED_TO_CONTROL. Robot yanaşmayı istasyona **değerek** bitiriyor;
   `dock_collision_threshold` 0.3 → **0.5** (son ~25 cm'de sadece istasyon
   olabilir).
3. **Supervisor action sunucusunu keşfetmeden vazgeçiyordu:** Nav2 kalkar
   kalkmaz gelen ilk `return_home` 1 sn'de "navigate_to_pose server not
   available" ile SAFE_STOP. Artık sunucuyu 10 sn bekliyor; iptal servisleri
   de 3 sn (keşfedilmemiş ama çalışan bir görev atlanmasın diye).

⚠️ **Jiro sapması (manyetometresiz yığın) bu testte KAPALI**, bilerek:
açıkken EKF 5. yanaşmada **24° / 1.7 m** kaymıştı. **Yanaşmalar yine de
oturdu** (işaretçi göreli ölçüm), ama 6. başlangıca giderken robot 18° dönük
bir haritayla sürdü ve gerçek istasyona çarptı. Bu bir lokalizasyon bulgusu
(sahada ekf_global + mag var), yanaşma geometrisi değil.

⚠️ **Süpürmenin kanıtlamadığı, sahada asıl risk:** bu yığında map = odom
(sabit). Gerçek robotta staging `map`'te ve GPS 2.5–5 m geziniyor; robot
staging'e metrelerce hatayla varır, "dock'a dön" açısı da o hatayla hesaplanır.
Staging'den işaretçi ~±1 m yanal hatayı tolere ediyor. Yani **GPS hatası
yanaşmanın başlamasını bozabilir** — ölçülmedi. Aday çözümler: istasyon
yakınında odom'a geçmek / işaretçiyi aramak için dönerek tarama / daha uzak
staging. Sıradaki iş adayı.

⚠️ **Nav2 açılışı bazen sonsuza kadar asılıyor — sebep bulundu.** Bir yığında
`lifecycle_manager` "Configuring controller_server"da kaldı; controller_server
logu: `failed to send response to /controller_server/change_state (timeout):
client will not receive response` (rmw_fastrtps). nav2_util'in
`change_state(transition)`'ı **zaman aşımı olmadan** bekliyor → cevap
düşerse yönetici sonsuza kadar bekler. A3e notundaki "nav2 koşusu 3 saat asılı
kaldı" büyük ihtimalle bu. Aynı gün CI'da da (#7, `nav2` aşaması) aynı satırla
patladı. **Test tarafı:** `Nav2Stack` ilk denemeye 75 sn veriyor, aktifleşmezse
Nav2 launch'ını öldürüp **bir kez** yeniden başlatıyor ve pytest uyarısı
basıyor (yol, eşik 1 sn'ye indirilerek denendi: uyarı + test geçti).
✅ **Robot tarafı: `nav2_watchdog` (2026-10-16).** `nav2.launch.py`'de koşuyor
(autostart açıkken), `is_active`'i 2 sn'de bir soruyor; Nav2 **120 sn** aktif
değilse (açılışta ya da sonradan) çıkış kodu **3** ile çıkıyor →
launch'ın çıkış işleyicisi **Shutdown** → `ros2 launch` biter → systemd yeniden
başlatır. Kararlar:
- ⚠️ **`ros2 launch` Shutdown'dan sonra 0 ile çıkıyor (ölçüldü)** →
  `robot.service` artık **`Restart=always`** (on-failure robotu kapalı
  bırakırdı). deployment.md adım 8.
- Sadece kod 3 kapatır: izleyicinin kendi çökmesi (kod 1) çalışan robotu
  düşürmez, loglanır. Karşıt test: kod uyuşmayınca launch 90 sn sonra hâlâ
  ayaktaydı.
- Bütün yığın yeniden başlar (köprü, EKF dahil): Nav2 zaten sürmüyordu, köprü
  düşünce ESP32 watchdog'u tekerleği durdurur. IMU açılış kalibrasyonu yine
  robotun durgun olmasını ister — Nav2 asıldığında robot zaten duruyor.
- Testler: `BringupWatch` (ROS'suz, 8) + `test_nav2_watchdog.py` (stack, ~20 sn):
  cevapsız yönetici → kod 3; TF'siz (aktifleşemeyen) Nav2 + 4 sn eşik →
  launch kendiliğinden kapanıyor, geride Nav2 süreci kalmıyor. Sağlıklı durum:
  her Nav2 yığını izleyiciyle dakikalarca koşuyor, hiçbiri kapanmadı.
- Sınır: **runtime'da** da (aktifken bir sunucu çökerse) 120 sn sonra
  tüm robotu yeniden başlatır. Bilerek: aktif olmayan Nav2'yle robot zaten
  otonom değil.

Sim parçaları (`robot_sim`, ROS'suz, elle hesaplanmış testlerle — karar 10):
- `battery_model.py`: 10S paket, **kendi** OCV tablosu (tahmincininkiyle
  kasten aynı değil), iç direnç, CC/CV şarj aleti. Gerilim → `Esp32Sim.bat_voltage`
  → protokol → köprü; akım → `/sim/battery_current` → battery_monitor'ün sahte
  INA228'i. Yani sürücü + tahminci döngüde.
- `dock_model.py`: istasyon gövdesi (survey edilmemiş engel: dock'u 2 cm
  geçemez), kontak penceresi (6 cm yol / 6 cm yanal / 0.25 rad), işaretçi
  tespiti **track_marker_node'un konvansiyonunda** (optik çerçeve, aruco
  ekseni). Kamera montajı tf'ten okunuyor (URDF tek kaynak). Yön testleri tam
  tur süpürülüyor (karar 11). Gerçek montajla işaretçi dock'a kadar görüşte
  kalıyor (test var).
- `/dock_contact_truth` bir **kâhin** (`/collision_truth` gibi): yığın okumaz.
- ✅ **Sahte işaretçi = gerçek algılayıcı, karşılaştırıldı** (`test_marker_convention.py`,
  stack, ~10 sn): **gerçek** `track_marker_node`'a **elle** çizilmiş (fizikten:
  dik duran etiket, yüzü 0/±30° döndürülmüş, pinhole izdüşümü) bir 36h11 resmi
  veriliyor; cevabı `dock_model`'in aynı sahne için söylediğiyle 1 cm / 3° içinde.
  Karşıt test: beklenen tarafta yaw işareti ters çevrilince iki eğik durum
  **60.7°** ile patlıyor. Yani nav2.yaml'ın `external_detection_*` değerleri
  sim'e değil gerçek algılayıcının konvansiyonuna ayarlı (A6 dersi).

⚠️ Sim'in kanıtlamadıkları: kontak mekaniği, oksit, gerçek şarj eğrisi,
güneşte AprilTag tespiti (track_marker_node hiç piksel görmüyor), INA228
doğruluğu, Pi'da libcamera. Kamera kalibre edilmeden (`camera_info` K/D sıfır)
tespit edilen her poz **kendinden emin bir çöp**.

### ✅ AprilTag gerçek pikseller üzerinde (2026-10-17, `test_gazebo_marker.py`)
Şimdiye kadar `track_marker_node` hiç piksel görmemişti (yanaşma testleri
geometrik sahte tespit kullanıyor). Artık Gazebo'da **render'lı kamera** var:
`gazebo.launch.py camera:=true` dünyaya Sensors sistemini ekliyor (GPU yok,
**yazılımla render**: 640×480 ~28 Hz, 320×240 ~80 Hz — sim zamanında, bu
container'da ölçüldü), `hoverbot.sdf`'te URDF montajında Pi Camera V2,
`sim_node` istasyonu gövde + AprilTag 36h11 #0 levhasıyla spawn ediyor
(`gazebo_obstacles.station_model_sdf`, doku `tag_texture.py`), gerçek
`track_marker_node` okuyor (`camera_driver:=false`, `simulate_marker:=false`).
Robot orijinde, istasyon 6 konumda; `dock_model.tag_in_camera`'ya karşı:

| durum (0.10 m etiket) | yanal | menzil | normalin yönü |
|---|---|---|---|
| tam karşı 1.75 m | mm | +%2.8 | −5.0° (gerçek 0) |
| ±0.3 m yanda | mm | +%2.6 | ±0.7° |
| −0.35 rad dönük | mm | +%2.8 | −22.2° (gerçek −21.2) |
| ⚠️ **+0.35 rad dönük** | mm | +%1.7 | **−10.6° (gerçek +21.2) — 30° ters** |
| uzak 2.75 m | mm | **+%7.6** | −0.1° |
| **0.20 m etiket**, +0.35 rad | mm | +%1.8 | **21.8°** ✓ |
| **0.20 m etiket**, uzak 2.75 m | mm | **+%2.1** | 0.2° |

- ⚠️⚠️ **Düzlemsel poz belirsizliği:** küçük kare işaretçinin eğimde birbirinin
  aynası iki pozu var; istasyon bir yöne dönükken dedektör ters olanı seçiyor —
  her karede aynı, filtreyle ortalanamaz. Yanaşma denetleyicisi buna göre 30°
  yamuk girer. **0.20 m etiket bunu gideriyor** ve uzak menzil hatasını da
  %7.6'dan %2.1'e indiriyor. → Kullanıcı onayıyla 0.20 m'ye geçildi, aşağıda.
- Menzil hatası bir ölçek: kare küçüldükçe render filtrelemesi siyah kareyi
  küçük gösteriyor, dedektör uzakta sanıyor. Gerçek kamerada bulanıklık benzer
  yönde etki eder; büyüklüğü sahada ölçülmeli.
- Dokunulmayanlar: robotun kendi gövdesi kameradan gizli (`visibility_flags`),
  fizik testleri kamerayı hiç yüklemiyor (camera:=false varsayılan, köprü lazy).
- ⚠️ **Gazebo + Nav2 + render bu dizüstünde birlikte kalkmadı** (`sim_demo.sh`
  Gazebo denemesi): yük 7/8 çekirdek, ekf_global güncelleme hızını kaçırdı,
  Nav2 `controller_server` dakikalarca aktifleşmedi. Demo bu yüzden kinematik
  dünyada kalıyor (sahte kamerası `sim_camera.py`). Dahili GPU'yu (UHD 620,
  `/dev/dri`) container'a açmak render yükünü alabilir — denenmedi.

### ✅ İstasyon etiketi: 0.20 m, gövdenin arka kenarında, kamera 5° aşağı (2026-10-17)
Kullanıcı: "20 cm'e çek, işi kolaylaştıracaksa daha da büyüt". Büyütmeden önce
ortaya çıkan: **eski tasarım yanaşmanın sonunu göremiyordu.** Kamera 20°
(0.35 rad) aşağı bakıyor, yanaşınca etikete ~25 cm kalıyor; o mesafede
kadrajın üst kenarı yerden ~25 cm'i görüyor, 0.10 m etiket 0.20 m yükseklikte
üstten kesiliyordu. `dock_model.tag_in_camera` sadece etiketin MERKEZİNE
baktığı için bunu hiç yakalamamıştı ("sees the tag all the way in" testi
yeşildi). Nav2 docking taze tespit olmadan "Failed dock detection" atar.

Yapılan (hepsi Gazebo'da gerçek dedektörle ölçüldü, robot staging'de =
kameradan 1.9 m, ve yanaşmış):
| tasarım | staging'de yön hatası | yanaşınca |
|---|---|---|
| 0.10 m, 0.55 ileride, 0.20 yukarı, kamera 20° (eski) | ⚠️ dönük istasyonda 30° ters | 5 cm yanda+0.08 rad: **hiç tespit yok** |
| 0.15 m, gövdenin üstünde, kamera 5° | ⚠️ karşıdan −10°, yandan +20° | kusursuz |
| 0.20 m, gövdenin arkasında (0.85–1.05 ileride) | — | **gövde etiketin altını kapatıyor** (uzaktan) |
| **0.20 m, 0.70 ileride (gövdenin arka kenarı), 0.275 yukarı, kamera 5°** | **≤ 2.2°**, menzil +%2.1, yanal ≤ 11 mm | 0.70 m'de 0.3 mm/0.2°; son ~8 cm kör |

- **Daha büyük etiket işi kolaylaştırmıyor:** uzakta kazandırdığını yakında
  kaybettiriyor (0.25 m hiçbir yükseklikte kadraja sığmadı). 20°'lik kamerayla
  15–20 cm'lik etiketi hiçbir yerleşim çözmüyor — düğüm kameranın açısıydı.
- **Kamera eğimi 0.35 → 0.09 rad** (`robot.urdf.xacro` `camera_pitch`,
  `hoverbot.sdf` aynı sayı). Bedeli: zemin kameranın 24 cm yerine 41 cm
  önünden görünmeye başlıyor. Kamera henüz monte edilmedi — montaj bu açıyla.
- **Kör son:** etiket yanaşık pozdan ~8 cm önce kadrajdan çıkıyor (kontaklar
  6 cm'de kapanıyor). `external_detection_timeout` 1.0 → **3.0 s**: son tespit
  odom'a kendi damgasıyla çevrildiği için bayat ama doğru; robot sonu tekerlek
  odometrisiyle sürüyor. `test_docking_config` bu kör mesafeyi URDF'teki
  eğimden hesaplayıp zaman aşımına bağlıyor.
- `tag_in_camera` artık **etiketin tamamını + bir hücre beyaz** istiyor.
- ⚠️ **Kalan belirsizlik:** staging'in ötesinde 0.20 m etiket de kayıyor —
  kameradan 2.4 m'de karşıdan bakan istasyonu −9.4°, 2.9 m'de −11.5° dönük
  okuyor (görüntünün ortasındaki kare, cepheden: belirsizliğin en kötü hali).
  Staging'de (1.9 m) her durum 2° içinde; yaklaştıkça düzeliyor. Staging'den
  çok uzakta duran robot yanaşmaya yamuk başlar. `test_gazebo_marker` "far"
  durumu xfail(strict). İleride çare: iki etiket (uzak için büyük) veya
  belirsizliği çözen dedektör (apriltag_ros'un iki çözümü karşılaştırması).
- Gazebo istasyonu: levha gövdenin dışındaysa gövde 0.12 m kalıyor; doku
  karesi artık `TAG_BOARD_PER_MARKER`'den (1.5) — 1/1.6'lık eski doku 1.5'lik
  levhada her menzili %7 uzun okutuyordu.
- **SP6 bu sayılarla inşa eder:** 0.20 m siyah kare (+ her yanda 2 hücre beyaz,
  levha 0.30 m), merkezi yerden 0.275 m, yanaşık base_link'in 0.70 m önünde.
  Değişirse: `dock_model.DockStation`, `nav2.yaml`
  `external_detection_translation_x`, `marker_size` (launch) birlikte.

### ✅ twist_mux (2026-10-16) — teleop, Nav2'den önce gelir
```
controller_server, behavior_server ─► /cmd_vel_nav ─► nav_cmd_gate ─► /cmd_vel_nav_gated (öncelik 10) ─┐
teleop ───────────────────────────────────────────────────────────► /cmd_vel_teleop    (öncelik 100) ─┴─► twist_mux ─► /cmd_vel ─► köprü
```
- Önceden teleop ile kapı aynı `/cmd_vel`'e yazıyordu: hedef aktifken (ya da
  kapı sıfır basarken) insan komutu Nav2'nin 20 Hz'iyle **iç içe geçiyordu**.
  Artık zaman aşımına uğramamış en yüksek öncelikli giriş kazanır.
- ⚠️⚠️ **`use_stamped: false` ŞART.** twist_mux 4.5 parametre yoksa
  **TwistStamped'e varsayılanlıyor** (sadece INFO logu). Tip uyuşmazlığı ROS 2'de
  hata değil: abonelikler hiç eşleşmez, hiçbir şey iletilmez, robot her düğüm
  sağlıklı görünürken durur. `test_twist_mux` bunu yakalıyor (karşıt test
  yapıldı: satır silinince patlıyor).
- Mux **kendi sıfırını asla basmaz**: kazanan giriş susarsa iletmeyi keser,
  tekerleği köprünün 0.5 s `cmd_timeout` deadman'i durdurur. Deadman, ESP32
  watchdog'u, E-stop ve tampon vetosu mux'un **altında**, dokunulmadı.
- Teleop susunca (0.5 s) Nav2 hedefe **kaldığı yerden** devam eder — devralma
  iptal değildir. 20 s'den uzun tutmak progress checker'la hedefi düşürür.
- ⚠️ `robot.launch.py` ile elle sürerken **`/cmd_vel_teleop`'a yayınla**
  (`-r cmd_vel:=cmd_vel_teleop`). `/cmd_vel`'e doğrudan yayınlamak hata vermez,
  mux'la yarışır — kaldırılan yarışın aynısı. `teleop.launch.py` (sadece köprü,
  Nav2 yok) hâlâ doğrudan `/cmd_vel`'e yazar; orada karıştırılacak bir şey yok.
- Testler: `test_twist_mux.py` (stack, ~17 sn: düz Twist, devralma, teleop
  sıfırı, 0.5 s sonra geri dönüş) + `test_nav2`'de canlı hedefte 4 sn tutma
  (Nav2 kendi girişinde hâlâ sürerken robot **kıpırdamıyor**, sonra hedef
  SUCCEEDED). İkisinin de karşıt testi yapıldı (teleop önceliği 5 → patlıyor;
  Nav2 testinde robot tutma sırasında 1.71 m gitti). `test_nav2` artık
  `/cmd_vel`'in tek yayıncısının `twist_mux` olduğunu assert ediyor.

### ✅ Motor komut yolu güvenliği (2026-10-15, PR #3)
```
controller_server, behavior_server ─► /cmd_vel_nav ─► nav_cmd_gate ─► /cmd_vel ─► hoverboard_bridge
teleop ──────────────────────────────────────────────────────────────► /cmd_vel   (kapısız, bilerek)
```
*(2026-10-16: kapının çıkışı artık `/cmd_vel_nav_gated` → twist_mux; yukarıda.)*
- **NaN/inf `/cmd_vel` = DUR**, düğüm yaşar, `/diagnostics`'te ayrı ERROR.
  Önceden `int(round(nan))` köprüyü öldürüyordu; sürüş katmanı yeniden
  başlatılana kadar ölü kalıyordu.
- **SI tavanları** `max_linear_vel` 1.0 m/s, `max_angular_vel` 1.5 rad/s.
  Önceden tek tavan firmware'in ham 300'üydü: 5 m/s istenince **2.592 m/s**
  sürdü (ölçüldü). `speed_limit` artık gerçekten uygulanıyor (teker başına).
- **Sınırlar yayı korur:** v/ω ve iki teker AYNI oranla ölçeklenir. Önceden
  speed ve steer (firmware'de de) ayrı kırpılıyordu → eğrilik değişiyordu.
  Sınır içindeki komutlar eski köprüyle birebir aynı (kalibrasyon kaymaz;
  .5 yuvarlama sınırları dahil testle sabit).
- **Köprü tehlikeli parametreyle başlamayı REDDEDER** (negatif/0/NaN sınır,
  steer_sign ≠ ±1, geometri ≤ 0, cmd_per_rpm 0). Negatif `max_linear_vel`
  ileriyi tam hızda GERİ sürdürürdü.
- **`nav_cmd_gate`:** Nav2'yi yalnızca `ekf_local`'in son çıktısı sonlu,
  fiziksel sınırlar içinde (konum 1e4 m, hız 5 m/s, yaw hızı 10 rad/s) ve
  taze (≤ 0.5 s; saat geri atlarsa bayat) iken geçirir, değilse SIFIR.
  Yakaladığı: BOZUK filtre. Yakalayamadığı: yanlış ama makul tahmin
  (A3c tuzak 3 hâlâ açık).
- ⚠️ **Sağlıklı `ekf_local`'in konum varyansı sınırsız büyür** (~t⁵; odom'da
  konumu ve vy'yi ölçen yok; CI kaydı: 41 sn'de 6.1e4 m²). Kapının ilk sürümü
  1e6 kullanıyordu ve sağlıklı robotu **~72 sn'de** durduracaktı — hiçbir test
  yığını o kadar yaşamadığı için görünmedi, bağımsız inceleme CI kaydından
  buldu. Varyans artık yalnızca patlama dedektörü (1e100). **Ders:** sağlık
  eşiğini "makul görünen" bir sayıyla değil, sağlıklı sistemin ölçülen uzun
  koşu davranışıyla seç; testlerin süresi de bir kapsama sınırıdır.
- `test_nav2` artık `/cmd_vel`'in tek yayıncısının `nav_cmd_gate` (2026-10-16'dan
  beri: `twist_mux`) olduğunu assert ediyor: remap'lerden biri silinirse robot kapısız sürer ve başka
  hiçbir test bunu fark etmez.
- Dokunulmayanlar: firmware, 200 ms watchdog, `cmd_timeout` deadman, E-stop,
  tampon vetosu.

### ✅ A3e kapandı (2026-10-15) — en güçlü aday gz-sim 8.11.0; iki koruma eklendi
**Kanıtlanan (doğrulandı):** A3e koşuları (2026-09-08) gz-sim **8.11.0**'daydı
(dpkg kaydı; 2026-10-14'te 8.15.0'a yükseldi). 8.11.0'ın `OdometryPublisher`'ı
poz kuaterniyonunun işaretini 1 ms'lik fizik adımları arasında çevirebiliyor;
sonlu fark bunu tek adımda tam tur okuyor (~6283 rad/s), 10 örneklik kayan
ortalama **~628 rad/s** yayınlıyor (upstream #3834, 8.15.0'da düzeltildi).
Bu karede dönme yaw ≈ 240°'de, 3. dönüşte oluyor; yayınlanan bir mesaja
yaklaşık her iki karede bir denk geliyor. `sim_node` bu ω'yı doğrudan
jiroskop yapıyordu; `ekf_local` yaw hızında jiroskobu tekerleğe ~500×
ağırlıklandırıyor → integre olduğu kadar kalıcı yön adımı, tekerlek etkilenmez.

**Kanıtlanmayan:** eski 0.487 / 1.368 / 1.522 m koşularında sıçramanın
GERÇEKTEN olduğu — o koşularda ω ya da yaw kaydedilmedi. Ayrıca o koşularda
`ax` açıktı (robot_localization 3.8.3'ün hatası; zayıf bir alternatif).
**Yeterlilik bir vekille gösterildi:** 2. dönüşte `/gazebo/ground_truth`'a
fazladan, faz dışı tek bir −314 rad/s mesajı (gerçek hatanın büyüklüğü,
zamanlaması ve dönüşü değil) — A3e imzasını birebir üretti:

| seri (gz 8.15.0, `ax` kapalı) | EKF konum | tekerlek | EKF yaw |
|---|---|---|---|
| kinematik kare ×5 | **0.080–0.082 m** | — | 4.2–4.3° |
| Gazebo kare, kontrol ×6 | **0.073–0.079 m** | 0.065–0.085 m | 3.2–3.4° |
| Gazebo + vekil sıçrama ×4 | 0.076 / **5.63** / **0.41** / 0.076 m | 0.069–0.075 m | 3.4 / **161** / **10** / 3.4° |
| aynısı, **jiroskop doyumlu** ×4 | 0.050–0.080 m | 0.072–0.076 m | 0.4–3.5° |

Değişiklikler:
- **Sim jiroskobu gerçek çip gibi doyuyor** (`imu_gyro_range_dps` 250 →
  ±4.37 rad/s; `mpu6050_driver.gyro_full_scale_rad_s` tek tanım). A6 ile aynı
  ders: sim, gerçek sensörün üretemeyeceği girdiyi yığına vermemeli.
- ⚠️ **Doyumun bedeli:** böyle bir Gazebo hatası artık EKF hatası olarak
  GÖRÜNMEZ (doyumlu vekil: hepsi eşiğin altında). Bu yüzden
  `test_gazebo_localization` Gazebo'nun ham `/gazebo/ground_truth` yaw hızını
  DOĞRUDAN kontrol ediyor (< 10 rad/s): simülatör regresyonu kendi adıyla
  patlar.
- EKF sınırı **2.5 m (ıraksama) → 0.25 m, yaw 15° → 8°** (ölçülenin ~3× ve
  ~2.4×'ı; koşudan koşuya yayılım ~0.002 m; jiroskop sapması sabit 0.1 dps).
- `ax`'ın bedeli: kinematik dünyada fark yok (0.080–0.082 vs 0.083 m) — ama
  orada `ax` yapı gereği tekerleğe bağımlı; **patinaj altında ölçülmedi**.
- conftest'teki "1.52 m'yi yetim düğümler yaptı" cümlesi düzeltildi.
- `ci.sh`: 10 dakikayı aşan test thread yığınlarını loga döker
  (`faulthandler_timeout`). Bu iş sırasında yerelde bir `nav2` koşusu **3 saat
  asılı kaldı**, ikinci testi bir kez düştü; ayrıntı kayboldu. Aynı dalda tekrar
  koşu 4/4 geçti — aralıklı, sebebi bilinmiyor. Bir dahakine döküm kalacak.

### A5'ten önceki durum

Yazılım İz A'da: **A1, A2, A3 (a–e, tamamı), A4, A6 (borcu dahil) ve SP1 bitti**;
donanım B1'de (ST-Link) kilitli. Tam workspace doğrulaması **143 test**
geçti (robot_sim 61, hoverboard_bridge 24, mpu6050 16, qmc5883l 23,
ina228 8, battery_manager 11), atlanan yok, **7 paketin tamamı** temiz build ediyor.
Ölçülen süre: **10 dk 35 sn**.

⚠️ **Suite artık ~10.5 dakika** — dört Nav2 yığını ve iki Gazebo dünyası
sırayla kalkıyor. Elle koşma alışkanlığı bu süreyle zayıflar; **A5 (CI) artık
listedeki en yüksek getirili iş.** Ara adım olarak hızlı süzgeç:
`pytest src/robot_sim/test -q -k "not gazebo_physics and not nav2"` (saniyeler,
ve A3'ün asıl hatasını yakalayan `test_gazebo_config.py` bunun içinde).

Sıradaki iş seçenekleri (2026-10-15 itibarıyla):
- ✅ ~~**Motor komut yolu güvenliği**~~ — **yapıldı (2026-10-15, PR #3)**, yukarıda.
- ✅ ~~**A3e'yi kapatmak**~~ + ~~**`ax`'ın bedelini ölçmek**~~ — **yapıldı
  (2026-10-15)**, yukarıda.
- ✅ ~~**`twist_mux`**~~ — **yapıldı (2026-10-16)**, aşağıda.
- **Sıkışma tespiti** — A3c tuzak 3; donanıma bağlı (GPS, INA228, tampon).
- ✅ ~~**SP3 → SP5**~~ — **yapıldı (2026-10-16)**, aşağıda.
- **SP6** — istasyon donanımı (kontaklar, pilot devresi + röle, V-huni,
  işaretçi montajı) + `docs/charging-station.md`. Sim'in istasyon ölçüleri
  (`robot_sim/dock_model.py`) tasarım değeri; SP6 başka yaparsa ikisi birlikte
  değişir (`test_docking_config`).

### ✅ A4 (manyetometre) yazıldı — yaw sorunu ÇÖZÜLDÜ, ölçüldü
`qmc5883l_driver` + `imu_filter_madgwick` devrede. Zincir:
```
mpu6050  ──► /imu/data_raw ─┐
                            ├──► imu_filter_madgwick ──► /imu/data (orientation VAR)
qmc5883l ──► /imu/mag ──────┘                               │
                                          ekf_global (yaw AÇIK) + navsat_transform
```
**Ölçüldü — tam tur döndürerek, her yönde (A6 düzeltmesinden SONRA):**
| truth | /imu/data (madgwick) | ekf_global | hata |
|---|---|---|---|
| +0.0° | +1.3° | +1.3° | **1.3°** |
| +76.9° | +78.5° | +78.5° | **1.6°** |
| +156.4° | +156.3° | +156.0° | **0.5°** |
| -126.8° | -128.1° | -127.7° | **0.9°** |

Artık **testle korunuyor**: `test_absolute_yaw_holds_through_a_full_turn`.

⚠️ **A4'ün ilk "kanıt" tablosu YANLIŞTI** — aynalı bir simülatörde ölçülmüştü
(A6'ya bak). Ders: elle bir kez koşulan ölçüm, kanıt değil. Testine çevir.

`ekf_local` hâlâ sapıyor (8→10°) — **kasıtlı**: mutlak yaw sadece `ekf_global`'a
veriliyor, `ekf_local`'a asla (kötü heading base_link'i savurmasın; karar 4'ün
zaten söylediği ayrım).

⚠️ **Chip HÂLÂ ALINMADI** (~100 TL). Sürücü `mpu6050_driver` deseniyle yazıldı
ve sahte I2C'ye karşı doğrulandı: kalibrasyonsuz hard iron **>15° yön hatası**
veriyor, kalibrasyonla **<0.5°**. Gerçek çipte `i2cdetect -y 1` ile 0x0D'yi gör.

### ✅ A6: GPS waypoint SORUNU ÇÖZÜLDÜ — sebep simülatörün aynalı manyetometresiydi
**Semptom:** waypoint 0 başarılı, waypoint 1'de robot hedefin 40 m ötesine sürüp
"Goal failed". Kontrolcü bozuk gibi görünüyordu. **Değildi.**

**Kök neden — tek bir eksi işareti**, `sim_node.py` ve `qmc5883l_driver/fake_bus.py`:
```python
bx = -EARTH_NORTH_T * math.sin(yaw)   # YANLIŞ — dünyanın alanını AYNALIYOR
bx =  EARTH_NORTH_T * math.sin(yaw)   # doğru: R(-yaw) @ (0,N) = (N sin, N cos)
```
Zincir: mag "ters yöne dönüyorsun" dedi → madgwick gyro'yla kavga edip **gerçek
dönüşün 0.897'sini** gördü → `ekf_global` yaw'ı **~120° şaştı** → bu `map→odom`'a
düştü → Nav2 her hedefi 120° çevirdi → robot kaçan havucu kovaladı.

**Bu bir SİM hatasıydı, robot kodunda değil.** `mag_node` yön hesaplamıyor, alanı
kalibre edip geçiriyor; gerçek çipten gerçek alan gelir. Ama A2 ve A4'ün
doğrulaması bu yalan söyleyen sim üzerinden yapıldığı için ikisi de sahte sonuç
verdi.

**Neden aylarca hayatta kaldı — asıl ders bu:**
1. **İki hata birbirini götürdü.** `fake_bus` aynalıydı, testin `heading_of`
   yardımcısı da (`atan2(-x, y)`) — çarpımları kimlik. Testler kendi içinde
   tutarlı, dünyaya göre aynalı bir evreni doğruluyordu.
2. **Her test yaw=0'da başlıyordu.** `sin(0)=0` — aynalı ve doğru alan orada
   **birebir aynı**. Hata tam olarak görünmez olduğu noktada aranıyordu.
3. **`ekf_global`'ın yaw'ına bakan test YOKTU.** `SimStack` `use_gps:=false` ile
   kalkıyordu, `Nav2Stack` `map→odom`'u kimliğe sabitliyordu → manyetometrenin
   var olma sebebinin sıfır kapsaması vardı. A4'ün "kanıtı" elle bir kez
   koşulmuş, düz süren, yaw 0'da başlayan bir ölçümdü.

**Şimdi korunuyor:** `test_absolute_yaw_holds_through_a_full_turn` — robotu
**tam tur döndürüp** her yönde madgwick + `ekf_global` yaw'ını ground truth'a
karşı ölçer. Bozuk işaretle koşulup **53.8° ile patladığı doğrulandı**. Yeni
`GlobalStack` (conftest) GPS + madgwick + ekf_global'ı gerçekten kaldırır.

**Kabul testi geçiyor** (`measure_gps_wp.py`, L rotası 6 m doğu + 4 m kuzey):
`status 4 SUCCEEDED, missed=0, gerçek hata 0.73 m` — 27 sn'de. Yani **A2 artık
gerçekten bitti**.

✅ ~~**Kalan borç:** dünya alanı modeli hâlâ iki yerde~~ — **KAPATILDI
(2026-09-08).** `qmc5883l_driver/earth_field.py` tek tanım;
`sim_node` ve `fake_bus` ikisi de oradan alıyor, hiçbiri yeniden türetmiyor.
Yön kararı: `robot_sim` → `qmc5883l_driver`, tersi değil — sürücünün
simülatörsüz de deploy edilebilmesi gerekiyor.
`test_earth_field.py` modeli **elle pusula muhakemesiyle** çiviliyor (kuzeye
bakınca alan ÖNDE, +x), tam tur süpürüyor, ve aynalı modelin **yaw=0'da doğru
modelle birebir aynı** olduğunu ayrıca test ediyor — yani tek noktada test
etmenin neden hiçbir şey kanıtlamadığını dosyanın içine yazıyor.

### (tarihçe) A2 sırasında GPS'in bloke olma sebebi — çözüldü
`navsat_transform`, robotun **mutlak yönünü** `/imu/data`'nın orientation
quaternion'undan okuyor. Bizim 6-eksen IMU'muzda orientation YOK ve bunu açıkça
söylüyor (`orientation_covariance[0] = -1`). **`navsat_transform` o bayrağı
kontrol etmiyor** — birim quaternion'u okuyup "robot doğuya bakıyor" sonucuna
varıyor. Aynı anda `ekf_global`'ın yaw'ı da gözlemlenemez durumda (hiçbir yerde
mutlak yön yok), GPS konum düzeltmeleri onu döndürüyor.

**Ölçüldü:** ground truth yaw **+38.8°** iken `ekf_global` **-178.2°** dedi,
sonra **-47.1°**. `ekf_global` `map→odom`'u yayınladığı için oradaki yanlış
rotasyon **Nav2'nin her hedefini döndürüyor** → robot kuzeydeki waypoint'e hiç
gitmedi ama Nav2 "vardım" dedi.

**Simülasyonda kısmen çalışıyor olması ŞANS:** `robot_sim` robotu yaw=0
(doğu) başlatıyor, birim quaternion da tesadüfen bunu söylüyor. Gerçek robot
kuzeye bakarak başlarsa her GPS waypoint'i 90° şaşar.

Çözüm Nav2 parametresi değil: **QMC5883L** (karar 4, A4/B6) ya da yön-başlatma
manevrası + `use_odometry_yaw: true`. ~~**Manyetometre artık İz A'nın da
blokeri.**~~ — **iptal (2026-07-17)**: A4 sürücüyü yazdı, A6 sim'deki aynayı
düzeltti; İz A artık bloke değil, GPS waypoint uçtan uca geçiyor. Manyetometre
**İz B'nin** blokeri olmayı sürdürüyor (chip alınmadı, B6'da gerçek montaj).

Tamamlananlar:
- ✅ ROS 2 workspace iskeleti, sahte ESP32'ye karşı doğrulandı
- ✅ IMU sürücüsü (`mpu6050_driver`). Kalan: gerçek chip gelince `i2cdetect -y 1`
  ile 0x68'i gör, `imu_joint` rpy'ını gerçek montaj yönüne göre ölç/yaz (B6).
- ✅ Çarpma refleksi — yönlü veto. Ultrasonik **tasarımdan çıkarıldı** (karar 8).
- ✅ **A1: kinematik dünya + kalıcı entegrasyon testleri**

### Testleri koşmak
```bash
cd ros2 && source install/setup.bash
python3 -m pytest src/hoverboard_bridge/test -q   # 24 (~54 sn)
python3 -m pytest src/robot_sim/test -q           # 61; 4'ü Nav2, 8'i Gazebo (~640 sn)
python3 -m pytest src/mpu6050_driver/test -q      # 16 (~0.1 sn)
python3 -m pytest src/qmc5883l_driver/test -q     # 23 (~0.1 sn)
python3 -m pytest src/ina228_driver/test -q       #  8 (~0.1 sn)
python3 -m pytest src/battery_manager/test -q     # 11 (~27 sn)
# hepsi: 143 test, ~10.6 dk

# ya da CI'ın koştuğu haliyle (build + overlay source + skip'i hata sayar):
../scripts/ci.sh stack nav2 gazebo dock sweep

# Yığın kaldırmayan hızlı süzgeç (saniyeler). test_gazebo_config.py bunun
# içinde ve A3'ün asıl hatasını — köprünün hiçbir şeye bağlı olmaması — tam
# olarak o yakalıyor, Gazebo koşturmadan.
python3 -m pytest src/robot_sim/test -q -k "not gazebo_physics and not localization and not nav2"
```
⚠️ **Gazebo testleri `gz` yoksa temizce SKIP eder** (`-rs` ile görürsün) ve
aynı anda tek `gz` sunucusuna izin verirler; elle bir sim açık bırakırsan
fixture "a gz server is already running" diye patlar. Bu bilerek: ikinci
sunucu hata vermez, iki dünyayı tek okunmaz dünyaya karıştırır (A3 tuzak 7).
**ROS'suz da koşarlar:** protokol ve dünya birim testleri saf Python (bilinçli
tasarım); entegrasyon testleri `importorskip` ile temizce atlanır. Bunu
zorlayan şey `./scripts/ci.sh unit` — hook DEĞİL (hook ROS'lu ortamda koşar,
yukarıda A5 notuna bak).

⚠️ **`source install/setup.bash` YAPMAZSAN yığın testleri sessizce ATLANIR** —
"10 passed, 2 skipped" görürsün ve her şey yolunda sanırsın. A6'yı yakalayan
testler tam da atlanan o testler. `-rs` ile atlananları listele.

### Gazebo (fizik) dünyası — üç komut
```bash
# 1. fizik + model + ROS-GZ köprüsü (headless; ekranı olan makinede gui:=true)
ros2 launch robot_bringup gazebo.launch.py

# 2. sahte ESP32, fizik arka ucuyla. Engel istersen buraya ekle:
#    -p obstacle_centers:="[3.0,0.0]" -p obstacle_radii:="[0.5]"
ros2 run robot_sim sim_node --ros-args \
    -p backend:=gazebo -p use_sim_time:=true -p link:=/tmp/fake_esp32_gazebo

# 3. gerçek robot yığını, SİM ZAMANINDA
ros2 launch robot_bringup robot.launch.py \
    esp32_port:=/tmp/fake_esp32_gazebo use_sim_time:=true \
    use_localization:=true use_imu:=false use_gps:=false
```
⚠️ **`use_sim_time:=true` 2. ve 3. adımda OPSİYONEL DEĞİL.** Gazebo `/clock`
yayınlar ve onun üzerinde koşar; duvar saatinde kalan bir düğüm her `dt`'yi
fiziğin ilerlettiğinden başka bir saate göre hesaplar. Hata vermez — sadece
türettiği bütün hız ve ivmeler yanlış olur.

⚠️ **Aynı anda tek `gz` sunucusu.** İkincisi hata vermez, iki dünyayı tek
okunmaz dünyaya karıştırır (A3 tuzak 7). Elle koştururken `pgrep -f "^gz sim"`.

Gerçek topic isimlerini görmek için: `gz topic -l`. Ground truth'a doğrudan
bakmak için `gz topic -e -t /model/hoverbot/ground_truth -n 1` —
`/model/hoverbot/wheel_odometry` **ground truth değildir** (A3 tuzak 1).

### Donanımsız tam yığın (kinematik dünya)
```bash
ros2 run robot_sim sim_node

# engelli dünya — survey edilmiş (haritada VAR, Nav2 dolanır) ve
# survey edilmemiş (haritada YOK, Nav2 içine sürer) ayrı parametreler.
# Değerler mutlaka ondalıklı: `3` int gider ve DOUBLE_ARRAY reddeder.
ros2 run robot_sim sim_node --ros-args \
    -p obstacle_centers:="[3.0,0.0]" -p obstacle_radii:="[0.5]" \
    -p unsurveyed_obstacle_centers:="[5.0,1.0]" -p unsurveyed_obstacle_radii:="[0.3]"

# yerel yarı (odom->base_link): sadece tekerlek + gyro
ros2 launch robot_bringup robot.launch.py esp32_port:=/tmp/fake_esp32 \
    use_localization:=true use_imu:=false

# TAM yığın — GPS waypoint'in gerçekten koştuğu yapılandırma:
# madgwick + ekf_global + navsat_transform + Nav2
ros2 launch robot_bringup robot.launch.py esp32_port:=/tmp/fake_esp32 \
    use_localization:=true use_gps:=true use_nav2:=true \
    use_imu:=false use_mag:=false use_imu_filter:=true
```
`use_imu:=false use_mag:=false`: `sim_node` `/imu/data_raw` ve `/imu/mag`'i
kendisi yayınlıyor; gerçek sürücüleri de açmak topic için kavga ettirir.
`use_imu_filter:=true` **şart** — `/imu/data`'yı (orientation'lı) üreten o.

⚠️ **Neden A1 ilk işti:** E-stop, çarpma vetosu ve EKF doğrulamaları scratchpad'de
(`/tmp`) yazılmıştı; devcontainer rebuild'i sildi, aynı test iki kez yazıldı.
Artık repodalar.

### ✅ Patinaj → alan dışında biçme: sim'de kapatıldı (2026-10-24)
CI kaydında taşa dayanan robotun tekerlekleri döndü, odometri bozuldu,
`mission_runner` alanın 3 m dışında biçti. Sim'in temas modeli düzeltildi
(#28, #29); robot tarafında **`jam_monitor`** tekerleği jiroskop (dönüş, 1 s)
ve GPS'in **Doppler hızı** (`/gps/vel`; duraksama, 3 s pencere — konum
tabanlı ilk sürüm NEO-6M gezinmesinde yanlış alarm verdi, #33 CI) ile karşılaştırıyor, `mission_runner`
sıkışmada bacağı durdurup odom zincirini `map`'ten yeniden kuruyor.
Ölçülen (sim): yandan sıkışma yakalandı, taşma 0 m; sessiz ve NEO-6M kaplama
koşularında **0 yanlış alarm**; duraksama 5 Hz'de ≤ 5 s, NEO-6M'in fabrika
1 Hz'inde ≤ 9 s'de yakalanır (5 Hz'e alma: deployment.md adım 4). Ayrıntı:
missions.md "Patinaj sonrası alan dışında biçme". Sahada eşikler (0.3 rad/s,
%35, Doppler gürültüsü) gerçek sensörlerle yeniden ölçülmeli.
⚠️ Kırılgan CI testi: `test_site_positions_land_where_the_gps_puts_them_all_the_way_round`
bir kez 0.135 m (sınır 0.12) okudu; sınır, yakalaması gereken hatanın
0.105–0.182 m aralığıyla örtüşüyor — gevşetilmedi.

## Bilinen blokerler / bekleyen alımlar
**Güncel alım listesi ve gerekçeleri: `docs/purchase-list.md`** (2026-10-08).
- ✅ **ST-Link V2 klon** — **geldi (2026-10-16)**, mor alüminyum kasa. Kasa
  yazısı: 1 RST, 2 SWDIO, 3/4 GND, 5 SWIM, 6 SWCLK, 7/8 3.3V, 9/10 5.0V.
  Klon yazısına güvenilmez → bağlamadan önce GND'yi USB gövdesine süreklilikle
  doğrula. **B1'in alım blokeri kalktı**; sırada multimetreyle SWD pad'leri.
- ✅ **Magnetometer GY-271** — **geldi (2026-10-16)**, çip üstü `5883`
  → HMC5883L **değil** (o `L883` yazar). Kesin kimlik yine `i2cdetect -y 1`:
  **0x0D** = QMC5883L ✓. Aynı aileden 0x2C (QMC5883P) ya da 0x0C (VCM5883L)
  çıkarsa yazmaçlar farklı, sürücümüz çalışmaz.
- ❌ Buck — tasarımdan çıktı (karar 13); Pi powerbank'ten beslenir.
  Powerbank (5V ≥3A) elde yoksa alınacak.
- ✅ **FT232RL USB-TTL** — **geldi (2026-10-16)**, kırmızı mini-USB modül,
  VCCIO jumper'lı. NEO-6M'e bağlamadan önce jumper **3.3V**'ta olmalı.
  Takınca `lsusb`'de `0403:6001` görünmeli (udev kuralı buna göre,
  `deployment.md` adım 4); çip klon çıkabilir, Linux'ta sorun değil.
- ✅ INA228 — **elde**, üzerinde 2 mΩ şönt; harici şönt gerekmiyor
- ✅ Sigorta — **elde**, 20 A / 60 V, yuvalı (plan 30–40 A diyordu; firmware
  akım limitleri buna göre ayarlanacak, `bringup-checklist.md` adım 3)
- ⏸ Kontaktör — **ertelendi** (2026-10-08); yük altında sürüşten (B5) önce
  bobin beslemesiyle birlikte kararlaştırılacak
- ❌ Ultrasonik — tasarımdan çıkarıldı (karar 8)
- Multimetre doğrulaması (UART pinout) — kart elde olunca
- Caster ×2 (125-150 mm kauçuk) — hırdavatçı işi, elektronikçide yok
- ✅ ~~`ros-jazzy-nmea-navsat-driver` Jazzy apt'de olmayabilir~~ — **VAR**
  (2.0.1-3noble, apt'te doğrulandı). Bloker değil.
- ✅ ~~`camera_ros` Dockerfile'a eklenmedi~~ — **eklendi (2026-10-16, SP3)**,
  `image_proc` ile birlikte (0.7.0 / 5.0.13). ⚠️ Pi'da Ubuntu'nun libcamera'sı
  Pi Camera V2'yi (IMX219) tanıyor mu **doğrulanmadı** — tanımazsa
  raspberrypi/libcamera fork'u gerekir. İlk kamera işinde bak.
- Gazebo: `ros-jazzy-ros-gz` 1.0.22 apt'te **var** → A3 için engel yok.
  Makine: 8 çekirdek / 7 GB RAM (native Ubuntu; 2026-10-16'dan önce WSL2'ydi, 4 çekirdek) — fizik simülasyonu koşar ama hızlı değil.
- ✅ ~~**Devcontainer rebuild bekliyor.**~~ — **yapıldı, doğrulandı (2026-07-17)**:
  `sudo -n true` ✓, `import smbus2` ✓, `imu_filter_madgwick` ✓ (/opt/ros/jazzy).
  İmajdakiler: `python3-smbus2` (IMU sürücüsü), **parolasız sudo**
  (`/etc/sudoers.d/ubuntu` — taban imajın `ubuntu` kullanıcısı sudo grubundaydı
  ama parolası kilitliydi; `visudo -c` build guard'ı var, detay
  `docs/devcontainer.md`), `ros-jazzy-imu-filter-madgwick` (A4).
