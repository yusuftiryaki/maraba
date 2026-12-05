# Görevler: saha, görev tipleri, planlama, yürütme

> Durum: **tasarım + 1. aşama** (2026-10-16). Bu dosya görev katmanının tek
> kaynağıdır; handoff yalnızca buraya bağlanır.

## Ne istiyoruz
- Laptoptan **haritada bir alan seçip** ona bir görev vermek: "bu alanı biç",
  "bu alanda devriye gez", "bu rotayı sür", "şuraya git".
- Alanları ve rotaları **iki yoldan** tanımlamak: masada uydu haritası üstüne
  **çizerek**, ya da sahada robotu sürüp **öğret-kaydet** ile.
- Görev tipleri **çoğalacak ve değişecek** — yeni tip eklemek ne yürütücüye ne
  arayüze dokunmayı gerektirmemeli.
- Batarya düşünce görev kesilir (SP5, `battery_supervisor`), şarjdan sonra
  **kaldığı yerden** devam eder.

## Alınmış kararlar
1. **RTK yok, NEO-6M ile yaşanacak** (2026-10-16, kullanıcı kararı). Bedeli
   açıkça: GPS hatası 2.5–5 m ve dakikalar içinde geziniyor. Kaplama görevinde
   bitişik şeritler bazen üst üste biner, bazen arada biçilmemiş bant kalır;
   robot çizilen alanın sınırını GPS hatası kadar taşabilir. Kaplama bu yüzden
   **"en iyi gayret"** bir görevdir ve kalitesi sim'de ground truth'a karşı
   **ölçülür** (kaplama yüzdesi, sınır ihlali), varsayılmaz.
2. **Kesim aparatı misinalı biçme kafası** (bıçak değil). Kesim genişliği şasiye
   göre değişecek → `cut_width` **parametre**; şerit aralığı
   `cut_width × (1 − overlap)`. GPS hatası yüzünden `overlap` varsayılanı
   cömert tutulacak (sayı 3. aşamada ölçülerek seçilecek).
   ⚠️ Misina motoru **ikinci tehlikeli aktüatör**: tekerlek motorları gibi
   kendi güvenlik zinciri olmalı (E-stop keser, tampon/devrilmede durur, yalnızca
   görev sırasında döner). Ayrı bir iş, bu katmanın kapsamı dışında.
3. **Her şey tek bir saha dosyasında, WGS84 lat/lon olarak** (GeoJSON).
   Çizilen de, kaydedilen de, elle yazılan da aynı dosyaya gider.
4. ⚠️ **lat/lon → `map` dönüşümünün TEK yolu `navsat_transform`'un
   `/fromLLArray` servisi.** Robotun kendi GPS'ini `map`'e çeviren dönüşüm bu;
   saha geometrisi başka bir formülle (düz-dünya, kendi UTM'imiz) çevrilirse iki
   model olur — A6'nın ta kendisi. Ölçek: İstanbul'da UTM grid yakınsaması
   ~1.3°, 50 m'de ~1.1 m; şerit genişliğinden büyük.
5. ⚠️ **`/fromLL` dönüşüm hazır değilken HATA VERMİYOR.** robot_localization
   3.8.3'te servis geri çağrısı `false` döndürüyor ama rclcpp bunu hata olarak
   iletmiyor: `/fromLL` her koordinat için **(0, 0, 0)**, `/fromLLArray` **boş
   dizi** cevaplıyor (kaynak: `navsat_transform.cpp`, `fromLL()` →
   `throw "Invalid transform."` → yakalanıp `return false`). Bu yüzden
   `/fromLLArray` kullanılıyor ve **cevap uzunluğu istekle eşleşmezse hazır
   değil** sayılıyor. Tek noktalık `/fromLL` hiçbir yerde kullanılmaz.
6. **Survey haritası her zaman yayınlanır**, saha dosyası yoksa ya da boşsa da
   (A3c tuzak 1: harita gelmezse costmap hazır olmaz, her hedef abort).
   Saha dosyasında geometri varsa harita **yalnızca dönüşüm hazır olunca**
   yayınlanır — öncesinde `map` frame'i zaten yok (map→odom'u ekf_global,
   ekf_global'ın GPS girdisini navsat_transform üretiyor), yani "boş harita
   aralığı" diye bir pencere de yok.

## Saha dosyası (`site.geojson`)
GeoJSON `FeatureCollection`. ⚠️ GeoJSON koordinat sırası **[boylam, enlem]**
(lon, lat) — tersi değil. Leaflet/QGIS doğru yazar; elle yazarken klasik tuzak.

Her `Feature`'ın `properties.kind`'ı ne olduğunu söyler:

| `kind` | Geometri | Haritada | Ne için |
|---|---|---|---|
| `area` | Polygon (delikli olabilir) | — (serbest) | Görevin alanı: kaplama, devriye |
| `keepout` | Polygon | **dolu** | Girilmez bölge: çiçeklik, havuz, yol |
| `obstacle` | Point + `radius_m`, ya da Polygon | **dolu** | Survey edilmiş engel: ağaç, kaya |
| `station` | Point + `heading_deg` | istasyon gövdesi **dolu** | Şarj istasyonu |
| `route` | LineString | — | Kaydedilmiş/çizilmiş waypoint dizisi |
| `poi` | Point + `label` (+ `note`, `radius_m`) | yalnız `radius_m` varsa **dolu** | Etiketli nokta: kuyu, sınır taşı, direk… `goto` hedefi |

- `name` her feature'da zorunlu ve kendi `kind`'ı içinde eşsiz; görevler alanlara
  ve rotalara adla bağlanır.
- `station`: nokta **robotun yanaşmış hâldeki** `base_link` konumu (docks.yaml ile
  aynı anlam), `heading_deg` yanaşmış robotun baktığı **pusula yönü**
  (0 = kuzey, saat yönü). Öğret-kaydet'te robot istasyondayken kaydedilir.
  Gövde haritaya `station_body_offset` ileride, `station_body_radius`
  yarıçapında çizilir (sim'in `DockStation.stop_obstacle`'ıyla aynı geometri).
- Doğrulama gevşek değil: bilinmeyen `kind`, eksik `name`, kapanmamış halka,
  ≤ 0 yarıçap, aralık dışı enlem/boylam, birbirinden 5 km'den uzak geometri
  (büyük ihtimalle lat/lon yer değiştirmiş) → dosya **reddedilir**, yarım okunmaz.

## Mimari
```
Laptop tarayıcı (uydu haritası)        Pi
 ├ alan / yasak bölge / istasyon çiz ─► site.geojson
 ├ görev: kapla / devriye / rota / git ► planner (ROS'suz)       ─► waypoint'ler (map)
 ├ öğret-kaydet (teleop + "kaydet") ──► mission_runner ─► Nav2
 └ canlı konum, ilerleme, batarya ◄───   ├ battery_supervisor/state dinler: kesinti → yerini sakla → şarjdan sonra devam
                                         └ site_map_server: keepout + obstacle + station → /obstacle_map
```

| Tip | Ne yapar | Parametreler |
|---|---|---|
| `coverage` | Şerit şerit tarama (boustrophedon); keepout/obstacle delik sayılır | `cut_width`, `overlap`, `angle_deg`, `boundary_margin` |
| `patrol` | Çevre turu ya da alan içinde rastgele noktalar, tekrar | `mode`, `laps` (0 = süresiz), `dwell_s` |
| `route` | Kaydedilmiş/çizilmiş waypoint dizisi | `repeat` |
| `goto` | Tek nokta | — |
| `orchard_grid` | orchadOS grid taraması: ağaç sıralarının arasındaki koridorlar, iki yönde (kit gerekir) | `angle_deg`, `directions`, `outer`, `boundary_margin` |

- Görev tipi = "alan + parametreler → `map`'te yol" üreten saf bir fonksiyon.
- Kaplama planlayıcısı kendimiz (boustrophedon): robot diferansiyel sürüşlü,
  yerinde dönebiliyor, yani Fields2Cover'ın asıl gücü (dönüş eğrileri) burada
  işe yaramıyor. `opennav_coverage` Jazzy apt'de yok; Fields2Cover 2.1.1 var,
  arayüz sonradan takılabilecek şekilde kurulur.
- Arayüz: Pi'ın sunduğu web sayfası (Leaflet + çizim araçları). Laptopta ROS/DDS
  gerekmez, telefonda da açılır.

## Aşamalar
1. ✅ **Saha dosyası + `site_map_server` → `/obstacle_map`** (bu dal). Sahada
   Nav2'yi sessizce öldürecek açığı (gerçek robotta haritayı yayınlayan kimse
   yoktu) kapatır.
2. ✅ **Planlayıcı**: coverage, patrol, route, goto. ROS'suz, elle hesaplanmış
   testler (aşağıda).
3. **mission_runner** — 3a ✅ (yürütme, disk, şarjdan sonra devam, ölçüm);
   3b ✅ (istasyon sahadan), 3c ✅ (tampon temas haritası). Kapsam:
   yürütme, ilerlemeyi diske yazma, şarjdan sonra devam;
   istasyon pozunu docks.yaml yerine sahadan alma; **tampon temas haritası**
   (aşağıda). Sim'de uçtan uca: alan →
   düşük batarya → dock → devam. **Kaplama yüzdesi ve sınır ihlali** ground
   truth'tan, GPS gürültüsü açık/kapalı.
4. ✅ **Web arayüzü** (4a): çizim, görev formu, canlı durum; tespit edilen
   engelleri onaylama/etiketleme.
5. **Öğret-kaydet** (tasarım 2026-10-18, aşağıda "5. aşama"): 5a web teleop ✅,
   5b sınır/rota/istasyon/etiketli nokta kaydı ✅, 5c öğrenme modu kaydedici ✅
   (taklit ile öğrenme verisi, `docs/learning.md`), 5d dışa aktarma.

## 1. aşama: ne yapıldı, nasıl kullanılır
- **`robot_missions` paketi** (yeni): `site.py` (okuyucu + doğrulama),
  `occupancy.py` (şekil → hücre, sim'in `obstacle_map.py`'siyle aynı kurallar),
  `site_map.py` (hangi noktalar çevrilecek + şekilleri geri kurma, ROS'suz),
  `site_map_server.py` (düğüm).
- **`robot.launch.py`**: `site_map_server` varsayılan olarak koşar
  (`use_site_map:=true`), `site_file:=` boşsa tamamen serbest harita yayınlar.
  Sahada `deploy/robot.service` `site_file:=/home/enes/site.geojson` ile
  kalkar (deployment.md adım 8). ⚠️ `/obstacle_map`'in **tek** yayıncısı olmalı: sim'de `sim_node`
  yayınlıyor, o yüzden testler `use_site_map:=false` geçiyor (`conftest.py`
  `SITE_ARGS`); sahadan gelen bir site dosyasıyla sim koşmak için `sim_node`'a
  `publish_obstacle_map:=false`.
- `/diagnostics`'te `site_map_server: survey map`: WARN = navsat_transform
  bekleniyor, OK = harita yayınlandı (boyut, dolu hücre sayısı), ERROR =
  istasyon docks.yaml'la uyuşmuyor.
- **Ölçüldü** (`test_site_map_stack.py`, gerçek navsat_transform, GPS gezinmesi
  kapalı): pusulanın 8 yönünde 12 m'deki ağaçlar `map`'te sim_world
  konumlarından en çok **0.065 / 0.035 / 0.074 / 0.061 m** (4 koşu) sapıyor.
  `test_site_nav2.py`: lat/lon'la çizilmiş 6 m'lik yasak şerit → Nav2 etrafından
  dolanıyor (max |y| **4.09 m**, gövde merkezinin şeride en yakın geçişi
  **0.94 m**, yarıçap 0.4); karşıt test (şerit yok) düz çizgi.
- ⚠️ **Yolda bulunan sim hatası:** `sim_node`'un sahte GPS'i **base_link'in**
  konumunu bildiriyordu, antenin değil (direk base_link'in 0.15 m arkasında).
  navsat_transform olmayan bir ofseti çıkarıyordu → `map` ilk fix'teki yöne
  doğru 0.15 m kaymış, sonraki her fix robotla dönen 0.15 m hatalı. Aynı
  süpürme hatayla **0.105–0.182 m** okuyordu; eşik (0.12 m) bunun altında.
  Düzeltme: GPS anteni tf'ten okuyor (kamera montajı gibi).

## 2. aşama: planlayıcı (`planner.py`, `mission.py`)
Görev tanımı (JSON; web formu 4. aşamada bunu üretecek):
```json
{"type": "coverage", "area": "bahce", "params": {"overlap": 0.3, "angle_deg": 90}}
{"type": "patrol",   "area": "bahce", "params": {"mode": "random", "laps": 0}}
{"type": "route",    "route": "tur",  "params": {"repeat": 2, "back_and_forth": true}}
{"type": "goto",     "target": [29.0001, 41.0002], "params": {"heading_deg": 90}}
```
- **Görev tipleri kayıtlı** (`TASK_TYPES`): her tip neyin üstünde koştuğunu
  (alan / rota / nokta), parametrelerini (varsayılan, tip, sınır) ve planlayıcısını
  bildirir. Yeni tip = tek kayıt. ⚠️ **Bilinmeyen parametre hata:**
  `"overlab": 0.3` sessizce yutulsa görev varsayılanla koşar ve istendiği gibi
  koşmuş görünürdü.
- **Makine görevden ayrı:** `cut_width`, `robot_radius`, `obstacle_margin`
  `RobotSpec`'te (⚠️ `cut_width` 0.30 yer tutucu, B4'te ölçülecek). Görev bunları
  değiştiremez; şerit aralığı `cut_width × (1 − overlap)`.
- **Serbest bölge tek yerde:** alan `boundary_margin` kadar (varsayılan
  `cut_width/2`; köşeler kare kalsın diye mitre) daraltılır; keepout, engel ve
  istasyon gövdesi `robot_radius + obstacle_margin` büyütülüp çıkarılır. Her tip
  bunu kullanır — kendi "serbest" fikrini çizen bir planlayıcı Nav2'ye engelin
  şişirmesi içinde hedef verirdi.
- **Kaplama:** satırlar bölgenin minimum döndürülmüş dikdörtgeninin uzun
  kenarı boyunca (en az dönüş) ya da verilen pusula açısında; satırlar ortalı
  (iki kenar boşluğu eşit). Engelin böldüğü satırlar parçalanır, parçalar en
  yakın uçtan zincirlenir (dikdörtgende tam yılankavi). Sonda isteğe bağlı
  **kenar turu** (dış sınır + her deliğin çevresi).
- **Devriye:** bölgenin çevresi (saat yönü tersine, robota en yakın köşeden,
  kapalı) ya da tohumlu rastgele noktalar (ardışık noktalar `min_separation`
  ayrı). **Rota:** gidiş ya da gidiş-dönüş. `repeat`/`laps` = 0 → durdurulana kadar.
- Her waypoint `work` bayrağı taşır: varan bacak iş mi (biçme), geçiş mi.
  3. aşamada misina buna göre açılır, ilerleme iş bacaklarıyla sayılır.
- **Ölçülen (elle hesaplanan şekiller, ızgara örneklemesiyle):** 20 × 6 m alan
  12 farklı eğimde: merkez çizgisi bölgesinin %100'ü süpürülüyor. Üçgen çimde
  kenar turu kaplamayı **%95.7 → %99.9**'a çıkarıyor. Ağaçlı 10 × 10 m çim:
  %97.4 → %98.8 (kalan, ağacın etrafında robotun giremediği halka).
- ⚠️ **Yolda bulunan:** kenar turu için halkalar sadeleştiriliyor (her köşe bir
  Nav2 hedefi olur). Sadeleştirme deliğin halkasında kirişleri **engele doğru**
  kesiyor: 0.1 m toleransla robotun gövdesi ağaca 2 cm'e kadar yaklaşıyordu.
  Tolerans 0.02 m (`obstacle_margin` 0.1'in çok içinde); test bunu tutuyor.
- ⚠️ Kaplama ölçümünde shapely'nin birleşimi kenar paylaşan şeritleri float
  gürültüsüyle düşürüyordu (tamamını kaplayan planda 112.3 m²'nin 82.7'si).
  Ölçüm artık ızgara örneklemesi.

## 3a: `mission_runner` (yürütme, şarj dönüşü, ölçüm)
```
~/start (StartMission: görev JSON)   ~/pause ~/resume ~/abort (Trigger)   ~/status (JSON, latched)
battery_supervisor/state ──► NORMAL / RETURNING / ... / DOCKED_IDLE / SAFE_STOP
battery_supervisor/resume ◄── robot dolunca bir kez (undock)
navigate_to_pose ◄── devriye, rota, nokta, uzun geçişler        follow_path ◄── kaplama satırları (odom'da)
```
- **Kararlar ROS'suz** `runner_policy.py`'de (olay olay test), düğüm yapıştırıcı.
- ⚠️ **İptal edilen hedef asla kendiliğinden yeniden gönderilmez.** Supervisor
  eve dönmeden önce tüm görev hedeflerini iptal ediyor ve kendi staging hedefi
  aynı `navigate_to_pose` sunucusuna gidiyor — yeni hedef çalışanı *preempt*
  eder. "İptal → tekrar gönder" diyen bir runner şarja gidişi kaçırırdı.
  Supervisor'ın açıklamadığı bir iptal (3 sn) görevi PAUSED'a alır.
- Hedef yalnızca supervisor'ın son sözü NORMAL iken gönderilir. Robot dolunca
  (DOCKED_IDLE, CHARGING'de değil) runner supervisor'dan **bir kez** undock
  ister; NORMAL'e dönünce kesilen waypoint'ten devam eder.
- Ulaşılamayan waypoint 1 kez tekrar, sonra **atlanır** ve kaydedilir. ⚠️ Ama
  **üst üste 3 atlama görevi durdurur**: bu bir waypoint sorunu değil, Nav2
  sürmüyor demek. Gerçekten görüldü: Nav2 sunucularını henüz keşfetmemiş bir
  runner 23 waypoint'lik çimi **1 saniyede** "bitirdi" (hepsi atlandı, DONE).
  Artık sunucu 15 sn beklenir, sonra sayılır.
- **Disk:** her adımda `~/.robot/mission_state.json` (atomik yazım): görev,
  index, tur, atlananlar, turun planlandığı başlangıç (lat/lon, `/toLL` —
  `map` yeniden açılışta değişir, plan başlangıca bağlı). Yeniden açılışta
  görev **PAUSED** gelir — kimseye söylemeden kendiliğinden sürmeye başlayan bir
  robot kimsenin kazara alması gereken bir varsayılan değil. `~/resume` aynı
  başlangıçtan yeniden planlar ve kaydedilen index'ten devam eder.
- ⚠️ `/toLL` de dönüşüm hazır değilken (0, 0) döndürüyor — aynı tuzak.
- ⚠️ **tf hazır değil ≠ waypoint başarısız.** Yeni açılmış bir runner'ın tf
  tamponu boş: her hedef "frame does not exist" ile anında düşüyor, üç
  waypoint 20 ms'de atlanıp görev hiç kıpırdamadan PAUSED oluyordu (mission
  testlerinde iki kez, log yakalanana kadar sebebi bilinmedi). Artık tf de
  sunucular gibi 15 sn bekleniyor.
- **Biçme bayrağı** (`~/status` `work`) yalnızca bir satırın kendi
  `follow_path`'i koşarken açık — satıra gidişte (yaklaşma, birleşme) kapalı.
  Uzaktan satıra (dock dönüşü, atlanmış geçiş) önce `navigate_to_pose` (engel
  dolanır), sonra birleşme çizgisi. Düz çizgiyle dönüşte robot istasyondan
  çime 1.94 m çim dışında "biçiyordu" ve istasyon gövdesinin içinden geçerdi.

### Kaplama satırları neden `navigate_to_pose` ile sürülmüyor (ölçüldü)
4 × 3 m çim, 0.5 m kesim, ground truth (`test_mission_coverage.py`):

| tasarım | sessiz GPS | NEO-6M |
|---|---|---|
| `navigate_to_pose`, genel profil (1.0 m tolerans) | **%63.4**, 0.71 m dışarı | — |
| `navigate_to_pose`, 0.15 m tolerans | %90.9–92.7, 0.00 m | ❌ bir satır sonunu **15 dk** kovaladı |
| `follow_path` satırları, tüm çime tek `map→odom` | %90.0, 0.36 m (satırlar ~15° eğik) | %56–58 |
| `follow_path`, **chain** (varsayılan) | **%95.0–96.2, 0.00 m** | %18.6 / %69.5 |
| `follow_path`, leg (her satır yeni `map→odom`) | %97.4, 0.77 m (birleşme çizgisinden önce) | %44.9–47.8, 3.6–4.7 m dışarı |

- **Genel profil**: 1 m tolerans her satır sonundan bir metre önce "varıyor",
  0.4 m'lik satır geçişi ise robot kıpırdamadan toleransın içinde.
- **Sıkı tolerans `map`'te**: bt_navigator hedefi `map`'te sabitliyor ve GPS
  gezinmesi `map`'i robotun altında 0.15 m'den fazla oynatıyor → hedef hep
  kayıyor.
- Bu yüzden **satır = controller_server'a doğrudan `follow_path`**: satırın
  başından sonuna düz bir çizgi, gönderildiği an `odom`'a çevrilir
  (FollowRow + precise_goal_checker, nav2.yaml). `odom` sıçramaz; GPS
  düzeltmesi iki satır arasına düşer, satırın içine değil. Satır başına uzak
  geçişler `navigate_to_pose` ile (engel dolanır), ardından her zaman hassas
  bir **birleşme** çizgisi — gevşek hedefin bıraktığı yerden değil, satırın
  çizildiği yerden başlansın diye (birleşme yokken 0.77 m dışarı kesiyordu).
- **chain:** her waypoint = bir öncekinin `odom` hedefi + plandaki adım,
  `map→odom`'un **o anki yaw'ıyla** döndürülmüş. Desen kendi geometrisini
  korur (satırlar tam bir aralık ayrı), sadece yön `map`'ten (manyetometre)
  gelir — `odom`'un yalnız-jiro yaw'ı jiro bias'ıyla kayıyor (tek snapshot
  200 sn'de satırları ~15° eğdi). GPS konumu her (yeniden) başlangıçta **bir
  kez** girer.
- ⚠️ **NEO-6M'in bedeli (karar 1), açıkça:** chain'de satırlar birbirine
  doğru, ama bütün desen görev başladığında GPS `map`'i nereye koyduysa oraya
  düşüyor; 4 × 3 m'lik bir çimde o kayma çimin çoğu (%18.6 ile %69.5 arası,
  şansa bağlı). leg daha istikrarlı ama hiçbir zaman iyi değil ve metrelerce
  dışarı kesiyor. Büyük alanlarda kayma sadece kenar şeritlerini götürür —
  ama hassas kaplama bu GPS'le mümkün değil; büyük alan ölçümü yapılmadı.
- `supervisor` artık `follow_path`'i de iptal ediyor (`MISSION_ACTIONS`):
  doğrudan controller'a giden bir satır eve dönüşte biçilmeye devam ederdi.
- ⚠️ İki goal checker olunca **boş `goal_checker_id` FollowPath'i düşürüyor**
  (controller_server.cpp); stok BT'ler boş bırakıyor. `robot_bringup/
  behavior_trees/` stok ağaçların kopyaları + checker adı, bt_navigator
  varsayılanları onlara bakıyor. `test_nav2_profiles.py` kuralları tutuyor.

## 3b: ev = sahanın istasyonu
- Sahada `kind: station` adı supervisor'ın `dock_id`'si (varsayılan `home`)
  olan bir istasyon varsa, **ev oradan gelir**: lat/lon → `/fromLLArray` (survey
  haritasındaki istasyon gövdesiyle aynı dönüşüm), `docks.yaml`'ın `map` pozu
  **yok sayılır**. Sebep: `map`'in orijini ilk GPS fix'i, yani docks.yaml'daki
  sabit poz ancak robot istasyonda — o yöne bakarak — açılırsa doğru.
- Dönüşüm hazır olana kadar ev bilinmez; o arada LOW gelirse staging adımı
  "home is not known yet" ile düşer → SAFE_STOP (zaten `map` yokken robot
  eve gidemezdi). `/diagnostics`'te `home: site | docks.yaml`.
- `DockRobot` artık **pozla** (`use_dock_id: false`, `dock_pose`) — docking
  server'ın kendi veritabanı çalışma anında dönüştürülen pozu bilemez.
  docks.yaml yalnızca dock tipi ve sahasız çalışma için kalıyor.
- `site_map_server` artık iki pozu karşılaştırmıyor; sahada istasyon yokken
  docks.yaml'da varsa **WARN**: o istasyon survey haritasında çizili değil
  (çizilmemiş istasyona robot çarpıyordu — `test_docking_sweep`).
- **Kabul testi** (`test_mission_dock.py`, sessiz GPS): kaplama görevi → batarya
  LOW → supervisor satırı iptal eder, **sahanın istasyonuna** gider (docks.yaml
  hâlâ orijinde, robot orada başlamadı) → yanaşır, şarj, FULL → mission_runner
  undock ister → kaldığı yerden devam → DONE.
- ⚠️ **Yolda bulunan (gerçek robotu da etkilerdi):** SoC tahmincisi FULL'ü
  yalnızca sayılan SoC < 1.0 iken bildiriyordu. Coulomb sayımı şarj
  incelmeden 1.0'a dayanmışsa (kapasite düşük girilmiş, INA228 yüksek okuyor —
  `capacity_ah` hâlâ yer tutucu) FULL **hiç** gelmiyor, supervisor CHARGING'de
  sonsuza kadar bekliyor, robot istasyondan **hiç** ayrılmıyordu. İlk koşu 20 dk
  şarjda kaldı. Artık bekleme süresi ilk aşıldığında bir kez bildiriliyor.

## 3c: tampon temas haritası (yapıldı)
```
tampon basıldı ─► ESP32 ileriyi keser ─► site_map_server: temas noktası (base_link + 0.45 m ileri)
   ─► /obstacle_map'e hemen (0.25 m daire) + diske lat/lon (`detected_obstacles.json`, /toLL)
   ─► ~/detected (JSON) ─► mission_runner: satırlar tespitlerin etrafından kesilir,
                            yeni planlar da onları engel sayar
```
- **Siteye yazılmaz**: tampona köpek, top, ayak da basar; onay/etiket 4. aşamada.
- Yeniden açılışta tespitler lat/lon'dan geri çevrilip haritaya çizilir.
- Bir basış ancak bilinen bir tespitin **dairesinin içine** düşerse aynı temas
  sayılır. ⚠️ Önce 0.5 m içindeki her basış birleştiriliyordu: 0.4 m'lik kaya
  yakın kenarında tek bir 0.25 m daire olarak kaldı, robot ortasına **27 kez**
  çarptı (her yeni basış eski dairenin içinde kayboldu).
- ⚠️ Çarpan robot, tespit çizildiği an onun şişirmesinin **içinde** duruyor:
  her düz çizgi "collision ahead", `navigate_to_pose` letal alandan plan
  yapamıyor; behavior_server'ın `backup`'ı da kendi izini çarpışma sayıp 30 ms'de
  5 kez düştü. Çözüm: runner önündeki tespitten temizlenecek kadar **düz geri**
  sürer — `cmd_vel_nav` üstünden (kapı, twist_mux kilidi, deadman hâlâ geçerli),
  0.1 m/s, yalnız az önce geçtiği zeminde; firmware'in tampon vetosu geri
  hareketi zaten hiç kesmiyor.
- Durdurulan satır robotun bulunduğu yerden devam eder (satırın başından değil).
- Geri çekilme yalnızca robot tespite **değerken** (robot yarıçapı + 15 cm).
  ⚠️ Önce satırların geniş boşluğu kullanılıyordu: çimin kenarını biçen, tespite
  bir metre uzaktaki robot her bacaktan önce geri gitti, kenar turu üç kez
  üst üste düşüp görev durdu (CI, PR #16).
- Tespitlerin etrafında `robot_radius + obstacle_margin + detection_margin
  (0.3)` boşluk. Daha dar iken satır uçları costmap'in inscribed bölgesine düştü,
  RPP satırları reddetti (3 satır atlandı).
- **Ölçülen** (`test_mission_rock.py`, sessiz GPS, 4 × 3 m çimde survey edilmemiş
  0.2 m kaya, 3 koşu): **0 çarpışma** (sim tamponu temastan 3 cm önce basıyor),
  1–2 tespit (merkezden 0.17–0.55 m — temas noktası, robotun o anki ~0.35 m'ye
  varan konum hatasıyla), hiç atlama yok, **%75–80** kesim (kayasız
  %95–96: küçük bir kaya ~1 m yarıçapında çim götürüyor; gerçek boyutu bir insan
  etiketleyince — 4. aşama — geri gelir).
- Sim'de tampon artık engellerden basılabiliyor (`bumper_from_obstacles`,
  varsayılan kapalı; yalnızca ön ±60°, istasyon gövdesi hariç — gerçek tamponun
  istasyona değip değmeyeceği SP6 sorusu).

## 4. aşama: web arayüzü (`web_ui`, `web_api.py`, `web/`)
Laptoptan (ya da telefondan): **`http://<robot>:8080/`** — tarayıcı yeter, ROS
gerekmez. Uydu görüntüsü için laptopun internete çıkması lazım (Esri World
Imagery; "Harita" katmanı OpenStreetMap).
- **Saha** sekmesi: tür seç (Alan, Girilmez, Engel, İstasyon, Rota), haritada
  çiz; bir şekle tıkla → ad, yarıçap (engel), yanaşma yönü (istasyon, pusula °);
  köşeleri sürükle. **Sahayı kaydet** → robot kendi okuyucusuyla doğrular
  (bozuksa reddedilir, dosya değişmez), eski hâli `site.geojson.bak`, sonra
  `site_map_server` ve `battery_supervisor` dosyayı yeniden okur (`~/reload`,
  `~/reload_site`). Supervisor eve dönüş/yanaşma sırasında yeniden yüklemeyi
  reddeder (staging bir yere, dock başka yere gitmesin). İlk istasyon adı
  `home` — supervisor'ın yanaştığı istasyon o.
- **Görev** sekmesi: form `TASK_TYPES`'tan üretiliyor (yeni görev tipi = sayfada
  kendiliğinden yeni seçenek). Başlat / Duraklat / Devam / İptal; durum canlı.
- **Tespitler** sekmesi: tamponun buldukları; **Onayla** (ad + gerçek yarıçap) →
  sahaya kalıcı `obstacle` olarak girer ve tespitlerden çıkar — fazladan boşluk
  kalkar, kaybedilen çim geri gelir; **Sil** → unutulur.
- Canlı: robot konumu `/gps/filtered`'dan, yönü `map→base_link`'ten (pusula),
  görev durumu, supervisor, batarya; saniyede bir.
- ⚠️ **Giriş/şifre YOK.** Robotun ağındaki herkes görev başlatabilir. Robotu
  kontrol etmediğin ağlara bağlama. `use_web:=false` ile kapanır.
- Doğrulama: `test_web_api.py` (18 test, gerçek HTTP, sahte robot),
  `test_web_stack.py` (gerçek yığın: konum/yön doğru, sayfadan çizilen yasak
  bölge `/obstacle_map`'te). Tarayıcıda (headless Chromium) elle de denendi:
  çizim → kaydet → robotun kendi okuyucusu kabul etti, JS hatası yok.

## Kamera: tespit fotoğrafı ve canlı görüntü
- **Tespit fotoğrafı:** tampon basılınca `site_map_server` kameranın son
  karesini (≤ 2 sn eski) JPEG olarak tespitle birlikte saklar
  (`detected_images/` tespit dosyasının yanında). Tespitler sekmesinde onay
  kutusunun üstünde görünür — "taş mı, köpek mi" sorusunun cevabı. Fotoğraf
  hata verirse tespit yine kaydedilir (fotoğraf engeli asla kaybettirmez).
  Tespit silinince/onaylanınca fotoğraf da silinir.
- **Canlı görüntü:** sayfadaki 📷 düğmesi → `/api/camera/stream` (MJPEG). `web_ui`
  kameraya **yalnızca biri izlerken** abone olur ve ≤ 5 Hz kodlar; kutu
  kapanınca akış kesilir (unutulan sekme 10 dk sonra kendiliğinden).
- Ham `sensor_msgs/Image` okunuyor (`camera/image_raw`, rgb8/bgr8/rgba8/bgra8/
  mono8), JPEG'e burada çevriliyor — image_transport'un compressed eklentisi
  kurulu değil.
- Robotta kamera `use_camera:=true` ile açılır. ⚠️ Pi'da Ubuntu libcamera'nın
  Pi Camera V2'yi tanıdığı hâlâ doğrulanmadı.
- **Simülatörde** (`sim_camera.py`): kinematik dünyanın render'ı yok, o yüzden
  ucuz bir ışın izleyici — çim (dama), gök, engeller gri silindir; poz
  URDF'ten (tf), görüş alanı Pi Camera V2. Yalnızca **görüntü hattını**
  (fotoğraf, canlı görüntü) denemek için; hiçbir görüntü algoritması buna göre
  ayarlanamaz. `camera_rate_hz` (varsayılan 0 = kapalı), demo 5 Hz açar.
  Gazebo kamerayı destekliyor (Sensors sistemi + ros_gz_bridge), ama render
  motoru (Ogre2) ister; bu container ve CI'da GPU yok, ve kurulumumuzda Gazebo
  yalnızca fizik için. Gerçek render'lı bir Gazebo kamerası, `track_marker_node`'u
  (AprilTag) ilk kez piksel üzerinde sınamak için ayrı bir iş olabilir.

## Simülatörde elle denemek (`scripts/sim_demo.sh`)
```bash
./scripts/sim_demo.sh                 # sonra tarayıcıda http://localhost:8080/
./scripts/sim_demo.sh --quiet-gps     # NEO-6M gezinmesi olmadan
./scripts/sim_demo.sh --rock 9,0      # başlangıcın 9 m doğusunda survey edilmemiş taş
```
Simülatör + Pi'daki `robot.launch.py`'nin aynısı (Nav2, supervisor, site_map_server,
mission_runner, web_ui). Robot Yıldız Parkı'nda (`--lat/--lon` ile değişir)
doğuya bakarak başlar; sayfada yanına alan çiz → kaydet → Görev → Başlat.
Saha `~/.robot/sim_site.geojson`'da kalır. Demo bataryası 200 Ah (stok 4.4 Ah
~3.5 saatte LOW → CRITICAL → SAFE_STOP oluyordu; istasyon simüle edilmiyor).

Bu demoyla elle denerken bulunanlar (ikisi de düzeltildi):
- ⚠️ **Henüz kaydedilmemiş `site_file` açılışta iki düğümü düşürüyordu**
  (site_map_server, battery_supervisor: FileNotFoundError) → survey haritası
  yok, Nav2 her hedefi reddeder. Artık olmayan dosya = boş saha.
- ⚠️ **Yandan sıkışan robot görevi sonsuza kadar askıda bıraktı** (3.5 saat).
  Ön tampon yandan temasta basmıyor, tekerlekler dönüyor → odometri
  "ilerliyorum", GPS geri çekiyor, Nav2'nin ilerleme denetçisi bu çekişmeyi
  ilerleme sanıyor. Gerçek sıkışma tespiti hâlâ açık (A3c tuzak 3); altına ağ:
  her waypoint'e **süre bütçesi** (60 sn + 10 sn/m), aşan bacak iptal →
  başarısız sayılır (tekrar, atla, üst üste 3'te PAUSED). Aynı senaryo
  ağdan sonra: DONE, atlama yok, iki tespit, 380 sn.
- ⚠️ **Sayfa hiç açılmadı (2026-10-17): ölü yığınların DDS dosyaları.**
  Öldürülen (SIGKILL) ROS süreçleri `/dev/shm/fastrtps_*` dosyalarını geride
  bırakıyor; ~1800 tanesi birikince her yeni düğüm `rcl_node_init`'te
  **sessizce** takılıyor (Fast DDS ölü portları tek tek zaman aşımıyla
  yokluyor). Nav2 "active" dedi ama web_ui, mission_runner, site_map_server ve
  batarya düğümleri `Node.__init__`'i geçemedi → :8080 cevap vermedi, logda tek
  satır yok. Temizlikten sonra aynı yığın sayfayı 15 sn'de açtı.
  `scripts/dds_shm_clean.sh` artık `sim_demo.sh` ve `ci.sh` başında koşuyor:
  hiçbir süreç bu dosyaları kullanmıyorsa hepsini siler, kullanan varsa yalnız
  `fastdds shm clean` (canlı katılımcılarınkine dokunmaz).

## Robotun kendi tespit ettiği engeller (2026-10-16, kullanıcı onayı)
Bugünkü donanımda menzil sensörü yok (handoff karar 8): survey edilmemiş bir
taşı robot ancak **tamponla değince** fark ediyor, Nav2 de sıkışmayı göremiyor
(A3c tuzak 3). Kamera tek başına mesafe ölçemiyor; hazır nesne tanıma
modellerinde (COCO) "ağaç" ve "taş" sınıfı yok. Plan:

1. **Temas haritası (3. aşama, `mission_runner` ile):** tampon her tetiklendiğinde
   temas noktası (robotun `map`'teki kendi tahmini + tamponun base_link'teki
   yeri) "tespit edilen engel" olarak kaydedilir ve **canlı haritaya hemen**
   girer — aynı görevde robot aynı taşa ikinci kez gitmez. Kayıt diske yazılır,
   saha dosyasına **kendiliğinden girmez**. Aynı sinyal sıkışma tespitine de
   girdi: tampon tetikli ama tekerlek odometrisi "ilerliyorum" diyor.
2. **İnsan onayı ve etiket (4. aşama, web arayüzü):** tespit edilen noktalar
   "onay bekleyen" olarak görünür; kullanıcı "ağaç, 0.4 m" der → saha dosyasına
   kalıcı `obstacle` olarak geçer, ya da reddeder. Robot "burada bir şey var"
   der, **ne olduğunu insan söyler** — otomatik sınıflandırma hedef değil.
3. **Gerçek algılama ertelendi:** menzil sensörü kararı ilk saha denemelerinden
   sonra (çim boyu ve taş yüksekliği sahada görülünce). Kullanıcı ileride
   **derinlik kamerasını** (OAK-D Lite sınıfı) değerlendirecek. Not: 2D LiDAR'ın
   çim biçen robotta tuzağı — alçak monte edilirse uzun çimi engel sanar, yüksek
   monte edilirse alçak taşı görmez; derinlik kamerası ikisini ayırabilir.
   Hangisi gelirse gelsin Nav2'nin `obstacle_layer`'ına girer, temas haritası
   yedek olarak kalır.

⚠️ Bedel: temas haritası öğrenmek için önce **çarpmayı** gerektirir. Yavaş hız
ve misinalı aparatla kabul edilebilir; bıçakla olmazdı.

## 5. aşama: öğret-kaydet (tasarım, 2026-10-18)
Kullanıcı istekleri: sahada robotu sayfadan sürerek **sınır, rota, istasyon ve
etiketli özel nokta** kaydetmek; ayrıca **öğrenme modu** — operatör "şu görevi
yapacağız" deyince robotun tüm durumu ve sensörleri ileride bir taklit ile
öğrenme (IL) algoritmasını eğitmek için kaydedilsin. 5c/5d'nin tasarımı
`docs/learning.md`'de; burada 5a ve 5b.

Dilimler, sırayla (her biri ayrı PR, yığınsız):
| dilim | ne | neden bu sırada |
|---|---|---|
| **5a** | Sayfadan teleop | 5b ve 5c'nin ikisi de buna dayanıyor; motor komut yolunda olduğu için önce ve tek başına |
| **5b** | İz/nokta kaydı → saha dosyası; `poi` türü | |
| **5c** | Bölüm kaydedici (MCAP) + sayfa kontrolleri | 5a'dan sonra 5b ile paralel gidebilir |
| **5d** | MCAP → eğitim formatı (laptopta, çevrimdışı) | algoritma seçilince |

### ✅ 5a: sayfadan teleop (2026-10-18)
Sayfada **Sür** sekmesi: sürüklenen top (dokunmatikte de) ya da ok tuşları /
WASD, hız sürgüsü (%10–100, tavanın oranı). Kod: `teleop.py` (kapı, ROS'suz),
`web_api.py` (`/api/teleop*`), `web_ui.py` (20 Hz yayın), `web/drive.js`.
- Tarayıcı sürüş modundayken **10 Hz** `POST /api/teleop` yollar (çubuk
  bırakılmışsa da: sıfır). `web_ui` `/cmd_vel_teleop`'a 20 Hz yayınlar; twist_mux
  önceliği 100 → Nav2'yi ezer. Batarya kilidi (öncelik 50) yalnız Nav2'yi
  maskeler, teleop'u değil (twist_mux.yaml): bitik bataryalı robot elle eve
  sürülebilir.
- **WebSocket değil, düz HTTP:** sunucu stdlib `http.server`; WebSocket ya yeni
  bağımlılık ya elle çerçeveleme ister. Güvenliği taşıyan şey taşıma değil,
  sunucu tarafındaki **ölü adam** — iki yolda da aynı.
- **Ölü adam (sunucuda, saat `web_ui`'da):**
  | son komuttan beri | `web_ui` ne yayınlar |
  |---|---|
  | < `deadman_s` (0.3 s) | komut (kırpılmış) |
  | 0.3 s – `lease_s` (2 s) | **sıfır** — bağlantı hıçkırığında robot hemen durur, köprünün 0.5 s'sine kalmaz |
  | > `lease_s` | **hiçbir şey**, kira düşer → mux Nav2'ye döner |
  Altındaki zincir aynen duruyor: mux zaman aşımı 0.5 s, köprü `cmd_timeout`
  0.5 s, ESP32 watchdog 200 ms, E-stop, tampon vetosu.
- **Hız tavanı sunucuda:** `max_linear` 0.6 m/s, `max_angular` 1.0 rad/s
  (köprünün 1.0 / 1.5'inin altında). Tarayıcının yolladığı sayı ±1'lik oran; m/s
  değil — sayfa ne yollarsa yollasın tavanı aşamaz. NaN/sonsuz/yanlış tip → 400.
- **Kira (tek sürücü):** giriş yok, iki sekme aynı anda süremesin. `POST
  /api/teleop/acquire` bir jeton verir; komut jetonsuz/yanlış jetonla → 409.
  Kira `lease_s` boyunca komut gelmezse kendiliğinden düşer (kapanan sekme
  robotu kilitlemez). Başkası sürerken alma isteği reddedilir.
- **Görev sırasında sürmek serbest** (öğrenme modunun "müdahale" verisi bu,
  learning.md). Mux zaten teleop'u öne alıyor; 20 sn'den uzun tutarsan Nav2'nin
  ilerleme denetçisi hedefi düşürür, mission_runner bunu başarısız bacak sayar.
  Elle uzun süreceksen önce görevi **duraklat**.
- `web_ui` `teleop/state` (String JSON: kira var mı, aktif mi, komut) yayınlar —
  bölüm kaydında "o an kim sürüyordu" sorusunun cevabı.
- Sayfa sekme gizlenince sürüşü bırakır: gizli sekmenin zamanlayıcısı ~1 Hz'e
  düşer, robot komut ile ölü adam arasında sarsılırdı.
- **Ölçülen** (`test_web_stack.py`, gerçek mux + köprü + kinematik dünya, 3
  koşu): yarım çubuk 3 sn → `/cmd_vel` tam 0.30 m/s, robot 0.86–0.88 m düz;
  sayfa susunca ilk sıfır **0.32 s**'de (köprünün 0.5 s'si değil, bizim 0.3 s),
  robot **0.12 m**'de duruyor; kira bitince `/cmd_vel_teleop` susuyor. Tam
  hızda (0.6 m/s) kopan Wi-Fi'ın bedeli bunun yaklaşık iki katı.
  Headless Chromium'da da sürüldü (tuş, top, ikinci sekme reddi, JS hatası yok).
- Testler: `test_teleop.py` (kapı, adım adım saat), `test_web_api.py` (HTTP).

### 5a-ek: Bluetooth kumanda (2026-11-20)
Bahçede envanter taraması elle: operatör robotun yanında yürür, **VR-PARK**
BLE kumandayla sürer (web teleop'a **ek** bir giriş; kayıt işi telefonda).
Tam tasarım ve gerekçeler:
`docs/superpowers/specs/2026-11-20-bluetooth-kumanda-design.md`. Pi kurulumu:
`docs/deployment.md` Adım 10. Varsayılan kapalı (`use_joystick:=true`).

**Kurallar (özet):**
- Kumanda `@+D` fare modunda; yalnız `REL_X/REL_Y` sürer (başka olay sürmez).
  Çubuğun yalnız **işareti** kullanılır: orantı yok, sabit hız (kademeli).
- Canlılık = son `REL` olayının yaşı: `deadman_s` (0,25 s) dolunca **sıfır**,
  `release_s` (2 s) sonra susar → mux web'e/Nav2'ye döner. Linux'un "bağlantı
  kopuk" bilgisine güvenilmez (BLE supervision timeout 6 s).
- `DISARMED` başlar; arka tetik (`BTN_SIDE`) tıklaması etkinleştirir/kapatır.
  Kopuş, 60 s `REL` yokluğu veya pil < %25 → kendiliğinden `DISARMED`;
  çubuk itiliyken etkinleştirme reddedilir; kapanırken önce 2 s sıfır.
- Pil (BlueZ) her bağlanışta **hemen**, sonra 30 s'de bir okunur (kumandayı
  kapat-aç düşük pil reddini atlatmasın). Okunamazsa sürüş serbest, rozette
  `pil ?` uyarısı.
- Kademeler 0,2 / 0,4 / 0,6 m/s (dönüş 0,4 / 0,7 / 1,0 rad/s), her etkinleştirmede
  en düşük; geri en çok 0,2 m/s.
- `/cmd_vel_joy` → twist_mux `joystick` (öncelik **110**, web 100'ün üstünde);
  `/cmd_vel`'e doğrudan yazmaz, alt katmanlar (köprü 0,5 s, ESP32 200 ms, E-stop,
  tampon) aynen geçerli.
- Öğrenme verisinde kumanda sürüşü **insan sürüşü**dür (`action_source` = `joystick`).

**Tuşlar:** arka tetik = etkinleştir/kapat. Hız +/− tuşları **henüz atanmadı**
(`robot_bringup/config/joystick.yaml`: `speed_up_button` / `speed_down_button`
boş; saha kontrol listesi madde 1). Başlıkta 🎮 rozeti: bağlı / etkin / kademe / pil.

**Ölçülen (gerçek kumanda, kullanıcının bilgisayarı, 2026-11-20):**
| Ölçülen | Değer | Sonuç |
|---|---|---|
| BLE supervision timeout | **6000 ms** | Linux kopuşu 3–10 s geç fark eder → güvenlik buna dayanamaz |
| `@+D` fare modu, çubuk itili | `REL_Y = -17` her **~30 ms**, en uzun aralık 37 ms; yarım/tam itiş aynı | Orantı yok; kumandanın düzenli akışı canlılık kanıtı |
| `@+B` müzik modu | `KEY_PREVIOUSSONG` + `value 2` | Kernel otomatik tekrarı kopuşta da sürer — elendi |
| `@+C` yön tuşu modu | `ABS_HAT0X/Y`, yalnız değişimde | Sabitken akış yok — elendi |
| Arka tetik (`@+D`) | `BTN_SIDE` 1 → 30 ms sonra 0 | Tıklama; ölü adam tuşu olamaz |
| Uyku | ~5–10 dk dokunulmazsa | Bağlantı düşer → robot durur; uyandırınca yeniden etkinleştir |

**Ölçülen (simülatör yığını, `test_joystick_stack.py`, gerçek mux + köprü + kinematik dünya, en düşük kademe 0,2 m/s):**
3 sn'de 0,576 m; çubuk susunca `/cmd_vel`'de ilk sıfır **0,263 s**; robot
**0,072 m** süzülüyor. Tam kademe (0,6 m/s) için gerçek durma mesafesi **ölçülmedi**.
⚠️ Bilinen aralıklı: `test_disconnect_mid_drive_stops_and_reconnect_needs_rearm`
içindeki "kopuştan 0,15 s içinde sıfır" assert'i 14 koşuda 1 kez düştü (soğuk
başlangıç, yeniden üretilemedi; hata mesajı artık zaman çizelgesi basıyor).

**Bilinen davranış:** fare modunda "çubuk ortada" ile "6 s'den kısa kopuş"
ayırt edilemez; Linux cihazı silmezse düğüm `ARMED` kalır ve çubuk hâlâ itiliyorsa
robot yeniden yürür (arada ölü adam durdurmuştur). Sahada gözlenecek.
Pil açısından bu durum güvenli tarafta: Linux cihazı geç silse (ya da hiç
silmese) bile BlueZ'in `Battery1`'i düşürmesiyle başarısız olan **periyodik**
okuma "bilinmiyor" yazmaz, kapı son bilinen pili tutar (bilinen-düşük pil
kopuşla "bilinmiyor, izinli"ye dönmez). "Bilinmiyor" yalnız bağlanma sonrası
3 deneme de başarısızsa yazılır.

**Saha kontrol listesi** (Pi, kumanda eşleşmiş, `use_joystick:=true`):
- [ ] 1. Fare modunda `A B C D` ve iki tetiğin `evtest` kodlarını ölç →
  `joystick.yaml` `speed_up_button` / `speed_down_button`.
- [ ] 2. Kumandayı kapat-aç → hâlâ `@+D` mi? Uykudan uyanınca?
- [ ] 3. Tekerlekler havada: etkinleştir, ileri sür; kumandayı **kapat** →
  tekerlek ≤ 0,25 s + köprü içinde duruyor mu?
- [ ] 4. Yerde, en yüksek kademe (0,6 m/s): kumandayı kapat; ayrıca menzil
  dışına yürü → durma mesafesini ölç (hedef < 0,25 m).
- [ ] 5. Wi-Fi açıkken menzil (Pi 4'te BT ile aynı çip).
- [ ] 6. Pil `%25` altında etkinleştirme reddi (rozette görünür).
- [ ] 7. Kumanda **uykuya** düşsün (ya da kapat-aç): robot duruyor mu,
  rozet "bağlı değil" mi? Uyanınca çubuk itilince robot **kıpırdamamalı** —
  arka tetikle yeniden etkinleştirme gerekir.
- [ ] 8. Bilinen davranışı gözle (kısa radyo boşluğu, yukarıda): etkin + çubuk
  itiliyken kumandayı bir an menzil dışına / gövde arkasına al → ölü adam
  durduruyor mu, bağlantı Linux cihazı silmeden dönünce robot yeniden yürüyor
  mu? Gördüğünü buraya yaz.
- [ ] 9. Her saha gününden önce kumandaya **taze pil** tak (rozette pil %;
  `pil ?` görünürse pil okunamıyor demektir, düşük pil reddi çalışmaz).
- [ ] 10. `/proc/bus/input/devices`'ta kumandanın adı `joystick.yaml`
  `device_name` (`VR-PARK`) ile birebir aynı mı? `Uniq=` satırı
  `~/robot.env`'deki `MARABA_JOYSTICK_MAC` ile aynı mı
  (`ros2 param get /joystick_teleop device_mac`)? Tüm tuşlar (`BTN_SIDE`,
  hız tuşları) `REL` gösteren **aynı** `event` düğümünde mi (`evtest` ile)?
  Değilse o tuşlar yok sayılır — düğüm yalnız `REL`'li düğümü okur.

### ✅ 5b: sınır, rota, istasyon, etiketli nokta (2026-10-18)
"Sür" sekmesinin altında **Öğret**: iz (alan / girilmez / rota) başlat → sür →
"Köşe bırak" (isteğe bağlı) → Bitir; nokta (istasyon / etiketli nokta / engel)
→ dur → Ölç (N sn). Çıkan şekil sahaya **aday** olarak eklenir, adı verilir,
düzeltilir, mevcut "Sahayı kaydet" yolundan geçer (robotun okuyucusu doğrular;
karar 3). Kod: `teach.py` (ROS'suz), `web_api.py` `/api/teach/*`, `web_ui.py`
(besleme + `/toLL`), `web/drive.js`.

- ⚠️⚠️ **İz, GPS örnekleri DEĞİL — tasarım ölçümle değişti.** İlk sürüm
  `/gps/filtered` örneklerini kaydediyordu. Sessiz GPS'te kusursuzdu (0.055 m),
  ama sim'in NEO-6M gezinmesiyle 6 × 4 m'lik kare **kendini kesti**, noktalar
  1–2 m zikzak çizdi, başı ile sonu 3 m ayrıydı — kullanılamaz.
  `/gps/filtered` = map→odom (GPS, zıplıyor) ∘ odom→base_link (pürüzsüz).
  Artık **şekil `odom`'da** kaydediliyor (tekerlek + IMU), **yer** kayıt boyunca
  **ortalanan map→odom** ile veriliyor, lat/lon'a `/toLL` çeviriyor (karar 4).
  Ortalama gürültüyü alır, kaymayı almaz (karar 1): alan **tek parça** olarak
  birkaç metre kayık olabilir, buruşmaz. Sayfa kayıt boyunca GPS'in ne kadar
  gezindiğini (`anchor_wander_m`) gösterir.
- Köşe artık ortalama almıyor, anında sabitleniyor (odom'da titreşim yok);
  sadeleştirme (Douglas–Peucker, 0.3 m) sabit köşeyi silemez. İz robotun
  durduğu yerde biter, son aralıklı örnekte değil.
- Reddedilen iz (kendini kesen, < 1 m² alan, < 3 köşe) kayda devam eder.
- **Noktalar** `/gps/filtered` ortalaması (durağan robotta map→odom zaten tek).
  İstasyon yönü `map→base_link`'ten pusulaya (`compass_from_yaw`, tam tur
  test edildi); 359.96° yuvarlanınca 360 olup saha okuyucusunca
  reddediliyordu — `% 360`.
- **`poi`:** etiket serbest metin + öneri listesi (sınır taşı, kuyu, direk,
  musluk, vana, kapı, ağaç), not; `radius_m` verilirse `site.py` onu
  `circle_obstacles`'a da koyar → harita ve kaplama planlayıcısı değişmeden
  dolanır. `goto` formunda hedef listesi: noktalar + istasyonlar (ya da haritaya
  tıkla).
- ⚠️ **Kilitlenme bulundu:** `finish()` `/toLL`'u Teacher kilidini tutarken
  çağırıyordu; servis cevabını teslim edecek yürütücü iş parçacığı aynı kilide
  takılıyordu → her bitiş zaman aşımıyla "navsat cannot convert". Çeviri
  kilidin dışında; regresyon testi var.
- Sayfa koordinatları 8 ondalıkla yazıyor (Leaflet varsayılanı 6 ≈ 10 cm
  yuvarlıyordu — çizilenler dahil).

**Ölçülen** (`test_web_stack.py`, gerçek yığın, ground truth'a karşı robot
6 × 4 m kare sürüldü, 2'şer koşu):
| GPS | yola uzaklık | **şekil** (merkezler hizalı) | kayma | istasyon konum / yön |
|---|---|---|---|---|
| sessiz | 0.12 m | 0.10 m | 0.03 m | 0.01 m / 0.8° |
| NEO-6M | 1.4–2.7 m | **0.11 m** | 1.4–2.7 m | 0.9–1.3 m / 0.7–0.8° |
Alan sürülenden ~%3 küçük (23.1 vs 23.8 m²; köşe kesme + sadeleştirme).
Pusula, yerinde tam turda 45°'lik adımlarla, her adımda durup ground truth'a
karşı süpürüldü: en kötü **1.65°**. (İlk sürüm dönerken ölçüyordu; yüklü
makinede 11° okudu — hata değil, tf + HTTP gecikmesiydi.) Tarayıcıda da uçtan uca: iz → aday rota, nokta → etiket
"kuyu" + yarıçap → kaydet → robot kabul etti, `goto` listesinde çıktı.

## ⚠️ Patinaj sonrası alan dışında biçme (2026-10-18 → sıkışma tespiti 2026-10-24)
CI'da `test_mission_rock` düştü; uçuş kaydı (CI_BAG) asıl şeyi gösterdi:
**robot alanın 3 m dışında şerit biçti.** Taşa dayanan robotun tekerlekleri
döndü, kendisi dönmedi; tekerlek odometrisi olmayan hareketi bildirdi, EKF
`map`'i doğru tutmak için map→odom'u savurdu (0.2, 0.7, −14°) → (8.5, 3.5,
200°), `mission_runner` şeritleri `odom`'da sürdüğü için (3a kararı) bayat
hedefi sürdü; `anchor: chain` sonraki şeritleri de ondan türetti. Gerçekte bir
taşa dayanıp patinaj yapan tekerlek aynısını yapar.

1. **Sim (düzeltildi, #28 + #29):** temastaki robotun dönüşü reddediliyordu.
   Artık yalnız engelin içine giren ÖTELEME reddediliyor, dönüş her zaman
   uygulanıyor; `test_mission_rock` 20 ms'lik kenarları değil temasları sayıyor.
2. **Robot: `jam.py` + `jam_monitor` + `mission_runner` (2026-10-24).**
   Tekerleklerin yalan söylediğini, tekerlek OLMAYAN bir şeyle karşılaştırarak
   anlar:
   - **dönüş:** tekerlek yön hızı ile ham jiroskop ≥ 1 s boyunca 0.3 rad/s'den
     fazla ayrışırsa (ekf_local ikisini birden kaynaştırdığı için odom'un
     yönünü bozan tam bu). CI olayının kendisi; **1 s**'de yakalanır.
   - **duraksama:** 3 s'lik pencerede tekerleklerin hız VEKTÖRÜ (odom
     yönüyle) ortalaması ≥ 0.15 m/s iken GPS'in **Doppler hızı** (`gps/vel`,
     NEO-6M VTG — `nmea_serial_driver`'ın `vel`'i) vektör ortalaması bunun
     %35'inden azsa, ≥ 2 s sürerse. Ham alıcı bilerek: `/gps/filtered`
     EKF'tir, denetlenen tekerlek odometrisini zaten içerir. Vektör ortalama:
     pencere bir dönüşü kapsarsa iki taraf da aynı şekilde sıfıra iner.
   - **tepki:** bacak iptal, robot durur, odom zinciri `map`'ten yeniden
     başlar, bacak başarısız sayılır (tekrar, sonra atla). **İleri yönlü
     duraksama tamponun kaçırdığı bir temastır:** `site_map_server` onu
     tampon basması gibi kaydeder (robotun önüne tespit) → runner geri
     çekilir, şeritler etrafından kesilir. ⚠️ Bu olmadan (CI, 2026-10-24)
     runner bacakları taşa geri yolladı; robot dayalı kaldığı için yeni
     sıkışma olayı doğmadı, her bacak 90 s'lik bütçesini tüketti.
   - **Ölçülen (sentetik, `test_jam.py` + 6.5 sa'lik tarama):** Doppler
     gürültüsü 0.1 m/s/eksen (sim `gps_vel_noise_sigma`, datasheet), 4 m'lik
     ileri-geri şeritler + yerinde dönüş + yay: **0 alarm**; gerçek duraksama
     5 Hz'de **≤ 4.8 s**, fabrika 1 Hz'inde ≤ 9 s'de yakalanır; %30 patinaj
     duraksama sayılmaz.
     ⚠️ **İlk sürüm (#31) tekerlek mesafesini GPS KONUM yer değiştirmesiyle**
     (10 s pencere, uçlarda 2 s ortalama) karşılaştırıyordu. Sentetik testteki
     gezinme yavaş bir sinüstü; sim'in gerçek modeli (OU 2 m / 60 s) 8 s'de
     eksen başına ~1 m kayar — robotun gittiği kadar. #33'ün CI'ında dürüst bir
     şeritte alarm verdi (`wheels 2.00 m, GPS 0.23 m in 8 s`); OU ile ölçüldü:
     pencere büyütmek kötüleştirdi (4 m şeritte pencere dönüşü kapsıyor). Doppler
     hızı konumun gezinmesini taşımaz. Daha önceki ilk tasarım (6 s pencere,
     tüm pencerenin tekerlek mesafesi) tohum başına 37–73 kez alarm vermişti.
   - Kabul (sim, `ci.sh mission`): `test_mission_jam.py` — şeridin üstünde,
     **tamponun görmediği** bir taş (`bumper_from_obstacles:=false`; tampon
     kenarının altında kalan taş, kök): ölçülen 2 sıkışma (tekerlek 2.1 m /
     GPS 0.05 m), 2 şerit atlandı, görev DONE, **taşma 0.00 m**, %75.9;
     sıkışma tespite dönünce: **1 sıkışma, 0 atlama, %82.4 / %77.5, 0 m**.
     Kaplama testleri sessiz ve NEO-6M'le **sıfır** sıkışma olayı.
     ⚠️ İlk test taşı şeride YANDAN koymuştu (tamponun ±60°'si dışında):
     yuvarlak robotta o bant ~8 cm, şerit taşa 0.59 m'den geçiyordu (temas
     0.60) — CI'da robot hiç değmedi. Önden temas kesin; onu sıkışma yapan
     tamponun yokluğu.

Denenip **geri alınan** (tekrar denenmesin): "map→odom bacak sırasında
1 m / 15°'den fazla oynarsa bacağı yenile". Durup bekleyen sürüm
manyetometresiz yığında sonsuza kadar bekledi (yön ancak hareketle
yakınsıyor); durmadan yeniden demirleyen sürüm NEO-6M'le **273 kez**
tetiklendi. Gürültülü GPS'te map→odom'un oynaması normal: tek başına
bozulma sinyali değil. Alan çiti de değil: robotun `map` tahmini GPS hatası
kadar kayık, çit payı 2–5 m olmak zorunda.

## `orchard_grid`: kitle bahçe taraması (K2, 2026-10-26; `docs/kit-soketi.md`)
- **Ağaçlar sahada `poi`, etiket `ağaç`, `radius_m` ile** (orchadOS envanteri bu
  şekilde dışa aktarır; adı ağaç kodu, örn. `S5-12a`). Zaten engel sayılıyorlar;
  planlayıcı ayrıca yerlerini okuyor. `kuyu` gibi başka poi'ler ağaç değil.
- **Koridorlar** (`planner.orchard_grid`): ağaç koordinatları sıra yönüne
  izdüşürülüp kümeleniyor; koridor iki komşu sıranın tam ortasında, `outer`
  ile en dış sıraların da dışında (kenar ağaçları dört yönden görülsün diye).
  `directions: both` aynısını dik yönde de yapıyor. Sıra yönü verilmezse
  ağaçlardan bulunuyor: dış zarfın dikdörtgeni ilk tahmin, sonra ±10°
  içinde ağaçların en iyi hizalandığı açı (yarım metre kaymış tek bir ağaç
  zarfı bir derece eğiyor; 100 m'lik koridorda bu 1,7 m).
- **Kit ister** (`requires: gnss_rtk, cam360`): kit yoksa, eksikse ya da robot
  henüz kitin GPS'inde değilse başlatılmıyor. Kitte kamera kontrolü
  (`cam360_ctrl`) varsa runner kaydı görev sürüşe geçince başlatıyor, DONE /
  FAILED / abort'ta durduruyor; arada duraklama ve şarj dönüşü boyunca kayıt
  sürüyor (tek dosya). Kamera kendiliğinden durursa (ısınma, kart dolu) görev
  duraklıyor ve kamera, insan devam diyene kadar yeniden başlatılmıyor.
- ⚠️⚠️ **Ölçülen (`test_orchard_stack.py`): RTK'da bile odom'a çapalı satır
  eğri gidiyor.** 16 m'lik koridorların sonu çizgiden **0,8–1 m** sapıyordu.
  Sebep konum değil yön: satır `odom`'da açık çevrim sürülüyor ve `map→odom`'un
  yaw'ı pusuladan geliyor; simde ~3° hata var (manyetometre kalıntısı + UTM
  grid yakınsaması ~1,3°, karar 4). Hiçbir konum düzeltmesi açık çevrim bir
  satırın içine giremez. **Düzeltme:** kitin GPS'i **RTK fixed** iken hassas
  bacaklar doğrudan `map`'te sürülüyor (`rtk_rows_in_map`, varsayılan açık;
  `map` artık gezinmiyor). Ölçülen: koridordan sapma p95 **0,095 m** (en kötü
  0,24, dönüşlerde), 6 ağacın hepsi dört yönden geçildi, hiç temas yok.
  Bu biçme için de geçerli: RTK fixed varken kaplama satırları da `map`'te.
- ✅ **Düzeltme (2026-10-26): sebep pusula değil GYRO'ydu.** İz yeniden
  incelenince sapma mesafeyle doğrusal değil **karesiyle** büyüyordu: odom'un
  yaw'ı entegre gyro, kalan sapması (sim 0,1°/s) odom'u dünyaya göre
  döndürüyor, odom'da düz çizgi yerde bir yay oluyor (0,5·bias/v·L²; izden
  0,09°/s çıkıyor). `map`'in yönü ile konumları ise uyumlu: ±1°, sabit kayma
  yok (`test_map_heading.py`; navsat_transform UTM yakınsamasını kendisi
  düzeltiyor). Artık odom'daki satırlar **`max_leg_m` (4 m) parçalarla**
  sürülüyor; her parçadan önce satır, map→odom yaw'ının (pusula) satır
  başından beri ne kadar döndüğü kadar çevriliyor, ve yeniden yönlenen satır
  sonu "chain"in bir sonraki satırı kurduğu nokta oluyor (bu olmadan sonraki
  satır 1 m kayıyordu). Aynı satırın sonraki parçası robotun olduğu yerden,
  misina açık devam ediyor (önce bir geçiş "join"i vardı; misina kapalı
  kaldığı için her parça arasında şerit kalıyordu: CI'da kaya çiminde %68,7,
  sıkışma çiminde 0,38 m taşma). Ölçülen (`test_mission_long_rows.py`, 18 m çim,
  sessiz GPS, üç koşu): satır çizgisinden sapma p95 **0,86–1,26 m → 0,35–0,49 m**. Yalnız `max_leg_m`'den uzun satırlar yeniden yönleniyor: kısa satırlarda da yapınca kaya çimi (4 m satırlar) CI'da %77–78'den %69'a düştü — kayanın etrafından dolanırken map→odom'un dönüşü satırın ikinci parçasını çeviriyordu. Kalan: pusulanın
  kendi ±1°'si ve parça başına birkaç cm. Gerçek MPU6050'nin kayması sahada
  ölçülecek.
- Kamera senkronu için ayrı bir "yalpalama" manevrası yok: grid taramada her
  koridor sonunda yerinde 90–180° dönüşler var, jiroskop ile IMU arasındaki
  ortak işaret için yeterince güçlü.

## Filo ajanı (orchadOS) (`robot_fleet_agent`, 2026-12)
orchadOS'un operasyonu bir parsel için "Robota gönder" deyince sipariş robota
gelir: saha dosyası + `coverage` görevi. `fleet_agent` düğümü onu burada
çalıştırır, durumu, izi ve sonucu geri gönderir. Protokol (`orchados.robot/1`)
ve test vektörleri orchadOS'ta (`docs/arayuzler.md` "Robot görev protokolü");
maraba'daki kopyası `ros2/src/robot_fleet_agent/protocol/v1/`. Açmak:
`robot.launch.py use_fleet_agent:=true` ve `~/robot.env` (`docs/deployment.md`
Adım 11).

```
orchadOS ◄─ RPC (robot_*) ── fleet-link iş parçacığı ◄── outbox (~/.robot/fleet/outbox)
   │  canlı kanal: instant_action, order_available (en iyi gayret)
   ▼
AgentPolicy (ROS'suz, agent_policy.py) ◄─ mission_runner/status, battery_supervisor/state,
   │                                       /gps/filtered, /diagnostics, 1 Hz
   ▼  fleet-calls iş parçacığı, sırayla
site_file değişimi ─► site_map_server/reload + battery_supervisor/reload_site
   ─► harita çizildi ─► mission_runner/start · pause · resume · abort
```

- **Sipariş:** `mission_runner` boş değilse (`IDLE`/`DONE`/`FAILED` değil)
  sipariş `busy` ile reddedilir. Runner yalnız supervisor `NORMAL`'dayken
  görev başlatır; supervisor'ın öteki fazlarında:
  - `DOCKED_IDLE` (robot istasyonda, dolu): ajan siparişi alır (`received`),
    `battery_supervisor/resume` ile robotu istasyondan çıkarır ve supervisor
    `NORMAL` olunca aşağıdaki kuruluma geçer; saha dosyasına ancak o zaman
    dokunur. `order_ack` yine görev başlayınca gider. `resume` reddedilir ya
    da cevap gelmezse, supervisor `SAFE_STOP`'a geçerse ya da `undock_timeout_s`
    (90 sn) içinde `NORMAL` olmazsa sipariş `undock_failed` ile reddedilir.
  - `CHARGING` (şarj sürüyor): `charging` ile reddedilir. Robotun ne zaman
    çalışacağını orchadOS planlar; robot yalnız yapamadığını ve, `/battery`
    izin veriyorsa, ne zaman hazır olacağını söyler (`ready_at`, aşağıda).
  - Öteki her faz (`UNDOCKING` dahil: bir insanın `resume`'u robotu zaten
    çıkarıyor, ikinci bir çıkış olmaz): `busy`.
  - `docked` gerekçesi artık üretilmez (eski ajanlar için orchadOS'ta çevirisi
    kalır).

  Kurulum: ajan saha dosyasını yedekler (`~/.robot/fleet/site.before.geojson`),
  siparişin sahasını yazar, web sayfasının yaptığı iki yenilemeyi çağırır, yeni
  haritanın çizilmesini bekler (`map_timeout_s`, 30 sn) ve görevi başlatır.
  Herhangi bir adım başarısızsa eski saha geri konur ve sipariş gerekçesiyle
  reddedilir (`site_invalid`, `reload_failed`, `map_timeout`,
  `start_refused`).
- ⚠️ **İstasyondan kendi çıkardığı robotu tarlada boşta bırakmaz.** Ajanın
  çıkardığı robotun siparişi sonradan reddedilirse (kurulum hatası, iptal,
  ajanın yeniden açılması dahil) ajan eski sahanın yenilemesinden sonra
  `battery_supervisor/return_home`'u çağırır. Supervisor bunu yalnız
  `NORMAL`'da kabul eder: çıkış sürüyorsa (`UNDOCKING`) `NORMAL`'ı bekler;
  robot istasyondaysa ya da `SAFE_STOP`'taysa (insan çözer) çağırmaz.
  Supervisor `NORMAL`'dan çıkana kadar yeni sipariş almaz. Biten görevden
  sonra eve dönüş henüz yok.
  ⚠️ `resume` siparişinden uzun yaşayabilir: sipariş ve `abort` aynı sorguda
  gelirse, `abort` supervisor `UNDOCKING` demeden gelirse ya da `resume`
  `call_timeout_s` içinde cevaplanmayıp geç kabul edilirse sipariş robot
  daha istasyondayken reddedilir, ama robot yine çıkar. Bu yüzden ajan
  `resume`'dan sonra `undock_timeout_s` (90 sn) boyunca, elinde sipariş
  yokken gördüğü bir `UNDOCKING`'i ya da siparişi gittikten sonra kabul
  edilen bir `resume`'u kendi çıkışı sayar ve robotu çıkış bitince eve
  gönderir. Bu süreden sonraki bir `UNDOCKING` bir insanınkidir, ona
  karışmaz. Hiç tutmayan bir `resume` robotu meşgul bırakmaz: sonraki
  sipariş alınır.
  Ajan çıkış sırasında yeniden açılırsa robotu supervisor `NORMAL` olunca
  eve gönderir. Pi'ın tamamı (elektrik kesintisi) bu arada yeniden açılırsa
  supervisor `NORMAL` ile başlar; dolu ve istasyonda duran robot akım
  çekmediği için `NORMAL`'da kalabilir. O zaman ajan istasyondaki robotu
  "eve" gönderir: robot hazırlık noktasına çıkıp yeniden yanaşır. Zararsız,
  yalnız boşa bir tur.
- **Saha dosyası sipariş süresince ajanındır.** Sipariş bitince (`done`,
  `failed`, `aborted`, ret) yedek geri konur ve yeniden yüklenir. Supervisor eve
  dönerken ya da yanaşırken yenilemeyi reddeder; ajan uygun bir fazda yeniden
  dener ve o geçene kadar yeni sipariş almaz.
- ⚠️ **"Harita hazır" = sitenin çizildiği an, `OK` değil.** Ajan
  `/diagnostics`'te `site_map_server: survey map` durumunun `published`
  değeri `True` olan ve kendi yenilemesinin cevabından **sonra** damgalanmış
  ilk mesajı bekler. Seviye `WARN` olabilir: `docks.yaml`'da istasyon varken
  sahada yoksa `site_map_server` uyarır, orchadOS sahalarında (v1) istasyon
  yok, robot evini `docks.yaml`'dan alır. Yenilemeden önceki bir `OK`
  sayılmaz: `site_map_server` yeni harita çıkana kadar eski durumunu
  yayınlamaya devam eder.
  `site_map_server`'ın **kendi** yenilemesi "evet" demediyse (ör. servisi
  1 sn içinde bulunamadı ve atlandı) hiçbir mesaj sayılmaz: sipariş
  `map_timeout` ile reddedilir. Yoksa eski bahçenin haritası "yayınlandı"
  görünür ve görev onun üstünde başlardı.
- ⚠️ **Cevapsız bir başlatma önce iptal edilir.** `mission_runner/start`
  `call_timeout_s` içinde cevap vermezse ajan `mission_runner/abort` çağırır,
  cevabını bekler, sonra siparişi `start_refused` ile reddeder. Geç kabul
  edilen bir başlatma, eski saha geri konduktan sonra izlenmeyen bir görev
  olurdu.
- **Yerel denetim kalır.** Pi'ın sayfası ve kumanda açık. Sipariş sürerken
  yerel duraklatma/sürdürme yalnız durum olarak gider; yerel iptal siparişi
  `aborted` (`local_abort`) yapar.
- **Başlatma tutunmazsa sipariş asılı kalmaz.** `mission_runner` `PLANNING`'i
  başlatmanın içinde, cevaptan önce yayınlar; ajan başlatma sürerken gördüğü
  çalışma durumunu sayar, runner'ın kabul ettiği bir `abort`'u da (runner
  yalnız üstünde çalıştığı görevi iptal eder). Runner çalışırken hiç
  görülmeden 10 sn boş (`IDLE`/`DONE`/`FAILED`) kalırsa sipariş `failed`
  (`not_started: …`) ile kapanır.
- ⚠️ **Ajan kendiliğinden sürdürmez.** Robot görev ortasında yeniden açılırsa
  `mission_runner` görevi `PAUSED` getirir (3a); ajan siparişi diskten
  (`~/.robot/fleet/agent.json`) bilir, `paused` bildirir ve operatörün
  `resume`'unu bekler. Robot ulaşılamazken gönderilmiş eski bir `resume`
  o operatör değildir: `robot_fetch_order` bekleyen her komutu, ne kadar eski
  olursa olsun, verir. Bu yüzden yeniden açılıştan sonraki ilk sorgu bitene
  kadar canlı kanaldan ya da o sorguda gelen her yeni `resume` `ok=false`,
  `agent_restarted` ile cevaplanır; `pause` ve `abort` uygulanır. İlk
  sorgudan sonra gelen `resume` olağan biçimde uygulanır.
- **İstasyondan çıkış sürerken** gelen `abort` siparişi `cancelled` ile
  reddeder; görev hiç başlamaz, robot (çıkış bitince) eve gönderilir.
  `pause` ve `resume` görevin başlamasını bekler (kurulumdaki gibi). Ajan
  çıkış sırasında yeniden açılırsa çıkışı sürdürmez: sipariş
  `agent_restarted` ile reddedilir, robot eve gönderilir.
- **Planlayıcının akşam duraklatması** (`pause`, `reason` `planner_evening`;
  orchadOS filo planlayıcısı çok günlük işi çalışma saati bitince gönderir):
  ajan önce runner'ı duraklatır, duraklama cevaplanınca (runner zaten
  `PAUSED` idiyse de) `battery_supervisor/return_home`'u çağırır. Robot eve
  döner, yanaşır, şarj olur ve **görevi kendiliğinden sürdürmez**: ⚠️ sıra
  önemli. Runner `RUNNING` iken supervisor `NORMAL`'dan çıkarsa runner
  `WAITING_DOCK`'a geçer ve şarj dolunca istasyondan kendisi çıkıp devam eder
  (düşük batarya dönüşü böyle çalışır); `PAUSED` runner istasyonda hiçbir şey
  yapmaz. Bu yüzden supervisor'da değişiklik yok. Supervisor `NORMAL`
  değilse (zaten dönüyor, istasyonda, `SAFE_STOP`) `return_home` çağrılmaz;
  `UNDOCKING`'deyse `NORMAL`'ı bekler. Çalışan runner duraklatmayı
  reddederse robot eve gönderilmez. Dönüş sırasında gelen `abort` siparişi
  kapatır, robot dönmeye devam eder.
- **Planlayıcının sabah sürdürmesi** (`resume`, `reason` `planner_morning`):
  robot istasyondaysa (`DOCKED_IDLE`, ya da hâlâ `CHARGING`: planlayıcı
  karar verdi) önce siparişteki gibi istasyondan çıkar
  (`battery_supervisor/resume`, önce diske yazılır) ve runner'ın `resume`'u
  ancak supervisor `NORMAL` olunca çağrılır. `resume` reddedilirse,
  supervisor `SAFE_STOP`'a geçerse ya da `undock_timeout_s` (90 sn) içinde
  `NORMAL` olmazsa komut `ok=false`, `undock_failed` ile cevaplanır, görev
  duraklamış kalır (orchadOS ops'a gösterir); çıkış ortasında yakalanan
  robot eve gönderilir. Çıkış sürerken gelen `abort` siparişi kapatır
  (`resume` `cancelled`), robot eve gönderilir. İstasyonda değilse olağan
  `resume`'dur. `reason`'sız `resume` eskisi gibi doğrudan runner'a gider
  (dolu robotu runner kendisi çıkarır). Başka ya da bilinmeyen `reason`
  yok sayılır.
- Bu ikisinin ortasında ajan yeniden açılırsa kural aynıdır: yarım komut
  `agent_restarted` ile cevaplanır, hiçbir şey sürdürülmez; robot yalnız
  supervisor `NORMAL` olunca eve gönderilir (`agent.json`'da
  `evening_home`, `morning_undock`).
- **`charging` reddinde `ready_at`:** son 60 sn'deki `/battery`'den iki
  tahminin uzunu: eksik yük / şarj akımı (`(capacity − charge) / current`,
  akım 0,05 A'nın üstündeyse) ve `(1 − SoC) × full_charge_min` (90 dk,
  MARABA-I'in orchadOS'taki `charge_min`'i). Akım tahmini sabit akım
  bölgesini sayar, sondaki yavaş dolumu saymaz; bu yüzden uzun olan alınır.
  Okuma yoksa alan gönderilmez. orchadOS robotu `ready_at` + 10 dk'ya kadar
  iş dışı sayar. ⚠️ Gerçek pakette doğrulanmadı (B4).
- **Komutlar** (`pause`, `resume`, `abort`) canlı kanaldan hemen, kanal yoksa
  bir sonraki sorguda (`poll_s`, 15 sn) gelir; sonucu `action_result` olur.
  `order_id`'si o anki sipariş olmayan bir komut ancak **komut geldikten sonra
  başlamış** bir sorgu da onu göstermezse `not_current_order` ile cevaplanır;
  zaten sürmekte olan olağan sorgu sayılmaz (sorgulara kuşak numarası verilir).
- **Bağlantı yokken** durum geçişleri, iz parçaları ve sonuç diskte
  (`outbox/`) bekler, bağlantı gelince sırayla gider. Yalnız sunucunun mesajın
  kendisini reddettiği hatalar kesindir: `22023` (geçersiz), `P0001` (yanlış
  durum), `P0002` (bulunamadı); mesaj loglanıp atılır. Öteki her hata —
  ağ, 5xx, `42501` (robot devre dışı), `PGRST202`/404 (PostgREST şemayı
  yeniden yüklerken fonksiyon bulunamadı), başka 4xx — geçişi orada durdurur,
  mesajı tutar ve geri çekilmeyle (1 sn'den 60 sn'ye) yeniden dener.
- **Canlı kanal** düşünce 1 sn'den 30 sn'ye geri çekilerek yeniden bağlanır;
  geri çekilme yalnız en az 30 sn bağlı kalmış bir oturumdan sonra sıfırlanır
  (katılımı kabul edip hemen düşüren bir sunucu her saniye bağlantı ve sorgu
  almasın).
- **Ajan düşerse** `robot.launch.py` onu 5 sn sonra yeniden başlatır
  (`respawn`); siparişini diskten bilir ve sürdürmez.
- **Disk yazılamazsa** (`agent.json`), ondan sonra gelecek saha yazma, görev
  başlatma, istasyondan çıkış (`battery_supervisor/resume`) ya da `resume`
  yapılmaz, başarısız sayılır (sipariş reddedilir, komut `ok=false`): niyeti
  diskte olmayan bir hareket yeniden açılışta bilinmezdi. ⚠️ `abort`, `pause`
  ve `return_home` her zaman uygulanır: dolu disk robotu biçmeye devam
  ettirmemeli, tarlada da bırakmamalı; çökerse geri yüklenen sipariş runner'ı
  `IDLE` (`local_abort`) ya da `PAUSED` görür.
- **İz:** `/gps/filtered`'dan saniyede bir nokta, `work` `mission_runner`'ın
  durumundan; 60 noktada ya da 60 sn'de bir parça. `fix` hep `gps`:
  `navsat_transform`'un çıktısı alıcının fix türünü (RTK mı) taşımıyor.
- **Saat:** ajan sistem saati eşitlenmeden başlamaz (`wait_clock_sync`).

Parametreler: `site_file`, `work_width_m` (0,30; `order_ack`'te merkeze
gider, kapsama hesabı bununla yapılır), `state_dir` (`~/.robot/fleet`),
`poll_s` (15), `live` (true), `map_timeout_s` (30), `undock_timeout_s` (90),
`full_charge_min` (90; `ready_at` tahmini), `robot_id` (boşsa
`ORCHADOS_ROBOT_ID`), `call_timeout_s` (10), `wait_clock_sync` (true).

Ölçülen (`test_fleet_agent_stack.py`, sahte merkez aynı süreçte, canlı kanal
kapalı, `poll_s` 5, sessiz GPS, 4 × 3 m çim):
- sipariş → `done`: **206 / 207 sn** (iki koşu) (saha yazma + iki yenileme + harita ~1 sn),
  4 iz parçası, 221 nokta (178'i `work`), `work` noktalarının hiçbiri çimin
  dışında değil; saha dosyası sonunda öncekine döndü;
- `pause` komutu → runner `PAUSED` ve `action_result` ok: **3,9 / 4,2 sn**
  (sorgu aralığı 5 sn; varsayılan 15 sn'de en fazla ~16 sn);
- robot yeniden açılınca (ajan + runner birlikte öldürülüp kaldırıldı):
  `paused` ajan kalktıktan **2,2 / 6,5 sn** sonra bildirildi, runner 30 sn boyunca
  `PAUSED` kaldı, ajan hiçbir şey sürdürmedi;
- istasyonda dolu bekleyen robot (`test_order_on_the_dock_undocks_then_runs_to_done`;
  istasyon başlangıç noktasında, çim batıda, 1 Ah paket): supervisor
  `CHARGING` → `DOCKED_IDLE` → `UNDOCKING` → `NORMAL`, siparişten **14 / 14 sn**
  sonra istasyondan çıkmış (`NORMAL`), **222 / 224 sn** sonra `done` (iki
  koşu, 2026-12-03); tek `order_ack` (kabul), 226 / 228 nokta (180'i `work`),
  hiçbiri çimin dışında değil.


### Kamera: fotoğraf, kendiliğinden fotoğraf, canlı görüntü (2026-12)

Sözleşme: orchadOS `docs/arayuzler.md` "Robot görev protokolü" › "Kamera";
tasarım orchadOS `docs/superpowers/specs/2026-12-04-filo-haritasi-design.md` §5.
Görüntüler yalnız orchadOS'un özel kovasına (`robot-snapshots`) gider, org'un
operasyonu ve saha ekibi görür; hiçbir LLM'e gitmez. **Kamera işi görev
döngüsünü hiçbir zaman bekletmez ya da durdurmaz:** düğümün geri çağrıları
yalnız son kareyi saklar ya da iş kuyruğa koyar (kuyruk doluysa istek
`too_soon`); kararlar kendi kilidinde (`camera_policy.py`), çekme/yükleme
`fleet-camera`, canlı görüntü `fleet-video` iş parçacığında. Ajan görevi
yine kendiliğinden sürdürmez.

- **`state.camera`** her durumda (`camera:=true`, varsayılan): `front` (ön
  kameradan, `camera_topic` = `camera/image_raw`, son 12 sn'de kare geldi mi),
  `pano360` (`kit/camera/status` `connected`), `live` (`front` ve aiortc kurulu,
  `video:=true`). Eski orchadOS alanı yok sayar.
- **Bayat kare canlı sayılmaz** (`front_frames.py`): her karenin geliş zamanı
  tutulur; 2 sn'den (`FRONT_MAX_AGE_S`) eski kare yok sayılır. Canlı görüntü
  o arada siyah kare gönderir, fotoğraf `camera_unavailable` ile reddedilir;
  `state.camera`'nın `front`/`live`'ı ancak 12 sn'lik (`FRONT_OUTAGE_S`) bir
  kesintide düşer (kısa boşlukta düğmeler gidip gelmesin). Fotoğrafın
  `taken_at`'i karenin geliş zamanıdır (360°'de çekimin istendiği an),
  yüklemenin bittiği an değil.
- **Ham görüntü aboneliği yalnız gerektiğinde** (`front_frames.py`): `camera/image_raw`
  ağırdır (her ileti Python'da açılır). Abonelik kendi geri çağrı grubunda
  (görev, durum, tik ve servis cevapları hiçbir zaman bir karenin arkasında
  beklemez), derinlik 1, ve yalnız şu durumlarda açıktır: canlı oturum (teklif
  gelince, sonra aldığı her kareyle uzar), fotoğraf isteği (işçi taze kareyi
  en çok 3 sn bekler), yoksa `state.camera` için 5 sn'de bir yoklama (ilk
  kare gelince ya da 3 sn sonra kapanır). Geri çağrı yalnız iletiyi ve geliş
  zamanını saklar; dönüştürme yok.
- **Fotoğraf isteği** (`camera_request`, canlı kanaldan ya da
  `robot_fetch_order`'ın `camera_requests`'inden; `request_id` başına bir kez):
  ön kamera son kareyi JPEG yapar (`robot_missions/camera.py`; 512 KB'ı aşarsa
  daha düşük kaliteyle yeniden), 360° `kit_camera/photo` servisini çağırır.
  JPEG robotun kendi hesabıyla `robot-snapshots/<snapshot_prefix><sha256>.jpg`'e
  yüklenir (`snapshot_prefix` fetch cevabından; aynı nesne varsa başarı sayılır;
  3 deneme), sonra `snapshot` kutuya (`robot_report_snapshot`). Başarısızlık
  kutuya `camera_result`: `camera_unavailable` (kamera yok ya da kare yok),
  `camera_busy` (360° kamera kayıtta), `too_soon` (aynı türde çekim sürüyor ya
  da kuyruk dolu), `upload_failed`.
- **Kendiliğinden fotoğraf** (ön kamera varken): ajanın uygulamadığı bir
  duraklatmayla `paused`'a geçiş (son 60 sn'de ajanın `pause`'u yoksa: engel,
  takılma) → `self_paused`; `errors`'ta yeni kod ya da `failed`'a geçiş →
  `error`. Gerekçe başına 2 dakikada en çok bir. (Ajan bugün `errors`'u boş
  gönderir; pratikte `failed` geçişi çalışır.)
- **Canlı görüntü** (`video.py`, aiortc **isteğe bağlı**: `pip install "aiortc>=1.9,<1.18"`;
  yoksa `live: false` ve teklife `bye`): tarayıcının `offer`'ı gelince
  `robot-video` `ice` ile ICE sunucuları ve oturumun bitişi alınır, ön kamera
  640×360, en çok 15 kare/sn, VP8 (aiortc'nin libvpx'i, 500 kbit/sn'den başlar,
  **en çok 600 kbit/sn**: aiortc hedefi tarayıcının REMB tahminine, 1,5 Mbit/sn'ye
  kadar yükseltir; `install_bitrate_cap` aiortc'nin VP8 kodlayıcısını bu tavanı
  aşmayan bir alt sınıfla değiştirir; bu yüzden aiortc sürümü 1.9–1.17'ye sabit)
  yalnız gönderen bir iz olarak verilir, tam cevap (`answer`, adaylar içinde)
  robotun kanalına yayınlanır. Aynı anda tek oturum (yeni teklif eskisini
  `replaced` ile kapatır). Teklifler sırayla kurulur: hızlı ikinci teklif
  birincinin kurulmasını bekler, sonra onu kapatır (arkada açık bağlantı
  kalmaz); kurulum sırasında gelen `bye` oturumu bitirir (cevap gönderilmez),
  sırası gelmemiş bir teklifin `bye`'ı o teklifi hiç kurdurmaz; teklif
  uygulanmadan gelen ICE adayları saklanıp sonra eklenir.
  Oturum biter: tarayıcının `bye`'ı, `expires_at`
  (her 30 sn `ice` yeniden sorulur: uzatma ve kaçan kapanış böyle öğrenilir),
  30 sn'de bağlantı kurulamazsa `no_connection` (`bye` gönderilir). İşlemci
  yetişmezse kareler gecikir, kare hızı düşer; görev etkilenmez. Hiçbir şey
  kaydedilmez.
- **360° fotoğraf:** shim protokolüne `photo` (`{"dir"}` → `{"file"}`; kayıtta
  `camera_busy`). Sahte shim sentetik eşdikdörtgen JPEG yazar (OpenCV yoksa
  küçük gömülü bir örnek). Gerçek C++ shim'in `photo`'su SDK başlıklarına göre
  yazıldı, **donanımda ve SDK'ya karşı derlenerek denenmedi**; kameranın dosyası
  birleştirilmiş eşdikdörtgen JPEG mi yoksa birleştirilmesi gereken çift balıkgözü
  `.insp` mi, açık. `kit_camera` servisi `kit_camera/photo` (Trigger: mesaj dosya
  yolu ya da `camera_busy` / `camera_unavailable: …`); ajan dosyayı okuyup siler.
  `photo_dir` (`~/.robot/kit_photos`) yoksa hem düğüm hem C++ shim önce onu
  açar. Gerçek kameranın fotoğrafı 5–25 MB (72 MP'ye kadar) olabilir: 4 MB'ı
  aşan 360° fotoğrafı ajan ön kameradaki gibi küçültür (`fit_pano`: en çok
  4096×2048'e ölçekler, sonra 85, 75, 65, 50, 35 kaliteyle sığana kadar; OpenCV
  ister, yoksa ya da sığmazsa `camera_unavailable`).
  Shim komutları sırayla cevaplar ve bir fotoğraf (çekim + indirme) kamerayı
  30 sn'ye kadar tutar; bu yüzden `kit_camera` çok iş parçacıklı yürütücüde
  koşar: `photo` ve `record` kendi geri çağrı gruplarında, 1 Hz durum ve kit
  durumu ayrı (`PhotoDesk`, `robot_kit/camera.py`). Fotoğraf sürerken durum
  shim'e sormadan son durumu yayınlamaya devam eder; o arada `record(true)`
  gelirse kayıt kazanır: shim boşalınca başlar, fotoğraf `camera_busy` ile
  cevaplanır ve dosyası silinir.

Parametreler: `camera` (true), `camera_topic` (`camera/image_raw`),
`kit_photo_service` (`kit_camera/photo`), `video` (true; aiortc yoksa etkisiz).
Testler: `test_camera.py` (kararlar, sıklık sınırları, işçi), `test_video.py`
(süreç içi aiortc izleyicisi: kareler, bitiş, değişim, bağlantısızlık; aiortc
yoksa atlanır), `robot_sim/test/test_video_sim.py` (sim kamerasının kareleri
izleyiciye ulaşır), `robot_kit/test/test_camera.py` (`photo`, `camera_busy`).
Geliştirme konteynerinde aiortc kurulu (`stack` aşaması atlamaz). Doğrulanmadı:
gerçek 4G/TURN, Pi'da VP8 işlemci yükü, gerçek Insta360.

### Uçtan uca: gerçek orchadOS'a karşı (`test_fleet_e2e.py`)

Simüle robot, yerel orchadOS'un (Supabase: PostgREST, Auth, Realtime) gerçek
RPC'leriyle konuşur: test fikstürü (`testing.seed_robot_sim`: 20 × 15 m parsel,
altı ağaç, bir geçilmez bölge, giriş noktası) kurar, operasyon olarak
`ops_dispatch_robot_mission` ile gönderir, siparişin sahasından simülatörün
engellerini çıkarır (`site_to_sim`) ve robotu giriş noktasında (simülatörün
datumu) başlatır. Ajanın Supabase adresi yerel bir TCP vekilidir
(`test/tcp_proxy.py`); ağ kesintisi bu vekilin 60 sn kara deliğe dönmesidir
(cevap yok, bağlantı reddi de yok; geri gelince kesintiyi yaşayan bağlantılar
kapanır). Kesme genişliği 0,5 m (`cut_width`, `work_width_m`). ⚠️ Bir koşu
yarım saat değil, **~2 saat**: 311 ara nokta, ağaç bantlarındaki sıralar her
ağacın çevresinde bölünür, nokta başına 20–30 sn. Görev zaman aşımı 12 600 sn.
- **Operatör yerine test:** `mission_runner` görevi art arda atlanan
  noktalar yüzünden kendi duraklatırsa (gerekçe "3 waypoints in a row failed —
  Nav2 is not driving; resume to retry"; test runner'a
  `max_skips_in_a_row:=3`'ü kendisi verir) ve sipariş `paused` görünürse test
  ~10 sn sonra (durum 2 sn'de bir okunur) operasyon olarak `resume` gönderir
  (en fazla 20 kez, NEO-6M koşusunda 200) ve her birini raporlar. **Başka
  her duraklatma gerekçesi** ("paused by request", "restored after a
  restart", `SAFE_STOP`, başkasının iptal ettiği hedef, "would not undock")
  koşuyu düşürür: tekrar gelen bir köprü `pause`'u ya da beklenmedik bir
  yeniden başlatma örtülmez. Görev bitince siparişin komutları tam olarak
  testin gönderdikleri olmalı (hepsi `ok`). Sessiz koşularda bu 10, yeniden
  başlatma koşusunda 4 kez oldu, hepsi atlanan nokta gerekçesiyle (aşağıda).
- Ayrıca: kesinti sırasında operasyonun canlı kanalına ajandan hiç durum
  gelmemeli (ajanın WebSocket'i de vekilden geçer); sessiz ve yeniden
  başlatma koşularında gerçek kapsama en az %50 olmalı (sıfıra yakın iki
  oranın uyuşması bir şey kanıtlamaz); testin `ORCHADOS_E2E_*` değişkenleri
  (servis anahtarı) ajanın ortamına geçmez.

Yalnız elle çalışır (CI'da orchadOS yok; `ci.sh fleet`, iş akışında değil):

```bash
# orchadOS'ta
pnpm db:start && pnpm db:reset
pnpm exec supabase status -o env     # API_URL, ANON_KEY, SERVICE_ROLE_KEY
# maraba'da (geliştirme container'ı)
export ORCHADOS_E2E_URL=http://127.0.0.1:54321
export ORCHADOS_E2E_ANON_KEY=...        # ANON_KEY
export ORCHADOS_E2E_SERVICE_KEY=...     # SERVICE_ROLE_KEY: yalnız yerel yığın
./scripts/fleet_e2e.sh                  # ya da: ./scripts/fleet_e2e.sh -k restart
```

- Devcontainer Linux'ta `--network=host` ile çalışır, ana makinedeki Supabase
  `127.0.0.1:54321`'dedir. Docker Desktop'ta (macOS, Windows)
  `http://host.docker.internal:54321` kullanılır. Betik yerel olmayan bir
  adresi reddeder: koşu servis anahtarıyla fikstür kurar.
- Robot ve operasyon kimlikleri seed'den (`robot@example.com`,
  `ops@example.com`, `orchados-dev`); `ORCHADOS_E2E_ROBOT_EMAIL`,
  `ORCHADOS_E2E_OPS_EMAIL`, `ORCHADOS_E2E_PASSWORD` ile değişir.
- Betik PostgREST'i ve Realtime'ı denetler, çalışma alanını derler ve
  `./scripts/ci.sh fleet` çalıştırır. Aşama taşımanın canlı testini
  (`test_transport_live.py`, `ORCHADOS_TEST_SUPABASE_*`; betik bunları
  `ORCHADOS_E2E_*`'den doldurur) de koşar. Düğüm logları ve iz dökümleri
  (`*_run.json`: gerçek iz, çim, dışlanan daireler) `ros2/log/ci/fleet-tmp/`
  altında kalır; JUnit raporu `ros2/log/ci/fleet.xml` (ölçümler
  `property` olarak).
- Her koşu fikstürü yeniden kurar (öncekini siler). Son koşunun görevi
  veritabanında kalır: web'de operasyon sayfasından bakılabilir.

Üç koşu, tasarımın kabul ölçütleri (orchadOS
`docs/superpowers/specs/2026-12-02-robot-koprusu-design.md` §7):
1. **Sessiz GPS** (canlı kanal açık): başlangıçtan ~20 sn sonra `pause` ve
   `resume` (ölçüt 2: ≤ 2 sn), ~2 dk sonra 60 sn ağ kesintisi (ölçüt 4: hiçbir
   parça ve durum kaybolmaz), sonunda `coverage-v1` oranı ile gerçek konumdan
   ölçülen kapsama (ölçüt 1: fark ≤ 5 puan). Gerçek kapsama: çim = siparişin
   alanı, dışlanan = ağaç daireleri + `site_to_sim`'in geçilmez bölgeyi
   doldurduğu daireler (çokgenden 0,3 m taşar).
2. **Yeniden başlatma** (canlı kanal kapalı, `poll_s` 15): ajan ve runner
   birlikte öldürülüp kaldırılır; görev `paused` görünür, 30 sn kendiliğinden
   sürmez; operasyonun `resume`'u bir sonraki sorguda uygulanır (ölçüt 2'nin
   ikinci yarısı: ≤ 15 sn + 3 sn pay), görev `done`, kapsama hesaplanır
   (ölçüt 3).
3. **NEO-6M gezinmesi** (simülatörün varsayılan GPS'i): eşik yok;
   `coverage-v1`, robotun kendi izinden burada ölçülen kapsama ve gerçek
   kapsama raporlanır (ölçüt 6). Ölçüt 5 (sahibin gördüğü) orchadOS'un
   testlerindedir.

Ölçülen (2026-12-02, yerel orchadOS, iki tam koşu; ikincisi son kodla):
- **Ölçüt 1** (sessiz GPS): `coverage-v1` **%67,76**, gerçek kapsama
  **%67,84**, fark **0,08 puan** (ilk koşu: %66,75 / %66,69, 0,06 puan).
  Robotun kendi izinden burada ölçülen %66,69: konum hatası ile hesap farkı
  ayrı ayrı küçük. 99 parça (0–98, eksiksiz), 5881 nokta (3318'i `work`),
  noktalar arası en büyük boşluk 1,2 sn; görev 90 dk (ilk koşu 110 dk).
- **Ölçüt 2:** canlı kanal açıkken `pause` **28 ms**, `resume` **28 ms**
  (ilk koşu 26 / 23 ms; komut, `realtime.send` → ajan → `mission_runner`).
  Canlı kanal kapalıyken (yeniden başlatma koşusu, `poll_s` 15) `resume`
  **11,3 sn**.
- **Ölçüt 4:** 60 sn kesinti boyunca robot `RUNNING` biçti, sunucudaki
  parça sayısı 2'de kaldı (22 KB atıldı); vekil geri gelince ilk durum
  **6,0 sn**, canlı kanal **1,5 sn** sonra geldi (ilk koşu 16,1 / 2,4 sn:
  bağlantının geri çekilmesi 16 sn'ye çıkmıştı). Kesinti penceresinin 66
  noktası sunucuda, en büyük boşluk 0,94 sn; kapsama tam izle hesaplandı.
- **Ölçüt 3:** ajan ve runner öldürülüp kaldırıldıktan **6,1 sn** sonra
  `paused`; 30 sn hiçbir şey sürmedi; `resume` (sorgu yolu) 11,3 sn; görev
  `done`, `coverage-v1` %67,17, gerçek %67,20. İzde yeniden başlatmanın
  14 sn'lik boşluğu var (ajan kapalıyken nokta yok).
- **Ölçüt 6** (NEO-6M): **kısmi koşu, kararla durduruldu** (ölçüt yalnız
  rapor). Son kodla yalnız koşu 311 ara noktanın 66'sında, 25 dk sonra
  durduruldu: atlanan nokta ve operatör `resume`'u yok, iki "jam" (tekerler
  dönüyor, GPS durağan) uyarısı ve odom zincirinin yeniden çapalanması. 27
  parça, 1620 nokta (1245'i `work`) sunucuya geldi; robotun bildirdiği konumlar
  (σ 0,51 m) çimin **9 m'ye kadar dışında**, bu izden ölçülen kapsama o ana
  kadar %4,5: `coverage-v1` NEO-6M izine dayanırsa robotun nereyi biçtiğini
  söyleyemez. Gerçek kapsama ve `coverage-v1` oranı ölçülmedi (görev
  bitmedi). Bir önceki deneme (ikinci tam koşunun sonu) 44. noktaya kadar 6
  kez kendini duraklatmıştı.

⚠️ **Görevin kendisi bu sahada zayıf, köprü değil.** İki koşuda da
`mission_runner` 311 ara noktanın 30–54'ünü atladı ve görevi 4–10 kez kendi
duraklattı (yukarıdaki operatör `resume`'ları); kapsama bu yüzden %67–68
(planlanan bölge biçilebilir alanın %88'i). Takılmalar ağaç ve geçilmez bölge
kenarlarında: sıra uçları engelden `robot_radius + obstacle_margin` (0,5 m)
uzakta, ama `site_to_sim`'in geçilmez bölge daireleri çokgenden 0,3 m taşar,
simüle robotun merkezi çokgene 0,7 m'den fazla yaklaşamaz; geçilmez bölgenin
yanındaki sıra uçları simülatörde katı engelin içinde kalıyor. Ağaç
çevresindeki dolanmalarda da (engel ile aynı yarıçap) üç deneme başarısız
olabiliyor. Köprünün ölçütleri bundan etkilenmez (iki oran aynı izden), ama
gerçek bir bahçede ağaç sıralarının arasında aynı şey olursa görev her
seferinde operatör bekler.

## İstasyon ağı: sunucunun istasyonu, onaylı yollar, `transit` (2026-12)

Sözleşme: orchadOS `docs/arayuzler.md` "Robot görev protokolü" › "İstasyon
ağı"; tasarım orchadOS `docs/superpowers/specs/2026-12-05-istasyon-agi-design.md`
§7–8 (paket C). Robot iki yer arasında yalnız sunucunun verdiği **onaylı
yoldan** gider, şarj için **siparişin söylediği istasyona** yanaşır ve nerede
yanaştığını bildirir. Robotun kalıcı ayarı (`dock_id`, `docks.yaml`)
değişmez; `order.dock` yoksa her şey eskisi gibidir.

### Sitenin `dock` üyesi ve hangi istasyon (`dock_choice.py`)
- Saha dosyasına isteğe bağlı bir üst düzey üye: `"dock": {"station":
  "<station adı>", "route": "<route adı>"}`. İkisi de sitede olmalı, yoksa
  site reddedilir (`site.py`, `Site.dock`). Filo ajanı orchadOS'un
  `order.dock`'unu siparişin sitesine bu üye olarak yazar; sipariş bitip eski
  site geri konunca üye de gider. Bir insan kendi sahasına da yazabilir (evin
  onaylı bir yolu varsa).
- `battery_supervisor` hangi istasyona yanaşacağını sırayla seçer:
  1. **`order`**: sitenin `dock`'u, istasyonu ve yolu;
  2. **`memory`**: en son yanaştığı orchadOS istasyonu
     (`~/.robot/last_dock.json`, `last_dock_file`). Sipariş bitince sitesi
     gider ama robot hâlâ oradadır, belki kendi evinden kilometrelerce
     uzakta: bağlantısı kopmuş, bataryası düşen robot bildiği istasyona
     döner ve `state.dock` nerede olduğunu söylemeye devam eder. Yolu yoktur:
     eskisi gibi Nav2 ile staging'e;
  3. **`site`**: sitede `dock_id` adlı istasyon (3b, değişmedi);
  4. **`docks.yaml`** (değişmedi).
- Hiç `order` istasyonuna yanaşmamış robotun hafızası yoktur: 3 ve 4 aynen
  eskisi gibi. Hafıza robot başka bir yere yanaşana kadar sürer: `order`
  istasyonuna yanaşmak (DOCK sırası, şarj akımı) yazar, `site`/`docks.yaml`
  istasyonuna yanaşmak siler. ⚠️ Yanaşma sırası **olmadan** başlayan şarj
  (elle şarja takma, kamyonetle başka istasyona taşıma, istasyonda açılış)
  da siler: robotun nerede olduğu bilinmez, `state.dock` `null` gider
  (orchadOS kendi değerini tutar) ve bağlantısız dönüş terk edilmiş olabilecek
  bir istasyona yönelmez. (Bedeli: istasyonda yeniden açılan robot o
  istasyonu unutur.)
- `battery_supervisor/docked_at` (latched): yanaşmışken (`CHARGING`,
  `DOCKED_IDLE`) orchadOS'un adlandırdığı istasyonun adı (`order`, `memory`),
  aksi halde boş. Ajan bunu `state.dock` olarak gönderir; robotun kendi evinde
  `null`.

### Dönüş ve çıkış onaylı yoldan (`battery_supervisor`)
```
RETURNING: iptal → FOLLOW_ROUTE (rotada değilse önce Nav2 ile rotanın başına,
           sonra rota staging'e kadar) → GO_TO_STAGING → FACE_DOCK → DOCK
UNDOCKING: undock → LEAVE_ROUTE (aynı rota ters yönde, başına) → NORMAL
```
- Yalnız `order` istasyonunun yolu vardır (`Supervisor.route`); öbür
  kaynaklarda sıra eskisi gibi. Robot rotaya sapma sınırının yarısından
  (`route_max_offset_m` / 2) yakınsa en yakın noktasından katılır; 15 m'ye
  kadar (`route_join_radius_m`) önce serbest Nav2 ile rotanın en yakın
  noktasına gider (sınırın dışından izlemeye başlamak anında `off_route`
  olurdu; CI'da 3,8 m'de görüldü); daha uzaktaysa **yalnız sitenin alanının
  (parselin) içinden** serbest Nav2 ile rotanın başına gider. Parselin
  dışında ve uzaktaysa durur: `SAFE_STOP`, gerekçe `far_from_route`. Rota, staging noktasının rotaya en yakın
  noktasında kesilir; istasyonun kendisi yanaşmanındır.
- Çıkış (şarj sonrası `resume`, sabah `planner_morning`; dolum sonrası
  robotta henüz yok): undock'tan sonra supervisor `UNDOCKING`'de kalır,
  rotayı ters yönde girişe kadar izler, ancak orada `NORMAL` olur. Runner
  `NORMAL`'ı bekler ve göreve parsel içinde serbest Nav2 ile katılır.
- Rotadan sapma (`route_max_offset_m`, 3,0 m, 2 sn sürerse) ya da rotanın
  başına ulaşamama `SAFE_STOP`'tur: robot olduğu yerde durur, insan bakar.
  Sapmada supervisor `~/stop_code`'a `off_route` yazar (`~/state`'ten önce);
  `mission_runner` görevi (ne yapıyor olursa olsun: düşük batarya dönüşü,
  `transit` sonundaki yanaşma, duraklamışken akşam dönüşü) `FAILED`, `error`
  `off_route` yapar; ajan bunu `order_result.message`'a ve `state.errors`'a
  koyar. İki konu her sırada gelebilir.
- Süre sınırları (`route_driver`): her parça 60 sn + 10 sn/m; sunucu 15 sn'de
  kabul etmeyen hedef başarısız; bütün sürüş en çok uzunluk / 0,1 m/sn + 2 dk.
  Bu yüzden `UNDOCKING` her zaman biter. Sürerken supervisor 1 Hz
  `~/route_progress` yayınlar; ajanın sabah sürdürmesi 90 sn zaman aşımını
  yalnız `LEAVE_ROUTE` ilerlemesi taze (≤ 10 sn) iken bekletir: ölen bir
  supervisor'ın kilitli `UNDOCKING`'i sonsuza kadar bekletmez. Ajan
  `order.dock`'u diske de yazar: yeniden açılıştan sonra da bilir. `site_map_server` gibi yol da `/fromLLArray` ile çevrilir
  (karar 4); çevrilmeden `FOLLOW_ROUTE` gelirse adım düşer → `SAFE_STOP`.
- Rotanın sürülmesi `robot_missions/route_driver.py`'de (ROS), geometri
  `route_follow.py`'de (ROS'suz, testli).

### `transit` görevi (`mission.py`, `planner.transit`, `mission_runner`)
```json
{"type": "transit", "route": "E-7c000001", "area": "H-2026-900001",
 "params": {"dock": true, "max_offset_m": 3.0}}
```
- `route` (zorunlu) ve isteğe bağlı `area` sitede olmalı. `dock` (false),
  `max_offset_m` (3,0; 0,5–50). `dock: true` sitenin `dock`'unu ister.
- **Katılma:** robot rotaya `max_offset_m`'den yakınsa en yakın noktasından
  doğrudan katılır (istasyondan çıkan robot staging noktasından; duraklama ya
  da yeniden açılıştan sonraki yeniden planda kaldığı yerden); 15 m'ye kadar
  önce serbest Nav2 ile rotanın en yakın noktasına gider; daha uzaktaysa ve
  `area`'nın içindeyse önce serbest Nav2 ile rotanın başına. Yaklaşma bacağının
  süre bütçesi mesafeyle ölçeklenir. İkisi de değilse plan `transit_far` ile düşer
  (görev `FAILED`, `error` `transit_far`). Ajan aynı kuralı siparişi almadan,
  son GPS konumuyla rotanın başlangıcına göre önceden uygular ve siparişi
  `order_ack.reason = "transit_far"` ile reddeder (`transit_check.py`).
- **İzleme:** rota 25 m'lik parçalara bölünür (`progress` parçaları sayar),
  her parça robotun rotadaki en yakın noktasından parçanın sonuna kadar
  `follow_path` ile `map`'te, genel denetleyici (`FollowPath`) ve genel hedef
  denetleyicisiyle sürülür (`transit_controller`, `transit_goal_checker`,
  yol 0,25 m sıklıkta). Her 0,2 sn yanal sapma ölçülür; `max_offset_m`'yi
  2 sn (`off_route_hold_s`) aşarsa hedef iptal, robot durdurulur, görev
  `FAILED`, `error` `off_route`; ajan bunu `state.errors`'a ve
  `order_result.message`'a koyar. `work` hep yanlış.
- **Sonda yanaşma** (`dock: true`): rota staging noktasının izdüşümünde biter,
  runner `battery_supervisor/return_home` çağırır; supervisor istasyonu ve
  yolu sitenin `dock`'undan bilir, kalan (≈0 m) yolu izler, yanaşır.
  Supervisor `CHARGING`/`DOCKED_IDLE` deyince görev `DONE` — görev duraklamış
  olsa da (akşam duraklatmasında robot zaten aynı istasyona gider; sabah
  sürdürmek bütün yolu geri sürerdi). Yanaşma sırasında `pause` reddedilir; `SAFE_STOP` ya da reddedilen `return_home` görevi
  `FAILED`, `error` `dock_failed` yapar. Yolda batarya düşerse supervisor aynı
  istasyona rotanın kalanından gider; orada şarj başlayınca görev yine `DONE`
  (hedef odur).
- `dock: false`: rotanın sonunda `DONE` (parsel girişi; sıradaki iş siparişi
  oradan başlar).

### Neden `follow_path` ve neden `map` (sıkı izleme seçimi)
- **Sık noktalı `navigate_to_pose` değil:** her ara hedefin 1 m toleransı
  (genel profil, GPS gezinmesi için) ve planlayıcının iki hedef arasındaki
  serbestliği tam da başkasının tarlasında kesilmemesi gereken köşelerdir.
  Ölçülen yan etki de bilinir (3a): genel profil hedefe bir metre kala "varır",
  hedefler arası yol planlayıcınındır. `follow_path` denetleyiciye doğrudan
  çizginin kendisini verir; çizgiden ayrılmak denetleyicinin hatasıdır, plan
  değil.
- **`odom` değil, `map`:** kaplama satırları `odom`'da sürülür (3a), çünkü
  `map` satır içinde sıçramasın; ama yol yüzlerce metredir ve açık döngü bir
  `odom` çizgisi jiro kaymasıyla uzunluğun karesiyle sapar (16,6 m'lik
  satırda 0,95 m ölçüldü). Önemli olan sapma çizilmiş çizgiden, GPS'in kendi
  çerçevesinde: `map`'te kapalı döngü izleme bunu küçültür, sapma ölçümü de
  aynı çerçevededir. NEO-6M'nin gezinmesi `map`'i robotun altında oynatır;
  3 m sınırı (2,5–5 m hata) bu yüzden cömert, RTK baz gelince düşer.
- **Parçalar:** RPP yolu zaten yerel maliyet haritasına budar; parçalar
  ilerlemeyi sayar, duraklama/sürdürme kaldığı yerden başlar ve parça başına
  zaman bütçesi takılmayı yakalar (3a'daki bütçe: 60 sn + 10 sn/m).
- Ölçülmedi: gerçek NEO-6M ile tarla yolunda sapma (orchadOS tasarımı §12);
  simülatörde yalnız sessiz GPS.

### Büyük site: haritanın penceresi (`site_map_server`)
Ağ siparişinin istasyonları ve yolları kilometrelere yayılır; tek ızgara
`max_cells`'i (0,1 m'de 300 × 300 m) aşar ve eskiden düğüm düşerdi. Artık
böyle bir site için harita robotun çevresinde `max_cells`'lik bir penceredir
(`occupancy.window_grid`); robot pencerenin kenarına `margin` (30 m) kadar
yaklaşınca yeniden ortalanıp yayınlanır. Maliyet haritaları zaten yalnız
60 m'lik yuvarlanan pencerelerinin altını okur. Sığan site eskisi gibi tek
parça çizilir.

### Filo ajanı
- `state.transit: true` ve `state.dock` (yukarıda) her durumda.
- Bilmediği görev türü (`per_tree`, `rental`, …) hemen `unsupported_mission`
  ile reddedilir (önceden `start_refused`).
- ⚠️ **Bulunan hata (ayrı commit):** orchadOS her iş siparişinde
  `params.work_width_m` gönderiyor (vektör `order.json`); `parse_mission`
  bilinmeyen parametreyi bilerek reddettiği için `mission_runner/start` her
  siparişi reddediyor, ajan `start_refused` diyordu. Yığın testi bunu
  görmedi: sahte merkezin siparişi yalnız `{"overlap": 0.2}` gönderiyordu.
  Ajan artık görevi runner'a `work_width_m`'siz verir
  (`protocol.runner_mission`); robot kendi genişliğini zaten
  `order_ack.work_width_m`'de bildirir. Aynı kural ilaçlamanın `params.spray`'i
  için de geçerli: robotta ilaçlama yok, öyle bir sipariş `start_refused` alır.

### Simülatör
- `sim_node` `extra_dock_poses`: `[x, y, yaw, ...]`, her biri `dock_pose`
  gibi bir istasyon (gövde, kontaklar, AprilTag 0; `dock_in_survey` ile
  haritada). Gazebo'da her biri ayrı bir model (`station_1`, …). İki etiket
  birden görünürse dedektör yakın olanı bildirir.
- Kabul testi `test_station_network.py` (CI aşaması `dock`):
  1. iki istasyon arası `transit` ve ikincisine yanaşma (gerçek konum ikinci
     istasyonda, yoldan en büyük sapma < 1 m, `docked_at`, hafıza dosyası);
  2. iş sırasında düşük batarya: sitenin `dock` istasyonuna (simülatörün ilk
     istasyonu değil) yolundan gidiş, şarj, aynı yoldan çıkış, görev `DONE`.
- ⚠️ Bu testler yazıldığı bulut oturumunda **koşulmadı** (ROS yok); yalnız
  ROS'suz birim testleri koştu. İlk CI koşusu ölçümleri verecek.

## Bilinen açıklar
- ✅ ~~İstasyon iki yerde~~ — **3b'de kapandı** (aşağıda).
- Survey edilmemiş engel hâlâ görünmez (menzil sensörü yok, karar 8).
- ~~Pusula yön hatası odom'a çapalı uzun satırları eğiyor~~ — sebebi gyro
  kaymasıydı, 4 m'lik parçalarla düzeltildi (yukarıda, p95 0,39–0,49 m).
