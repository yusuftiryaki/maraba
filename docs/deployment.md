# Raspberry Pi Deployment Planı

Kararlar: **sıfır Pi → Ubuntu Server 24.04 (64-bit)**, ROS 2 Jazzy **native** (apt),
kod **Pi'da git pull + colcon build**, dev makine ↔ Pi **aynı DDS ağında**.

```
[Dev makine / Ubuntu devcontainer]       [Raspberry Pi 4 / Ubuntu 24.04]
  kod yaz, pio derle, colcon test          native ROS 2 Jazzy + gerçek donanım
  git push ──────────────────────────►     git pull + colcon build --symlink-install
  RViz / rqt / teleop  ◄── DDS (LAN) ──►    robot düğümleri (bringup)
                          (aynı ROS_DOMAIN_ID)
```

Repo yapısı:
```
howerboard/
  ros2/                 <- colcon workspace (build burada koşar)
    src/
      hoverboard_bridge/   ESP32 seri köprü düğümü + protokol + sahte ESP32
      robot_bringup/       launch + ekf config + urdf   (nav2 config henüz yok)
  firmware/esp32_bridge/
  docs/  .devcontainer/  scripts/
```
⚠️ Adım 3'teki `git clone` ve `deploy.sh`'ın `git push`'u için repo'nun
**git'e alınmış ve bir remote'a bağlanmış olması** gerekiyor — henüz yapılmadı.

---

## Adım 1 — Pi'a Ubuntu Server 24.04 (headless)

1. **Raspberry Pi Imager** → "Ubuntu Server 24.04 LTS (64-bit)".
2. Imager'da ⚙️ (gelişmiş) ayarlar — SD'yi takmadan hallet:
   - Hostname: `robot` (→ `robot.local` mDNS ile erişilir)
   - SSH: aç, public key ekle (parola yerine key öneririm)
   - WiFi SSID/parola + ülke
   - Kullanıcı adı (örn. `enes`)
3. SD'yi Pi'a tak, boot et. İlk boot cloud-init yüzünden birkaç dakika sürer.
4. `ssh enes@robot.local` ile bağlan. Sonra:
   ```bash
   sudo apt update && sudo apt full-upgrade -y && sudo reboot
   ```

## Adım 2 — ROS 2 Jazzy (native, apt)

```bash
# locale
sudo apt install -y locales && sudo locale-gen en_US en_US.UTF-8

# ROS 2 apt deposu
sudo apt install -y software-properties-common curl && sudo add-apt-repository universe
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
  http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $VERSION_CODENAME) main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
sudo apt update

# ros-base (masaüstü yok — Pi headless) + araçlar
sudo apt install -y ros-jazzy-ros-base python3-colcon-common-extensions python3-rosdep
sudo rosdep init && rosdep update
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
```

## Adım 3 — Repo + build

```bash
cd ~ && git clone <repo-url> howerboard
cd ~/howerboard/ros2
rosdep install --from-paths src --ignore-src -r -y   # paket bağımlılıkları
colcon build --symlink-install
echo "source ~/howerboard/ros2/install/setup.bash" >> ~/.bashrc
```
`--symlink-install`: Python düğümlerde her değişiklikte yeniden build gerekmez.

## Adım 4 — ⚠️ Seri cihaz kararlılığı (ESP32 vs GPS çakışması)

ESP32 **ve** GPS'in USB-TTL'i ikisi de USB-serial → `/dev/ttyUSB0/1` numaraları
her boot'ta yer değiştirebilir. udev ile sabit isim ver:

```bash
# hangi cihaz hangisi — tak/çıkar yaparak VID:PID ve seri no bul
lsusb
udevadm info -a -n /dev/ttyUSB0 | grep -E 'idVendor|idProduct|serial'
```
```
# /etc/udev/rules.d/99-robot-serial.rules
# ESP32 (CP2102 örneği; CH340 ise 1a86:7523)
SUBSYSTEM=="tty", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", SYMLINK+="esp32"
# GPS USB-TTL (FTDI örneği)
SUBSYSTEM=="tty", ATTRS{idVendor}=="0403", ATTRS{idProduct}=="6001", SYMLINK+="gps"
```
```bash
sudo udevadm control --reload-rules && sudo udevadm trigger
sudo usermod -aG dialout $USER   # relogin gerekir
```
> **Çakışma uyarısı:** ESP32 ile GPS adaptörü **aynı çip**i kullanırsa (ikisi de
> CH340) VID:PID aynı olur, ayırt edilemez. O durumda `ATTRS{serial}` ile ya da
> fiziksel USB portuna göre (`KERNELS==`) ayır — ya da GPS'e farklı çipli
> (FTDI) bir adaptör kullan. En temizi: baştan farklı çip.

> **GPS hızı (sıkışma tespiti):** `jam_monitor`'ün duraksama denetimi GPS'in
> Doppler hızına (`/gps/vel`, NEO-6M VTG cümlesi) dayanır. NEO-6M fabrikada
> **1 Hz** gönderir: duraksama ≤ 9 s'de yakalanır. u-center ile
> `UBX-CFG-RATE` → 200 ms (5 Hz) + `CFG-CFG` ile kaydet → ≤ 5 s. Doğrula:
> `ros2 topic hz /gps/vel` ≈ 5 ve robot dururken `ros2 topic echo /gps/vel`
> ≤ ~0.1 m/s. ⚠️ u-center'da "static hold" AÇIKSA düşük hızda hız 0'a
> kilitlenir — 0.3 m/s'lik biçme hızında sahte duraksama demek; kapalı tut.

## Adım 5 — I2C (IMU + manyetometre) ve kamera

```bash
# I2C aç
sudo apt install -y i2c-tools
# /boot/firmware/config.txt içine:
#   dtparam=i2c_arm=on
#   camera_auto_detect=1
sudo usermod -aG i2c $USER
sudo reboot
# doğrula:
i2cdetect -y 1        # IMU (0x68) ve manyetometre (0x0D) adreslerini görmeli
```
Pi Camera V2: Ubuntu'da `libcamera` ile çalışır; ROS için `camera_ros` veya
`v4l2_camera` düğümü kullanırız (ROS skeleton adımında).

## Adım 6 — Dev döngüsü

`scripts/deploy.sh` push eder + Pi'da pull & build tetikler:
```bash
PI_HOST=enes@robot.local ./scripts/deploy.sh
```
Hızlı Python iterasyonunda (symlink-install sayesinde) çoğu zaman sadece düğümü
yeniden başlatman yeterli, build bile gerekmez.

## Adım 7 — ROS 2 DDS ağı

Dev makine native Ubuntu (2026-10-16'dan beri; WSL2 değil). Devcontainer
`--network=host` ile host'un ağ arayüzlerini doğrudan kullanır, yani LAN'daki
Pi ile DDS multicast keşfi ek ayar istemez. (WSL2 dönemindeki
`.wslconfig` / `networkingMode=mirrored` adımı artık **gereksiz**.)

Keşif yine de olmuyorsa ilk şüpheli host'un güvenlik duvarı: `sudo ufw status`
— aktifse Pi'ın alt ağına izin ver (`sudo ufw allow from 192.168.x.0/24`).

Sonra **iki tarafta da** aynı domain:
```bash
# hem Pi'ın .bashrc'sinde hem dev makinede
export ROS_DOMAIN_ID=42
```
Test: Pi'da `ros2 run demo_nodes_cpp talker`, dev makinede `ros2 topic list` →
`/chatter` görünmeli.

> Multicast keşfi yine de çalışmıyorsa (ör. multicast'i engelleyen bir router) alternatif: Fast DDS **Discovery Server**
> (Pi'da sunucu, dev makine ona bağlanır) — multicast'e gerek kalmaz. Gerekirse
> onu ayrıca kurarız.

## Adım 8 — Açılışta otomatik başlatma (systemd)

Robotun bringup launch'ı boot'ta otomatik kalksın. Birim dosyası repoda:
**`deploy/robot.service`** (elle `/etc`'de düzenleme — `deploy.sh` kurulu
kopya repodakinden farklıysa uyarır). Pi'da, repodan:
```bash
./scripts/install_service.sh --now   # kurar, etkinleştirir, (yeniden) başlatır
journalctl -u robot.service -f       # logları izle
```
Kurulum betiği `site_file:=` yoksa ya da dizini yoksa durur: site dosyası
olmadan robot **boş bir sahayla** kalkar (serbest harita, görev yok, sayfadan
kaydedilenler yeniden başlatmada kaybolur — `site_map_server` bunu logda
uyarır). İçindekiler ve gerekçeleri dosyanın yorumlarında: `site_file`,
`episodes_dir` (USB SSD, fstab'da `nofail`), `Restart=always`.

> **Nav2 açılış izleyicisi (`nav2_watchdog`):** Nav2 1.3.13'ün lifecycle
> manager'ı bir `change_state` cevabı düşerse **sonsuza kadar** bekliyor (Nav2
> hiç aktifleşmez, hiçbir şey hata vermez). İzleyici Nav2 120 sn aktif olmazsa
> (açılışta ya da sonradan) launch'ı kapatır, systemd 3 sn sonra her şeyi
> yeniden kaldırır. `journalctl -u robot.service`'te "nav2_watchdog gave up on
> Nav2" satırı bunun olduğunu söyler; süre `watchdog_timeout:=<sn>`.

> Geliştirme sırasında bunu **kapalı** tut (`systemctl stop`), yoksa senin elle
> başlattığın düğümlerle çakışır. Sadece "aç-çalış" saha modu için.

---

## Adım 9 — Kit soketi (soket takılınca; `docs/kit-soketi.md`)

> ⚠️ **Bu adımın hiçbir satırı gerçek donanımda denenmedi** (2026-10-25).
> Pin numaraları başlangıç önerisidir; soket takılınca `docs/wiring-map.md`'ye
> işlenir ve multimetreyle doğrulanır.

1. **Paketler:** `sudo apt install python3-libgpiod` (presence pini;
   `rosdep install` de kurar).
2. **Presence pini:** kit_manager `gpio_line` parametresi (varsayılan GPIO17,
   `/dev/gpiochip0`), iç pull-up açık. Fiş takılıyken LOW okunmalı:
   `gpioget --bias=pull-up gpiochip0 17` → `inactive`.
3. **Kimlik çipi (1-Wire, DS2431):** `/boot/firmware/config.txt`'ye
   `dtoverlay=w1-gpio,gpiopin=4`, yeniden başlat. Fiş takılıyken
   `ls /sys/bus/w1/devices/` → `2d-...` görünmeli ve
   `xxd /sys/bus/w1/devices/2d-*/eeprom | head -1` `484b4954` (`HKIT`) ile
   başlamalı.
4. **Kitin F9P'si (USB):** u-blox F9 USB kimliği `1546:01a9` (lsusb ile
   doğrula). Adım 4'teki kurallara ekle:
   ```
   SUBSYSTEM=="tty", ATTRS{idVendor}=="1546", ATTRS{idProduct}=="01a9", SYMLINK+="kit_gnss"
   ```
   ⚠️ Robot alıcıya **hiç ayar göndermez**; NAV-PVT'nin F9P'nin USB portunda
   açık olması orchadOS'un alıcı ayarının işi. Açık değilse kit_gnss 10 sn sonra
   uyarır.
5. **NTRIP (TUSAGA-Aktif):** `~/.robot/ntrip.yaml` (repoya girmez):
   ```yaml
   host: <caster>
   port: 2101
   mountpoint: <VRS mountpoint>
   user: <kullanıcı>
   password: <parola>
   version: 2
   ```
   Dosya yoksa kit RTK'sız çalışır (F9P tek başına ~1 m); orchadOS'un PPK'sı
   bundan etkilenmez.
6. **360° kamera (Insta360 Camera SDK, repoya girmez):** SDK zip'indeki
   aarch64 paketini (`CameraSDK-...-gcc-arm-11.2-...-aarch64-...tar.gz`) Pi'da
   aç, sonra `./scripts/build_camera_shim.sh <açılan dizin>` →
   `~/.robot/sdk/kit_camera_shim`. USB izni için (sudo yerine):
   ```
   # /etc/udev/rules.d/99-insta360.rules
   SUBSYSTEM=="usb", ATTRS{idVendor}=="2e1a", MODE="0666"
   ```
   Kamera USB modu **Android** olmalı (X4/X5'te bağlanınca ekranda seçilir).
   Kontrol: `echo '{"id":1,"cmd":"connect"}' | ~/.robot/sdk/kit_camera_shim`.
7. **robot.service:** `ExecStart` satırına `use_kit:=true` ekle. Kit takılı
   değilken de zararsızdır: GPS NEO-6M'de kalır.
8. **Kontrol:** `ros2 topic echo /kit/state --once` → kit takılıyken
   `"state": "READY"`, `"gps_source": "kit"` (robot dururken geçer).

## Adım 10 — Bluetooth kumanda (`use_joystick:=true`; `docs/missions.md` 5a-ek)
Elle sürüş için BLE kumanda (VR-PARK). Varsayılan **kapalı**; açmadan robot
eskisi gibi davranır.
1. **Paketler ve izin:**
   ```
   sudo apt install bluez python3-evdev
   sudo usermod -aG input enes     # robot.service kullanıcısı (deploy/robot.service); oturumu kapat-aç / yeniden başlat
   ```
2. **Eşleştirme (bir kez)** — kumandayı uyandır, sonra:
   ```
   bluetoothctl
   power on
   agent on
   scan on            # VR-PARK'ın MAC'ini bul
   pair  <MAC>
   trust <MAC>        # sonraki açılışlarda kendiliğinden bağlanır
   connect <MAC>
   ```
   Bulduğun MAC'i Pi'da **`~/robot.env`** dosyasına yaz (büyük/küçük harf
   fark etmez):
   ```
   echo 'MARABA_JOYSTICK_MAC=<MAC>' >> ~/robot.env
   ```
   Böylece yalnız **bu** kumanda sürer; aynı adlı başka bir cihaz eşleşmez
   (tasarım kuralı 7: ad + MAC). `robot.service` bu dosyayı
   `EnvironmentFile=-/home/enes/robot.env` ile okur, `robot.launch.py`'nin
   `joystick_mac` argümanı varsayılanını oradan alır. MAC repoda hiçbir
   dosyada durmaz, o yüzden `deploy.sh`'teki `git pull` hiçbir yerel
   değişikliğe takılmaz. **Repodaki dosyaları (`joystick.yaml`) Pi'da
   düzenleme.** Servis dosyası bu satırla güncellendi: Pi'da bir kez
   `./scripts/install_service.sh` çalıştır. Dosya yoksa ya da satır boşsa
   kumanda yalnız adıyla eşleşir (eski davranış).
3. **Kumandayı `@ + D` (fare modu) yap — her açılışta.** Mod hafızası
   ölçülmedi (missions.md kontrol listesi, madde 2). Yanlış modda robot
   kıpırdamaz; durumda `mode_hint: "@+D?"` görünür.
4. **robot.service:** `ExecStart` satırındaki `ros2 launch ...` komutuna
   `use_joystick:=true` ekle, sonra `sudo systemctl daemon-reload && sudo systemctl restart robot`.
5. **Kontrol:** `ros2 topic echo /joy/state --once` → `"connected": true`;
   web başlığında 🎮 rozeti. Sürmek için arka tetiğe (`BTN_SIDE`) tıkla
   (etkinleştir), çubuğu it.
⚠️ Durma, Linux'un kopuşu fark etmesine **dayanmaz** (BLE supervision timeout
6 s); canlılık kumandanın kendi `REL` akışından gelir. Simülatörde (en düşük
kademe, 0,2 m/s) çubuk susunca `/cmd_vel`'deki **ilk sıfır 0,26 s**'de geldi;
gerçek robotta durma süresi/mesafesi **henüz ölçülmedi** (missions.md 5a-ek
saha kontrol listesi, madde 3–4). Sahada tekerlekler havadayken denemeden yere
indirme.

## Adım 11 — Filo ajanı (orchadOS; `use_fleet_agent:=true`; `docs/missions.md` "Filo ajanı")
orchadOS'tan gelen biçme siparişlerini `mission_runner`'da çalıştıran düğüm.
Varsayılan **kapalı**; açılmadan robot eskisi gibi davranır.
1. **Robot hesabı:** orchadOS'ta operasyon robotu kaydeder; robotun kimliği
   (uuid) ve hesabının e-posta/parolası oradan gelir. Robotlar ekranı bu
   değerleri **bir kez** gösterir. Kaybolursa robot satırındaki "Parolayı
   yenile" yeni parola üretir; robotun bütün oturumlarını kapatır, robot
   yeni değerler yazılıp yeniden başlatılana kadar orchadOS'a bağlanamaz.
2. **`~/robot.env`** (kumandanın MAC'iyle aynı dosya; `robot.service` bunu
   `EnvironmentFile=` ile okur, gizli bilgiler repoya girmez):
   ```
   ORCHADOS_SUPABASE_URL=https://<proje>.supabase.co
   ORCHADOS_SUPABASE_ANON_KEY=<anon anahtarı>
   ORCHADOS_ROBOT_EMAIL=<robotun e-postası>
   ORCHADOS_ROBOT_PASSWORD=<robotun parolası>
   ORCHADOS_ROBOT_ID=<robotun uuid'i>
   ```
   Dosyada kumandanın `MARABA_JOYSTICK_MAC` satırı da var (Adım 10): yalnız
   `ORCHADOS_*` satırlarını ekleyin ya da değiştirin, öteki satırları
   koruyun; dosyayı ekrandaki blokla baştan yazmayın. Sonra
   `sudo systemctl restart robot`: `robot.service` dosyayı yalnız açılışta
   okur, ajan da kimlik bilgilerini açılışta alır. Yeniden başlatma bütün
   yığını kapatıp açar: görevdeki robot görevi `paused` getirir, orchadOS'ta
   talep sayfasında Sürdür'e basın.
   Dosyayı yalnız robotun kullanıcısı okusun: `chmod 600 ~/robot.env`.
   Hiçbiri yoksa ajan bir uyarı yazıp **boşta** kalır; biri eksikse hangisinin
   eksik olduğunu yazıp yine boşta kalır. Robot kimliği düğüm parametresiyle
   de verilebilir (`robot_id`, ortamdakini geçersiz kılar).
3. **Saat:** ajan sistem saati eşitlenene kadar (chrony; çekirdeğin
   `adjtimex` durumu) **başlamaz**: sıra numaraları ve zaman damgaları saatten
   gelir. Pi'ın gerçek zamanlı saati yok; ağ yoksa ajan logda "waiting for the
   clock" der ve bekler.
4. **robot.service:** `ExecStart` satırındaki `ros2 launch ...` komutuna
   `use_fleet_agent:=true` ekle (`site_file:=` zaten orada olmalı; ajan
   sipariş süresince bu dosyanın sahibidir), sonra
   `sudo systemctl daemon-reload && sudo systemctl restart robot`.
5. **Kontrol:** `journalctl -u robot.service | grep fleet_agent` →
   `robot <uuid>, site ..., state ~/.robot/fleet` satırı. Ajan durumu en
   fazla 30 sn'de bir bildirir: orchadOS'ta robotun son durumu (görev yoksa
   `idle`) güncellenir.
6. **İstasyon:** robot istasyonda dolu beklerken (`DOCKED_IDLE`) gelen
   sipariş için ajan robotu kendisi çıkarır (`battery_supervisor/resume`);
   şarj sürerken (`CHARGING`) sipariş `charging` ile reddedilir. Çıkış 90 sn
   içinde bitmezse (`undock_timeout_s`) sipariş `undock_failed` olur; ilk
   denemede istasyonun arkasında 1,5 m boşluk olduğuna bak.

Durum klasörü `~/.robot/fleet/` (parametre `state_dir`): `agent.json`
(siparişin anlık görüntüsü), `outbox/` (henüz gönderilemeyen mesajlar),
`site.before.geojson` (sipariş öncesi saha dosyası) ve `active_order`.
**Bunları elle silme:** sipariş sürerken silinirse ajan eski sahayı geri
koyamaz.

## Sıra / bağımlılıklar
1–2 (OS + ROS) donanımdan bağımsız, **hemen yapılabilir**. 3 ROS workspace'i
gerektiriyor (sonraki adım). 4–5 (udev, I2C) donanım Pi'a bağlanınca. 7 (DDS)
canlı iletişimi ilk kez isteyince. 8 en son, saha moduna geçerken.
