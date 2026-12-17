# color_following — Renkli Hedef Takibi (ROS 2)

[![CI](https://github.com/Ssnrgz/color_following/actions/workflows/ci.yml/badge.svg)](https://github.com/Ssnrgz/color_following/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)

TurtleBot3 Waffle'ın HSV renk aralığına göre seçilen bir nesneyi kamerayla bulup ona yöneldiği ve LiDAR ile ölçtüğü mesafe `stop_distance` değerine (varsayılan 75 cm) düşünce durduğu ROS 2 Humble paketi (`nesne_takip`). Hedef görünmüyorsa robot olduğu yerde dönerek arar.

▶ Çalışma videosu: <https://youtu.be/ymF_xKbrUUs> · Ayrıntılı rapor: [docs/RAPOR.md](docs/RAPOR.md)

*English summary below.*

## Mimari

```
/camera/image_raw ─► vision_node ─► /vision/target_info (Point: x = yatay hata, y = alan, z = görünür mü) ─┐
/scan ───────────────────────────────────────────────────────────────────────────────────────────────────┤
                                                                         controller_node ─► /cmd_vel (10 Hz)
```

| Dosya | Görev |
| --- | --- |
| `nesne_takip/vision.py` | HSV maskesi ve en büyük renk lekesi (saf OpenCV, ROS'tan bağımsız) |
| `nesne_takip/control.py` | LiDAR ön sektör mesafesi ve kontrol kuralı (saf Python, ROS'tan bağımsız) |
| `nesne_takip/tespit_ayar.py`, `kontrol.py` | Bu fonksiyonları çağıran ince ROS düğümleri |
| `config/nesne_takip.yaml` | HSV aralığı, kazanç, hız, durma mesafesi, zaman aşımları |

## Güvenlik davranışı

| Durum | Komut |
| --- | --- |
| Hedef 3 karede üst üste görüldü, önü `stop_distance`'tan uzak | hedefe dönerek ilerle |
| Hedef `stop_distance` veya daha yakında | dur (hedefe dönmeye devam et) |
| Hedef görünmüyor | yerinde dönerek ara |
| LiDAR verisi yok ya da `scan_timeout` (0,5 s) süresince gelmedi | **ilerleme** |
| Kamera verisi `vision_timeout` (1 s) süresince gelmedi | **dur** |
| Düğüm kapanırken | sıfır hız yayınlanır |

LiDAR'ın ön sektörü taramanın `angle_min`/`angle_increment` bilgisinden hesaplanır. Eski kod `ranges[0:10] + ranges[-10:]` kullanıyordu; bu, taramanın 0 rad'dan başlayıp 1° aralıklarla 360 örnek verdiğini varsayıyordu. `-π`'den başlayan bir LiDAR'da bu dilim robotun arkasına denk gelir. Ölçümler REP 117'ye göre yorumlanır: `+inf` boş, `-inf` çok yakın engel; `NaN` ve menzil dışı değerler yok sayılır.

## Çalıştırma

```bash
colcon build --packages-select nesne_takip && source install/setup.bash

# Gazebo + TurtleBot3 + düğümler (gerekli: sudo apt install ros-humble-turtlebot3-gazebo)
export TURTLEBOT3_MODEL=waffle
ros2 launch nesne_takip renk_tespit_ilerle.launch.py

# Yalnızca düğümler; HSV ayar penceresiyle (masaüstünde)
ros2 launch nesne_takip nesne_takip.launch.py tuning_gui:=true
```

Varsayılan HSV aralığı `worlds/gorev1.world` içindeki mavi kutuya ayarlıdır. Yeşil ve kırmızı kutu için hazır aralıklar `config/nesne_takip.yaml` içinde yazılıdır. `tuning_gui:=true` verildiğinde trackbar penceresi açılır ve ayarlar mevcut değerlerden başlar. Bu seçenek verilmezse pencere açılmaz, düğüm ekranı olmayan robotta da çalışır. Hata ayıklama görüntüsü `/vision_node/debug_image` topic'inde yayınlanır.

## Testler

```bash
colcon test --packages-select nesne_takip && colcon test-result --verbose
```

Sentetik görüntülerle renk tespiti (konum, renk ayrımı, küçük leke, geçersiz HSV) ve kontrol testleri çalışır. Kontrol testleri şunları kapsar: LiDAR ön sektörü (iki farklı açı düzeni, REP 117), yaklaşma, durma, arama ve bayat ya da hiç gelmeyen veri. flake8 ve pep257 denetimleri de aynı komutta yürür ve her PR'da CI'da çalışır.

---

## English summary

ROS 2 Humble colour-target follower for TurtleBot3: HSV blob detection, proportional turning, and a LiDAR stop distance.

- **Design:** Detection and control are pure, unit-tested functions; the nodes are thin wrappers configured from YAML. The HSV trackbar GUI is opt-in (`tuning_gui:=true`).
- **Safety:** The robot never drives forward without fresh camera and LiDAR data, and publishes zero velocity on shutdown.
- **LiDAR sector:** The front sector comes from the scan's own angles instead of fixed indices. That makes it correct for scans that start at `-π` too. Readings follow REP 117 (`+inf` free, `-inf` too close).
- **CI:** Every PR runs the build, the tests, flake8 and pep257 in `ros:humble`.
