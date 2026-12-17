# Renkli Hedef Takibi ve Görüntü Tabanlı Hizalama: Teknik Rapor

> Bu rapor projenin ilk sürümünü anlatır. v1.0.0 değişiklikleri (HSV aralığının parametre olması, bayat kamera/LiDAR verisinde durma, açıya göre LiDAR ön sektörü) [README](../README.md) dosyasında özetlenmiştir.

Giriş: TurtleBot3 Waffle platformu üzerinde geliştirilen renk takibi projesinde kullanılan görüntü işleme hattını ve sistemin temelini oluşturan ROS 2 Publish/Subscribe (Yayıncı/Abone) mimarisinin teknik avantajları özetlenmiştir.

#### 2. Görüntü İşleme Adımları

Robotun çevresel algısını sağlayan vision_node, ham kamera verisini anlamlı kontrol sinyallerine dönüştürmek için sıralı bir algoritma izlemektedir. Bu süreç OpenCV kütüphanesi kullanılarak aşağıdaki adımlarla gerçekleştirilmiştir:

- Ön İşleme ve Boyutlandırma (Preprocessing)
- Renk Uzayı Dönüşümü (BGR -> HSV)
- Renk Eşikleme (Thresholding/Masking)
- Morfolojik İşlemler (Noise Reduction)
- Kontur Analizi ve Hedef Seçimi
- Veri Çıkarımı

#### 3. Yazılım Mimarisi: Publish/Subscribe Yapısı

Proje mimarisi, monolitik bir yapı yerine ROS 2’nin modüler felsefesine uygun olarak Algı (vision_node) ve Kontrol (controller_node) katmanlarının ayrıştırıldığı dağıtık bir yapı üzerine inşa edilmiştir. Bu mimari tercihin sağladığı teknik avantajlar şunlardır:

- Modülerlik (Decoupling): Algı ve aksiyon mekanizmaları birbirinden yalıtılmıştır. Bu sayede, kontrol algoritmasında değişikliğe gidilmeden sensör tipi (örn. Termal, Lidar) değiştirilebilir veya tam tersi uygulanabilir.
- İzolasyon Testi (Isolation Testing): Düğümlerin bağımsız çalışabilmesi, görüntü işleme parametrelerinin robot hareketsizken optimize edilmesine veya motor tepkilerinin sanal verilerle (mock data) test edilmesine olanak tanır. Bu durum, hata ayıklama süreçlerini hızlandırır.
- Hesaplama Verimliliği: Yüksek işlemci yükü oluşturan görüntü işleme süreci ile gerçek zamanlı tepki gerektiren motor kontrol döngüsü asenkronize edilerek, sistem gecikmeleri (latency) minimize edilmiştir.
- Standartizasyon: Standart ROS mesaj tiplerinin (geometry_msgs, sensor_msgs) kullanımı, sistemin Rviz ve Rqt gibi analiz araçlarıyla tam entegrasyonunu sağlamıştır.

#### 3.1. Veri Protokolü: /vision/target_info

Görüntü işleme düğümü ile kontrolcü arasındaki veri akışı, standart geometry_msgs/Point mesaj yapısının projeye özgü olarak yeniden işlevlendirilmesiyle sağlanmıştır. Alan tanımları:

- x (float64): Yatay Eksen Sapması. Hedefin görüntü merkezine göre normalize edilmiş konumudur (-1.0 ile +1.0 arası). Açısal hız kontrolü için hata sinyali olarak kullanılır.
- y (float64): Hedef Boyutu. Tespit edilen nesnenin piksel alanıdır. Gürültü filtreleme ve nesne doğrulama amacıyla kullanılır.
- z (float64): Durum Bayrağı (Flag). Hedefin görünürlük durumunu belirtir (1.0: Tespit Edildi, 0.0: Hedef Kayıp). Kontrolcüdeki durum makinesini tetikler.
