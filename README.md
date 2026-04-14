# 🤖 Yol Takip Robotu Simülasyonu

Bu proje, bir **TurtleBot3 Burger** robotunun sanal bir ortamda (Gazebo) sarı bir çizgiyi kamera kullanarak otonom bir şekilde takip etmesini sağlayan bir ROS 2 uygulamasıdır.

## 🚀 Proje Nasıl Çalışır?

Proje, bilgisayarlı görü (computer vision) ve kontrol teorisi prensiplerini kullanarak çalışır. Robotun üzerindeki kamera sürekli olarak yolu izler, sarı rengi ayıklar ve robotun yoldan ne kadar saptığını hesaplayarak tekerleklere dönüş komutu gönderir.

### Ana Bileşenler ve İlişkileri

| Dosya / Klasör | Görevi | İlişki |
| :--- | :--- | :--- |
| **`baslat.sh`** | Ana Başlatıcı | Tüm ortamı ayarlar, kodu derler ve simülasyonu tetikleyen dosyadır. |
| **`line_follower.py`** | Robotun Beyni | Kameradan görüntü alır, çizgiyi tespit eder ve hızı belirler. |
| **`simulation.launch.py`** | Orkestra Şefi | Gazebo'yu açar, robotu sahneye koyar ve tüm parçaları birbirine bağlar. |
| **`burger_camera.sdf`** | Robotun Gövdesi | Robotun fiziksel şekli, motorları ve sensörlerinin tanımıdır. |
| **`line_track.world`** | Yarış Pisti | Robotun içinde hareket ettiği sanal dünyayı ve sarı çizgiyi içerir. |

## 🛠 Kullanılan Teknolojiler

*   **ROS 2 (Jazzy Jalisco):** Robotun haberleşme altyapısı.
*   **Gazebo Harmonic:** 3D fiziksel simülasyon ortamı.
*   **OpenCV:** Görüntü işleme ve çizgi tespiti.
*   **Python:** Ana kontrol yazılımı.

## 🏁 Çalıştırma Adımları

Robotu başlatmak için terminalden ana dizine gidip şu komutu vermeniz yeterlidir:

```bash
bash baslat.sh
```

Bu komut sırasıyla şunları yapacaktır:
1. ROS 2 ayarlarını yükler.
2. Yazılan kodları derler (`colcon build`).
3. Gazebo simülasyon ortamını açar.
4. Çizgi takip algoritmasını (`line_follower.py`) başlatır.

## 🧠 Algoritma Nasıl Karar Veriyor?

Robotun beyni olan `line_follower.py`, **IMU (Açısal Veri)** ve gelişmiş görüntü işleme kullanarak şu durumlarda karar verir:

1.  **Normal Takip (Bağlantılı Yol):** Çizgi robotun hemen önündeyse (ayak ucunda), sadece o yolu takip eder. Diğer uzak çizgileri gürültü olarak görür ve görmezden gelir.
2.  **Kurtarma Modu (Kontrollü Geçiş):** Önündeki yol biterse, ileride gördüğü yolları değerlendirir. Ancak bir tam tur (360 derece) dönene kadar "geldiği yönü" (arkasını) pas geçer. Böylece döngüye girmeden yeni yollar aramaya öncelik verir.
3.  **Akılllı Arama (360 Derece):** Yol tamamen kaybolursa, robot kendi etrafında dönerek çevreyi tarar. IMU sayesinde ne kadar döndüğünü bilir. Eğer tam tur dönmesine rağmen yeni bir yol bulamazsa, geldiği yola geri girmesine izin verir.

### 🎨 Görsel Geri Bildirim Renkleri
Robotun neyi nasıl gördüğünü anlamak için ekran şu renklerle işaretlenir:
*   **Yeşil:** Aktif takip edilen, güvenli yol.
*   **Turkuaz:** Uzaktaki potansiyel yeni yol adayları.
*   **Mavi:** Pas geçilen, henüz değerlendirmeye alınmayan (genelde arkadaki) yollar.
*   **Kırmızı Nokta:** Robotun hedeflediği merkez noktası.

---
*Bu proje eğitim amaçlı, otonom sürüş temellerini anlamak için geliştirilmiştir.*
