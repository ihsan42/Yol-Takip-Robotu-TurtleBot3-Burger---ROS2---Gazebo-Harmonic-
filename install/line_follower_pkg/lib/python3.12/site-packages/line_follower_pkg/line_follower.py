#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, Imu
from geometry_msgs.msg import Twist
from cv_bridge import CvBridge
import cv2
import numpy as np
import math

class LineFollower(Node):
    def __init__(self):
        super().__init__('line_follower')
        
        # Abonelikler
        self.subscription = self.create_subscription(Image, '/camera/image_raw', self.image_callback, 10)
        self.imu_sub = self.create_subscription(Imu, '/imu', self.imu_callback, 10)
        
        # Yayıncı
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        
        self.bridge = CvBridge()
        
        # PD Kontrolcü Parametreleri
        self.kp = 0.005
        self.kd = 0.002
        self.last_error = 0
        
        # Dinamik Hız Kontrolü Parametreleri
        self.min_speed = 0.10        # Virajdaki güvenli hız
        self.max_speed = 0.40        # Düz yoldaki maksimum hız
        self.current_speed = 0.15    # Anlık hız (başlangıç)
        self.speed_increment = 0.005 # Hızlanma adımı (ivme)
        self.speed_decrement = 0.015 # Yavaşlama adımı (fren)
        self.angular_threshold = 0.3 # Viraj olarak kabul edilecek dönüş eşiği
        
        # Durum ve Kararlılık (Stabilization) Değişkenleri
        self.state = "FOLLOWING"
        self.is_searching = False
        self.current_yaw = 0.0
        self.prev_yaw = 0.0
        self.total_rotated = 0.0
        
        self.lost_frames = 0     # Yolun kayıp olduğu kare sayısı
        self.find_frames = 0     # Yolun tekrar bulunduğu kare sayısı
        self.STABILITY_THRESHOLD = 5 # Karar değiştirmek için gereken kare sayısı (Anlık titremeleri önler)
        
        # Görselleştirme Pencereleri
        cv2.namedWindow("Robot Ekranı (Ham)", cv2.WINDOW_NORMAL)
        cv2.resizeWindow("Robot Ekranı (Ham)", 400, 400)
        cv2.moveWindow("Robot Ekranı (Ham)", 1400, 50)
        
        cv2.namedWindow("Tespit Maskesi", cv2.WINDOW_NORMAL)
        cv2.resizeWindow("Tespit Maskesi", 400, 400)
        cv2.moveWindow("Tespit Maskesi", 1400, 450)

    def imu_callback(self, msg):
        # Quaternion'dan robotun dönüş açısını (yaw) hesapla
        q = msg.orientation
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        self.current_yaw = math.atan2(siny_cosp, cosy_cosp)
        
        # Arama modundaysak ne kadar döndüğümüzü ölç
        if self.is_searching:
            diff = self.current_yaw - self.prev_yaw
            if diff > math.pi: diff -= 2 * math.pi
            if diff < -math.pi: diff += 2 * math.pi
            self.total_rotated += abs(diff)
        
        self.prev_yaw = self.current_yaw

    def image_callback(self, msg):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f'Görüntü işlenemedi: {e}')
            return

        h, w, _ = cv_image.shape
        hsv = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)
        
        # Daha esnek sarı filtresi (Hata payı artırıldı, ışık değişimlerinden daha az etkilenir)
        lower_yellow = np.array([15, 50, 50]) 
        upper_yellow = np.array([40, 255, 255])
        full_mask = cv2.inRange(hsv, lower_yellow, upper_yellow)

        # Gürültü temizleme
        kernel = np.ones((5,5), np.uint8)
        full_mask = cv2.morphologyEx(full_mask, cv2.MORPH_OPEN, kernel)

        # 1. Yol Ayrıştırma (Bağlantı Kontrolü)
        safety_line = int(0.90 * h) # "Güvenlik Bölgesi" sınırı (Görüntünün en alt %10'u)
        cv2.line(cv_image, (0, safety_line), (w, safety_line), (0, 0, 255), 2) # Görsel kırmızı çizgi
        contours, _ = cv2.findContours(full_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        
        connected_path = None
        distant_candidate = None
        
        best_connected_area = 0
        best_distant_y = 0

        for cnt in contours:
            area = cv2.contourArea(cnt)
            if area < 100: continue
            
            x, y, cw, ch = cv2.boundingRect(cnt)
            # Eğer parçanın herhangi bir noktası Güvenlik Çizgisi'nin altındaysa bağlantılı kabul et
            is_connected = (y + ch) >= safety_line
            
            M = cv2.moments(cnt)
            if M['m00'] > 0:
                cx = int(M['m10'] / M['m00'])
                cy = int(M['m01'] / M['m00'])
                
                if is_connected and area > best_connected_area:
                    connected_path = (cx, cy, cnt)
                    best_connected_area = area
                elif not is_connected and y > best_distant_y:
                    distant_candidate = (cx, cy, cnt)
                    best_distant_y = y

        twist = Twist()
        twist.linear.x = 0.0 # Varsayılan olarak dur (Emniyet Freni)
        twist.angular.z = 0.0
        
        # 2. KARAR VE STABİLİZASYON MANTIĞI
        if connected_path:
            self.lost_frames = 0
            self.find_frames += 1
            
            # Yol sadece anlık görünmediyse, kararlı olması için bekle (Hysteresis)
            if self.find_frames >= self.STABILITY_THRESHOLD or self.state == "FOLLOWING":
                self.state = "FOLLOWING"
                self.is_searching = False
                self.total_rotated = 0.0
                
                cx, cy, cnt = connected_path
                error = cx - w / 2
                angular_z = - (self.kp * error + self.kd * (error - self.last_error))
                self.last_error = error
                
                # Dinamik Hız Hesaplama
                # Eğer direksiyon komutu yüksekse veya hata büyükse viraj vardır
                is_curvy = abs(angular_z) > self.angular_threshold or abs(error) > (w / 6)
                
                if is_curvy:
                    # Virajda hızı azalt
                    self.current_speed -= self.speed_decrement
                    if self.current_speed < self.min_speed:
                        self.current_speed = self.min_speed
                else:
                    # Düz yolda hızı artır
                    self.current_speed += self.speed_increment
                    if self.current_speed > self.max_speed:
                        self.current_speed = self.max_speed
                
                twist.linear.x = self.current_speed
                twist.angular.z = angular_z
                
                # Görsel: Aktif yol Yeşil
                cv2.drawContours(cv_image, [cnt], -1, (0, 255, 0), 2)
                cv2.circle(cv_image, (cx, cy), 10, (0, 0, 255), -1)
                
                # Bilgi Ekranı
                status_text = "DUZ YOL - HIZLANIYOR" if not is_curvy else "VIRAJ - YAVASLIYOR"
                color = (0, 255, 0) if not is_curvy else (0, 165, 255)
                cv2.putText(cv_image, f"{status_text}", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2)
                cv2.putText(cv_image, f"Hiz: {self.current_speed:.2f} m/s", (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
            else:
                self.hold_position(twist, cv_image)
                
        elif distant_candidate:
            cx, cy, cnt = distant_candidate
            self.find_frames = 0
            
            # 360 derece (yaklaşık 5.7 radyan) dönene kadar arkadaki yolları pas geç
            if self.is_searching and self.total_rotated < 5.7:
                cv2.drawContours(cv_image, [cnt], -1, (255, 0, 0), 2) # Pas geçilen yol Mavi
                self.continue_searching(twist, cv_image)
            else:
                self.state = "RECOVERING"
                error = cx - w / 2
                # Kurtarma sırasında DUR ve sadece oraya yönel (Sarı olmayan alanda ilerleme!)
                twist.linear.x = 0.0
                twist.angular.z = -0.02 * error # Daha hızlı yönel
                
                # Görsel: Kurtarma yolu Turkuaz
                cv2.drawContours(cv_image, [cnt], -1, (255, 255, 0), 2)
                cv2.putText(cv_image, "KURTARIYOR", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)
        else:
            self.lost_frames += 1
            self.find_frames = 0
            
            # Yol belirli bir süreden fazla kayıpsa aramaya başla (Anlık titremeyi önler)
            if self.lost_frames >= self.STABILITY_THRESHOLD or self.is_searching:
                self.continue_searching(twist, cv_image)
            else:
                self.hold_position(twist, cv_image)

        # Görüntüleri göster
        cv2.imshow("Robot Ekranı (Ham)", cv_image)
        cv2.imshow("Tespit Maskesi", full_mask)
        cv2.waitKey(1)
        self.publisher.publish(twist)

    def hold_position(self, twist, cv_image):
        # Karar verme aşamasında robotu yavaşlatarak titremeyi engelle
        twist.linear.x = 0.0
        twist.angular.z = 0.0
        cv2.putText(cv_image, "BEKLIYOR...", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)

    def continue_searching(self, twist, cv_image):
        if not self.is_searching:
            self.is_searching = True
            self.total_rotated = 0.0
            self.state = "SEARCHING"
            self.get_logger().info("Yol kayboldu, arama başlatıldı.")

        twist.linear.x = 0.0
        # En son saptığı yöne doğru daha yumuşak dönerek ara
        search_dir = 1.0 if self.last_error > 0 else -1.0
        twist.angular.z = -0.4 * search_dir 
        
        deg = int(math.degrees(self.total_rotated))
        cv2.putText(cv_image, f"ARANIYOR (Donus: {deg} deg)", (10, 30), 
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)

def main(args=None):
    rclpy.init(args=args)
    line_follower = LineFollower()
    try:
        rclpy.spin(line_follower)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        line_follower.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
