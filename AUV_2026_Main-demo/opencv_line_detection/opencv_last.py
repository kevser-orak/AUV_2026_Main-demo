import cv2
import numpy as np
import os
from collections import deque

class UnderwaterTrackDetector:
    # confirm_threshold: Kararı onaylama gecikmesi (hızlı tepki için 12'den 4'e düşürüldü)
    # end_of_track_frames: Yol sonu algılamak için gereken ardışık kare sayısı
    def __init__(self, history_size=10, confirm_threshold=4, end_of_track_frames=10):
        self.confirm_threshold = confirm_threshold
        
        self.turn_candidate = "TAKIP"
        self.candidate_counter = 0
        self.active_decision = "TAKIP"
        self.decision_hist = deque(maxlen=history_size)

        self.end_of_track_frames = end_of_track_frames
        self.no_track_ahead_counter = 0

        self.smoothing_factor = 0.15
        self.smoothed_cx = -1
        self.smoothed_cy = -1

        # DUR kararını ezme (override) açısı
        self.ignore_dur_angle_threshold = 8.0

        self.clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))

    def detect_red_track(self, frame):
        h, w = frame.shape[:2]
        roi_top = int(h * 0.50)
        roi = frame[roi_top:h, :]

        # CLAHE İyileştirmesi
        lab = cv2.cvtColor(roi, cv2.COLOR_BGR2LAB)
        l_channel, a_channel, b_channel = cv2.split(lab)

        cl = self.clahe.apply(l_channel)
        limg = cv2.merge((cl, a_channel, b_channel))

        roi_enhanced = cv2.cvtColor(limg, cv2.COLOR_LAB2BGR)

        # HSV Maskeleme
        hsv = cv2.cvtColor(roi_enhanced, cv2.COLOR_BGR2HSV)

        # Daha karanlık ve solgun kırmızıları (gölgeler) yakalamak için genişletilmiş sınırlar
        lower_red1 = np.array([0, 15, 20]) # Düşük doygunluk (s/b) için 15'e çekildi
        upper_red1 = np.array([18, 255, 255]) # Üst sınır 23'e düşürüldü bu sınır azalırsa kırmızı tonları yakalar, artarsa turuncu tonları yakalar
        lower_red2 = np.array([150, 30, 30]) # Düşük doygunluk (s/b) için 30'a çekildi
        upper_red2 = np.array([180, 255, 255])

        mask1 = cv2.inRange(hsv, lower_red1, upper_red1)
        mask2 = cv2.inRange(hsv, lower_red2, upper_red2)
        red_mask = cv2.bitwise_or(mask1, mask2)

        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
        red_mask = cv2.morphologyEx(red_mask, cv2.MORPH_OPEN, kernel)
        red_mask = cv2.morphologyEx(red_mask, cv2.MORPH_DILATE, kernel, iterations=2)

        # Sadece ortadaki %50'lik alanı tara (sağdan %25, soldan %25 hariç)
        left_bound = int(w * 0.25)
        right_bound = int(w * 0.75)
        red_mask[:, :left_bound] = 0
        red_mask[:, right_bound:] = 0

        full_mask = np.zeros((h, w), dtype=np.uint8)
        full_mask[roi_top:h, :] = red_mask

        return full_mask, roi_top

    def evaluate_decision(self, mask, roi_top):
        h, w = mask.shape
        roi_height = h - roi_top

        contours, _ = cv2.findContours(mask[roi_top:h, :], cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return "PARKUR BULUNAMADI", []

        valid_contours = [c for c in contours if cv2.contourArea(c) > 300]
        if not valid_contours:
            return "PARKUR BULUNAMADI", []

        valid_contours = sorted(valid_contours, key=cv2.contourArea, reverse=True)
        top_contours = valid_contours[:2]

        m00 = 0
        m10 = 0
        m01 = 0
        
        for c in top_contours:
            M = cv2.moments(c)
            m00 += M["m00"]
            m10 += M["m10"]
            m01 += M["m01"]

        if m00 == 0:
            return "PARKUR BULUNAMADI", []

        current_cx = int(m10 / m00)
        current_cy = int(m01 / m00) + roi_top

        if self.smoothed_cx < 0:
            self.smoothed_cx = current_cx
            self.smoothed_cy = current_cy
        else:
            self.smoothed_cx = (self.smoothing_factor * current_cx) + ((1.0 - self.smoothing_factor) * self.smoothed_cx)
            self.smoothed_cy = (self.smoothing_factor * current_cy) + ((1.0 - self.smoothing_factor) * self.smoothed_cy)

        cx = int(round(self.smoothed_cx))
        cy = int(round(self.smoothed_cy))

        combined_contour = np.vstack(top_contours)

        topmost = tuple(combined_contour[combined_contour[:, :, 1].argmin()][0])
        bottommost = tuple(combined_contour[combined_contour[:, :, 1].argmax()][0])
        rightmost = tuple(combined_contour[combined_contour[:, :, 0].argmax()][0])
        leftmost = tuple(combined_contour[combined_contour[:, :, 0].argmin()][0])

        # --- EĞİM (AÇI) HESAPLAMA MANTIĞI ---
        # Yeni: Ekranın alt-ortası ile şeridin AĞIRLIK MERKEZİ (cx, cy) arasındaki açı
        camera_bottom_center_x = w // 2
        camera_bottom_center_y = h

        dx_path = cx - camera_bottom_center_x
        dy_path = camera_bottom_center_y - cy

        if dy_path == 0: 
            dy_path = 1

        path_angle = np.degrees(np.arctan2(dx_path, dy_path))

        # DUR karar çizgisi (%50)
        stop_line_roi = roi_height * 0.70

        # =================================================================
        # --- YOL SONU (DUR) ALGILAMA ---
        # =================================================================
        # Kırmızı şerit karar çizgisinin altında kalıyor VE
        # karar çizgisinin üstünde hiç kırmızı algılanmıyor → yol bitiyor
        
        # DUR çizgisinin üstündeki bölgede kırmızı var mı kontrol et
        stop_line_y = int(stop_line_roi)  # ROI koordinatlarında
        above_stop_mask = mask[roi_top:roi_top + stop_line_y, :]
        red_above_count = cv2.countNonZero(above_stop_mask) if stop_line_y > 0 else 0
        
        # Şerit tamamen DUR çizgisinin altında mı?
        stripe_below_stop = topmost[1] >= stop_line_y
        
        # Yol sonu koşulu: şerit DUR çizgisinin altında VE üstte kırmızı yok
        is_end_of_track = stripe_below_stop and (red_above_count < 200)
        
        if is_end_of_track:
            self.no_track_ahead_counter += 1
        else:
            self.no_track_ahead_counter = 0

        raw_decision = "TAKIP"

        # =================================================================
        # --- YOL SONU KONTROLÜ: Yeterli kare boyunca yol sonu algılandıysa DUR ---
        # =================================================================
        if self.no_track_ahead_counter >= self.end_of_track_frames:
            # GÜVENLİK ÖNLEMİ: Eğer araç şeride paralel değilse (açı hatası büyükse) DUR kararını ez ve TAKİP et.
            if abs(path_angle) > self.ignore_dur_angle_threshold:
                raw_decision = "TAKIP"
            else:
                raw_decision = "DUR"

        # Sayaç Filtresi
        if raw_decision == self.turn_candidate:
            self.candidate_counter += 1
        else:
            self.turn_candidate = raw_decision
            self.candidate_counter = 1

        if self.candidate_counter >= self.confirm_threshold:
            self.active_decision = self.turn_candidate

        return self.active_decision, [cx, cy, topmost, rightmost, leftmost, bottommost, path_angle, stop_line_roi, is_end_of_track]


def process_video(input_path, output_path):
    cap = cv2.VideoCapture(input_path)
    if not cap.isOpened():
        print(f"Hata: {input_path} videosu açılamadı.")
        return

    width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    fps = int(cap.get(cv2.CAP_PROP_FPS)) or 30

    output_dir = os.path.dirname(output_path)
    if output_dir and not os.path.exists(output_dir):
        os.makedirs(output_dir, exist_ok=True)

    out = cv2.VideoWriter(output_path, cv2.VideoWriter_fourcc(*'mp4v'), fps, (width, height))
    
    # Yeni eşikleri buradan kontrol edebilirsin
    detector = UnderwaterTrackDetector(history_size=10, confirm_threshold=4, end_of_track_frames=10)

    print("Video işleniyor...")

    while cap.isOpened():
        ret, frame = cap.read()
        if not ret:
            break

        mask, roi_top = detector.detect_red_track(frame)
        decision, pts = detector.evaluate_decision(mask, roi_top)

        result = frame.copy()

        overlay = result.copy()
        overlay[mask == 255] = (0, 255, 0)
        result = cv2.addWeighted(result, 0.7, overlay, 0.3, 0)

        # Üst ROI Çizgisi (Sarı)
        cv2.line(result, (0, roi_top), (width, roi_top), (0, 255, 255), 2)

        if pts and len(pts) >= 9:
            cx, cy = pts[0], pts[1]
            topmost = pts[2]
            bottommost = pts[5]
            path_angle = pts[6]
            stop_line_roi = pts[7]
            is_end_of_track = pts[8]

            # Dikey %25 ve %75 Sınır Çizgilerini Çiz (Mavi)
            left_bound = int(width * 0.25)
            right_bound = int(width * 0.75)
            cv2.line(result, (left_bound, 0), (left_bound, height), (255, 0, 0), 2)
            cv2.line(result, (right_bound, 0), (right_bound, height), (255, 0, 0), 2)
            cv2.putText(result, "%25 SINIR", (left_bound - 80, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 0), 2)
            cv2.putText(result, "%75 SINIR", (right_bound + 10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 0), 2)

            # DUR Karar Çizgisi (Kırmızı - %50)
            stop_line_frame_y = int(stop_line_roi + roi_top)
            cv2.line(result, (0, stop_line_frame_y), (width, stop_line_frame_y), (0, 0, 255), 2)
            cv2.putText(result, "DUR CIZGISI (%70)", (width - 220, stop_line_frame_y - 10), 
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2)

            # Eğimi mor çizgiyle göster (Aracın burnundan, şeridin merkezine)
            center_pt = (cx, cy)
            bot_adj = (width // 2, height)  # Ekranın alt ortası
            cv2.circle(result, center_pt, 6, (255, 0, 255), -1)
            cv2.circle(result, bot_adj, 6, (255, 0, 255), -1)
            cv2.line(result, bot_adj, center_pt, (255, 0, 255), 2)

            # Ekranda hesaplanan gerçek eğimi yazdır
            cv2.putText(result, f"SERIT EGIMI: {path_angle:.1f} deg", (40, 100),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 0, 255), 2)

            # Yol sonu uyarısı
            if is_end_of_track:
                cv2.putText(result, f"YOL SONU: {detector.no_track_ahead_counter}/{detector.end_of_track_frames}",
                            (40, 170), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)

        # OSD Karar Yazısı
        if decision == "TAKIP":
            color = (0, 255, 0)
        elif decision == "DUR":
            color = (0, 0, 255)  # Kırmızı - DUR
        else:
            color = (255, 255, 255)
        cv2.putText(result, f"KARAR: {decision}", (40, 60),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.2, color, 3)
        cv2.putText(result, f"Dogrulama: {detector.candidate_counter}/{detector.confirm_threshold}", 
                    (40, 135), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (200, 200, 200), 2)

        out.write(result)

    cap.release()
    out.release()
    print(f"İşlem tamamlandı! Kaydedilen dosya: {output_path}")

if __name__ == "__main__":
    input_video = "su_alti.mp4"
    output_video = "su_alti2.mp4"
    process_video(input_video, output_video)  
