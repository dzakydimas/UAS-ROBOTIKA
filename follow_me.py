"""
Robot Follow Me (Asisten Pengikut Manusia) - EAS Robotika
Kompatibel langsung dengan Robot.ino (tanpa ubah hardware / firmware):
  '0' = Berhenti
  '1' = Maju
  '2' = Belok Kiri  (delay 200ms di ESP32)
  '3' = Belok Kanan (delay 200ms di ESP32)
  '4' = Mundur

Kontrol Keyboard (saat jendela kamera aktif):
  SPACE : Pause / Resume (Emergency Stop -> kirim '0')
  C     : Ganti kamera (misal Webcam Laptop <-> Kamera HP Windows)
  L     : Kunci ulang (re-lock) target ke orang paling dekat/tengah
  D     : Toggle Auto-Stop saat target diam ON/OFF
  T     : Toggle mode belok ON/OFF (Mode Penuh vs Maju-Mundur Saja)
  B     : Toggle mundur otomatis ON/OFF (default OFF agar tidak mundur saat diam)
  F     : Flip kamera horizontal (mirror)
  Q/ESC : Berhenti dan keluar rapi
"""

import argparse
import math
import os
import subprocess
import time
import cv2
import numpy as np
import serial as s
from serial.tools import list_ports
from ultralytics import YOLO

# ==============================================================================
# KONFIGURASI UTAMA (Bisa disesuaikan dengan kondisi ruangan & kamera)
# ==============================================================================
# "auto" akan otomatis mencari port ESP32 (CP210x / CH340 / USB Serial),
# atau isi manual misalnya "COM3" / "COM11".
DEFAULT_PORT = "auto"
BAUDRATE = 115200

# Kamera:
#   0 -> biasanya webcam laptop bawaan
#   1 (atau 2) -> kamera HP lewat Windows (Phone Link / Link to Windows) atau USB webcam
#   "http://192.168.1.10:8080/video" -> jika sewaktu-waktu pakai IP Webcam
DEFAULT_CAMERA = 0
FRAME_WIDTH = 640
FRAME_HEIGHT = 480
MAX_PROCESS_DIM = 720       # Batas resolusi proses agar YOLO tetap kencang di kamera HP HD
MAX_CAMERA_SCAN = 5         # Jumlah index kamera (0..4) saat ganti kamera dengan tombol 'C'
CAMERA_WAIT_TIMEOUT = 20.0  # Detik toleransi menunggu HP saat klik "Izinkan" / ganti kamera depan-belakang

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
MODEL_PATH = os.path.join(SCRIPT_DIR, "yolov8n.pt")
CONF_THRESHOLD = 0.50       # Minimal confidence deteksi manusia

# Zona horizontal (proporsi lebar frame 0.0 kiri .. 1.0 kanan)
# Deadzone 0.20 artinya area tengah adalah 0.30 s.d. 0.70 (robot tidak goyang saat target diam)
CENTER_DEADZONE = 0.20

# Ambang jarak berdasarkan proporsi tinggi bounding box terhadap tinggi frame
# Kalibrasi dari foto uji di kelas:
#   - Gambar 1 (dekat ~80%..90%)  -> BERHENTI total (tidak maju/belok)
#   - Gambar 2 (agak jauh ~57%)   -> MULAI JALAN mengikuti sampai mendekati ~78%
FOLLOW_HEIGHT_RATIO = 0.70    # < 70% tinggi layar -> mulai jalan mengikuti lagi
STOP_HEIGHT_RATIO = 0.78      # >= 78% tinggi layar -> jarak dekat, BERHENTI total
BACKWARD_HEIGHT_RATIO = 0.94  # >= 94% tinggi layar -> mundur (hanya jika tombol 'B' ON)
DEFAULT_ALLOW_BACKWARD = False

# Auto-Stop saat target diam (default OFF agar saat target menjauh ke ~57% lalu berhenti,
# robot tetap maju menyusul sampai jarak berhenti >= 78%; bisa dinyalakan via tombol 'D').
DEFAULT_STOP_WHEN_STILL = False
STILL_DURATION = 0.80         # Detik diam sebelum robot berhenti (jika 'D' ON)
STILL_MOVE_THRESHOLD = 0.045  # Toleransi getaran kotak YOLO (4.5% dari ukuran frame)

# Pengaturan belok khusus menyesuaikan delay(200..250) di Robot.ino / arduino.ino:
# PULSE_TURN = True mengirim '2' lalu '0' agar robot belok tepat 1 langkah lalu berhenti,
# sehingga tidak kebablasan berputar terus-menerus.
PULSE_TURN = True
TURN_SETTLE_SECONDS = 0.40    # 0.20..0.25s belok di ESP32 + 0.15s jeda stabilisasi kamera

# Waktu toleransi jika deteksi orang sempat hilang sesaat (detik)
TARGET_STOP_GRACE = 0.35      # Lebih dari ini tanpa deteksi -> kirim STOP ('0')
TARGET_LOST_TIMEOUT = 1.50    # Lebih dari ini -> lepas kunci target


# ==============================================================================
# KOMUNIKASI SERIAL DENGAN ROBOT.INO
# ==============================================================================
def detect_esp32_port() -> str | None:
    """Mencari otomatis port USB-Serial ESP32 (CP210x, CH340, FTDI, dll.)."""
    keywords = ("cp210", "silicon labs", "ch340", "ch9102", "ftdi", "usb serial", "uart")
    for p in list_ports.comports():
        desc = f"{p.description} {p.manufacturer or ''}".lower()
        if any(k in desc for k in keywords):
            return p.device
    return None


class RobotController:
    CMD_LABELS = {
        "0": "BERHENTI",
        "1": "MAJU",
        "2": "BELOK KIRI",
        "3": "BELOK KANAN",
        "4": "MUNDUR",
    }

    def __init__(self, port: str, baudrate: int, simulate: bool = False, pulse_turn: bool = True):
        if port.lower() == "auto" and not simulate:
            detected = detect_esp32_port()
            if detected:
                print(f"[AUTO-PORT] ESP32 terdeteksi otomatis di {detected}.")
                port = detected
            else:
                print("[AUTO-PORT] Port USB ESP32 tidak ditemukan otomatis.")
        self.port = port
        self.baudrate = baudrate
        self.simulate = simulate
        self.pulse_turn = pulse_turn
        self.ser = None

        self.last_cmd = "0"
        self.display_cmd = "0"
        self.display_until = 0.0
        self.busy_until = 0.0
        self.stop_confirm_at = 0.0

        if not self.simulate and self.port.lower() != "auto":
            try:
                self.ser = s.Serial(port, baudrate, timeout=0.1)
                print(f"[OK] Terhubung ke {port} @ {baudrate} baud.")
                # Beri waktu ESP32 selesai reset/inisialisasi serial
                time.sleep(1.5)
                self.ser.reset_input_buffer()
                self._write_raw(b"0")
            except Exception as exc:
                print(f"[PERINGATAN] Gagal membuka port {port}: {exc}")
                print("[INFO] Otomatis masuk ke MODE SIMULASI (kamera tetap jalan tanpa kirim serial).")
                print("       Hubungkan robot lalu jalankan ulang, atau gunakan --port COMx.")
                self.simulate = True
        else:
            self.simulate = True
            print("[INFO] Berjalan dalam MODE SIMULASI (tanpa koneksi serial).")

    @property
    def connected(self) -> bool:
        return (not self.simulate) and (self.ser is not None) and self.ser.is_open

    def _write_raw(self, payload: bytes) -> None:
        if not self.connected:
            return
        try:
            # Bersihkan buffer balasan Serial.println() dari ESP32 agar tidak menumpuk
            if self.ser.in_waiting > 0:
                self.ser.reset_input_buffer()
            self.ser.write(payload)
        except Exception as exc:
            print(f"[ERROR] Gagal menulis ke serial: {exc}")

    def send(self, cmd: str, force: bool = False) -> None:
        now = time.monotonic()

        # Perintah BERHENTI ('0') selalu diprioritaskan untuk keselamatan
        if cmd == "0":
            if force or self.last_cmd != "0":
                self._write_raw(b"0")
                print("[SERIAL] Kirim '0' (BERHENTI)")
                self.last_cmd = "0"
                # Jadwalkan 1x konfirmasi ulang '0' setelah 0.25s agar tidak terlewat
                # jika ESP32 barusan selesai menjalankan delay() belok
                self.stop_confirm_at = now + 0.25
                if force or now >= self.display_until:
                    self.display_cmd = "0"
                if force:
                    self.busy_until = 0.0
            elif self.stop_confirm_at > 0.0 and now >= self.stop_confirm_at:
                self._write_raw(b"0")
                self.stop_confirm_at = 0.0
            return

        self.stop_confirm_at = 0.0

        # Tunggu hingga gerakan belok (delay 200..250ms ESP32) selesai sebelum kirim perintah baru
        if not force and now < self.busy_until:
            return

        # Perintah belok ('2' kiri, '3' kanan)
        if cmd in ("2", "3"):
            if self.pulse_turn:
                # Kirim perintah belok + segera antrekan '0' di RX buffer ESP32:
                # ESP32 akan belok 1 langkah lalu langsung berhenti.
                self._write_raw(cmd.encode("ascii") + b"0")
                print(f"[SERIAL] Kirim '{cmd}' ({self.CMD_LABELS[cmd]} pulse)")
                self.last_cmd = "0"
                self.display_cmd = cmd
                self.display_until = now + TURN_SETTLE_SECONDS
                self.busy_until = now + TURN_SETTLE_SECONDS
            else:
                if force or self.last_cmd != cmd:
                    self._write_raw(cmd.encode("ascii"))
                    print(f"[SERIAL] Kirim '{cmd}' ({self.CMD_LABELS[cmd]})")
                    self.last_cmd = cmd
                    self.display_cmd = cmd
                    self.busy_until = now + 0.25
            return

        # Perintah maju ('1') atau mundur ('4')
        if cmd in ("1", "4"):
            if force or self.last_cmd != cmd:
                self._write_raw(cmd.encode("ascii"))
                print(f"[SERIAL] Kirim '{cmd}' ({self.CMD_LABELS[cmd]})")
                self.last_cmd = cmd
            self.display_cmd = cmd

    def get_active_cmd(self) -> str:
        if time.monotonic() < self.display_until:
            return self.display_cmd
        return self.last_cmd

    def get_label(self) -> str:
        cmd = self.get_active_cmd()
        return f"{self.CMD_LABELS.get(cmd, 'UNKNOWN')} [{cmd}]"

    def close(self) -> None:
        if self.connected:
            try:
                self._write_raw(b"0")
                time.sleep(0.05)
                self.ser.close()
                print("[OK] Robot dihentikan dan port serial ditutup rapi.")
            except Exception as exc:
                print(f"[PERINGATAN] Error saat menutup serial: {exc}")


# ==============================================================================
# PELACAK TARGET SATU ORANG (ZERO EXTRA DEPENDENCY)
# ==============================================================================
def calc_iou(box_a, box_b) -> float:
    ax1, ay1, ax2, ay2 = box_a
    bx1, by1, bx2, by2 = box_b
    ix1, iy1 = max(ax1, bx1), max(ay1, by1)
    ix2, iy2 = min(ax2, bx2), min(ay2, by2)
    inter = max(0, ix2 - ix1) * max(0, iy2 - iy1)
    if inter <= 0:
        return 0.0
    area_a = max(1, (ax2 - ax1) * (ay2 - ay1))
    area_b = max(1, (bx2 - bx1) * (by2 - by1))
    return inter / float(area_a + area_b - inter)


class PersonLocker:
    """Mengunci 1 orang target & mendeteksi apakah target sedang diam di kamera."""

    def __init__(self, lost_timeout: float = TARGET_LOST_TIMEOUT):
        self.lost_timeout = lost_timeout
        self.locked_box = None
        self.last_seen_time = 0.0
        self.motion_history = []  # list of (timestamp, cx_norm, cy_norm, h_ratio)

    def reset(self) -> None:
        self.locked_box = None
        self.last_seen_time = 0.0
        self.motion_history.clear()

    def clear_motion(self) -> None:
        self.motion_history.clear()

    def record_motion(self, det, frame_w: int, frame_h: int) -> None:
        now = time.monotonic()
        x1, y1, x2, y2, _ = det
        cx_norm = ((x1 + x2) / 2.0) / float(frame_w)
        cy_norm = ((y1 + y2) / 2.0) / float(frame_h)
        h_ratio = (y2 - y1) / float(frame_h)
        self.motion_history.append((now, cx_norm, cy_norm, h_ratio))
        cutoff = now - STILL_DURATION
        while self.motion_history and self.motion_history[0][0] < cutoff:
            self.motion_history.pop(0)

    def is_target_still(self) -> bool:
        if len(self.motion_history) < 3:
            return False
        span = self.motion_history[-1][0] - self.motion_history[0][0]
        if span < STILL_DURATION * 0.80:
            return False
        cxs = [m[1] for m in self.motion_history]
        cys = [m[2] for m in self.motion_history]
        hs = [m[3] for m in self.motion_history]
        max_change = max(max(cxs) - min(cxs), max(cys) - min(cys), max(hs) - min(hs))
        return max_change < STILL_MOVE_THRESHOLD

    def update(self, detections, frame_w: int, frame_h: int):
        """
        detections: list of (x1, y1, x2, y2, conf)
        Return: (target_box_or_None, is_visible_now)
        """
        now = time.monotonic()

        if not detections:
            if self.locked_box is not None and (now - self.last_seen_time) > self.lost_timeout:
                self.reset()
            return None, False

        # Jika belum ada target terkunci -> pilih orang yang paling dekat & dekat tengah
        if self.locked_box is None:
            best_det = max(
                detections,
                key=lambda d: ((d[3] - d[1]) / frame_h)
                - 0.6 * abs(((d[0] + d[2]) / 2.0) / frame_w - 0.5),
            )
            self.locked_box = best_det[:4]
            self.last_seen_time = now
            self.motion_history.clear()
            self.record_motion(best_det, frame_w, frame_h)
            return best_det, True

        # Cocokkan deteksi baru dengan posisi target sebelumnya (IoU + jarak pusat)
        lx1, ly1, lx2, ly2 = self.locked_box
        lcx, lcy = (lx1 + lx2) / 2.0, (ly1 + ly2) / 2.0
        diag = math.hypot(frame_w, frame_h)

        best_match = None
        best_score = -1e9
        for det in detections:
            box = det[:4]
            iou = calc_iou(self.locked_box, box)
            cx, cy = (box[0] + box[2]) / 2.0, (box[1] + box[3]) / 2.0
            dist_norm = math.hypot(cx - lcx, cy - lcy) / diag

            if iou > 0.10 or dist_norm < 0.25:
                score = iou - 0.7 * dist_norm
                if score > best_score:
                    best_score = score
                    best_match = det

        if best_match is not None:
            self.locked_box = best_match[:4]
            self.last_seen_time = now
            self.record_motion(best_match, frame_w, frame_h)
            return best_match, True

        # Target terkunci tidak terlihat pada frame ini
        if (now - self.last_seen_time) > self.lost_timeout:
            self.reset()
        return None, False


# ==============================================================================
# LOGIKA KEPUTUSAN FOLLOW ME
# ==============================================================================
def decide_command(
    target_det,
    locker: PersonLocker,
    frame_w: int,
    frame_h: int,
    paused: bool,
    allow_turn: bool,
    allow_backward: bool,
    stop_when_still: bool,
    prev_distance_state: str,
):
    """
    Menghasilkan (cmd, alasan_teks, distance_state_baru).
    """
    if paused:
        return "0", "PAUSED (Tekan SPACE untuk mulai)", "0"

    if target_det is None:
        if locker.locked_box is not None and (time.monotonic() - locker.last_seen_time) < TARGET_STOP_GRACE:
            return prev_distance_state, "Target sempat tertutup, menahan...", prev_distance_state
        return "0", "Tidak ada target -> Berhenti", "0"

    x1, y1, x2, y2, _ = target_det
    cx_norm = ((x1 + x2) / 2.0) / frame_w
    height_ratio = (y2 - y1) / float(frame_h)

    # 1. Jika target diam di kamera (hanya jika tombol 'D' ON) -> otomatis BERHENTI
    if stop_when_still and locker.is_target_still():
        return "0", f"Target diam ({int(height_ratio * 100)}%) -> Berhenti", "0"

    # 2. Prioritas keselamatan: jika target sangat dekat -> mundur (jika 'B' ON) atau berhenti
    if height_ratio >= BACKWARD_HEIGHT_RATIO and allow_backward:
        return "4", f"Terlalu dekat ({int(height_ratio * 100)}%) -> Mundur", "4"

    # 3. Zona berhenti total (seperti Gambar 1, >= 78%): berhenti, tidak mengikuti/belok
    if height_ratio >= STOP_HEIGHT_RATIO:
        return "0", f"Jarak dekat ({int(height_ratio * 100)}%) -> Berhenti", "0"

    # 4. Hysteresis: jika baru saja berhenti, tunggu sampai target menjauh (< 70%) baru jalan lagi
    if prev_distance_state == "0" and height_ratio >= FOLLOW_HEIGHT_RATIO:
        return "0", f"Standby ({int(height_ratio * 100)}%, jalan jika <{int(FOLLOW_HEIGHT_RATIO * 100)}%)", "0"

    # 5. Target sudah cukup jauh (seperti Gambar 2, ~57%) -> mulai jalan mengikuti!
    left_limit = 0.5 - CENTER_DEADZONE
    right_limit = 0.5 + CENTER_DEADZONE
    if allow_turn:
        if cx_norm < left_limit:
            return "2", f"Target di kiri ({int(height_ratio * 100)}%) -> Belok Kiri", "1"
        if cx_norm > right_limit:
            return "3", f"Target di kanan ({int(height_ratio * 100)}%) -> Belok Kanan", "1"

    return "1", f"Mengikuti target ({int(height_ratio * 100)}%) -> Maju", "1"


# ==============================================================================
# TAMPILAN HUD OVERLAY DI OPENCV
# ==============================================================================
def draw_hud(
    frame,
    detections,
    target_det,
    robot: RobotController,
    reason: str,
    paused: bool,
    allow_turn: bool,
    allow_backward: bool,
    stop_when_still: bool,
    fps: float,
    cam_label: str,
):
    h, w = frame.shape[:2]

    # Garis zona KIRI | TENGAH | KANAN
    if allow_turn:
        left_x = int((0.5 - CENTER_DEADZONE) * w)
        right_x = int((0.5 + CENTER_DEADZONE) * w)
        cv2.line(frame, (left_x, 55), (left_x, h - 35), (200, 200, 80), 1)
        cv2.line(frame, (right_x, 55), (right_x, h - 35), (200, 200, 80), 1)
        cv2.putText(frame, "KIRI", (12, 80), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (200, 200, 80), 1)
        cv2.putText(frame, "TENGAH", (w // 2 - 35, 80), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (200, 200, 80), 1)
        cv2.putText(frame, "KANAN", (w - 75, 80), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (200, 200, 80), 1)

    # Gambar semua orang yang terdeteksi
    for det in detections:
        x1, y1, x2, y2, conf = det
        is_target = target_det is not None and det[:4] == target_det[:4]
        if is_target:
            color = (0, 255, 0) if not paused else (0, 215, 255)
            thickness = 3
            ratio_pct = int(((y2 - y1) / float(h)) * 100)
            label = f"TARGET {conf:.2f} | Tinggi {ratio_pct}%"
            cx, cy = (x1 + x2) // 2, (y1 + y2) // 2
            cv2.circle(frame, (cx, cy), 6, color, -1)
            cv2.arrowedLine(frame, (w // 2, h // 2), (cx, cy), color, 2, tipLength=0.2)
        else:
            color = (140, 140, 140)
            thickness = 1
            label = f"Orang lain ({conf:.2f})"

        cv2.rectangle(frame, (x1, y1), (x2, y2), color, thickness)
        cv2.putText(frame, label, (x1, max(70, y1 - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)

    # Panel atas (status robot)
    cv2.rectangle(frame, (0, 0), (w, 55), (25, 25, 25), -1)
    serial_txt = f"{robot.port}:OK" if robot.connected else "SIMULASI"
    serial_col = (0, 230, 118) if robot.connected else (0, 165, 255)
    cv2.putText(frame, serial_txt, (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.50, serial_col, 2)

    mode_txt = "PAUSED" if paused else "AKTIF"
    mode_col = (0, 165, 255) if paused else (0, 255, 0)
    cv2.putText(frame, mode_txt, (125, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.50, mode_col, 2)

    turn_txt = "Blk:ON" if allow_turn else "Blk:OFF"
    back_txt = "Mdr:ON" if allow_backward else "Mdr:OFF"
    still_txt = "Diam:ON" if stop_when_still else "Diam:OFF"
    cv2.putText(frame, f"{cam_label} | {still_txt} | {turn_txt} | {back_txt} | {fps:.0f}FPS", (195, 22),
                cv2.FONT_HERSHEY_SIMPLEX, 0.38, (220, 220, 220), 1)

    cmd_txt = f"Aksi: {robot.get_label()} - {reason}"
    cv2.putText(frame, cmd_txt, (10, 46), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (255, 255, 255), 1)

    # Panel bawah (tombol pintas)
    cv2.rectangle(frame, (0, h - 30), (w, h), (25, 25, 25), -1)
    cv2.putText(
        frame,
        "[SPACE] Play/Pause [C] Cam [D] DiamStop [L] Lock [T] Belok [B] Mundur [F] Flip [Q] Exit",
        (6, h - 10),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.37,
        (210, 210, 210),
        1,
    )


# ==============================================================================
# MANAJEMEN KAMERA (DUKUNG KAMERA HP WINDOWS / PHONE LINK)
# ==============================================================================
def parse_camera_source(raw: str):
    return int(raw) if raw.isdigit() else raw


def open_camera(source):
    """
    Membuka kamera dengan backend Windows Media Foundation (CAP_MSMF) dulu
    karena Kamera HP bawaan Windows 11 (Link to Windows / Phone Link) berjalan via MSMF.
    """
    if isinstance(source, int):
        cap = cv2.VideoCapture(source, cv2.CAP_MSMF)
        if not cap.isOpened():
            cap.release()
            cap = cv2.VideoCapture(source)
    else:
        cap = cv2.VideoCapture(source)

    if cap.isOpened():
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, FRAME_WIDTH)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, FRAME_HEIGHT)
    return cap


def list_cameras() -> None:
    print("=== DAFTAR PERANGKAT KAMERA WINDOWS ===")
    try:
        ps = subprocess.run(
            [
                "powershell",
                "-NoProfile",
                "-Command",
                "Get-CimInstance Win32_PnPEntity | Where-Object { $_.PNPClass -in 'Camera','Image' } | Select-Object -ExpandProperty Name",
            ],
            capture_output=True,
            text=True,
            timeout=5,
        )
        names = [line.strip() for line in ps.stdout.splitlines() if line.strip()]
        if names:
            for idx, name in enumerate(names):
                print(f"  Device #{idx}: {name}")
        else:
            print("  (Tidak ada nama perangkat terbaca dari Windows)")
    except Exception:
        print("  (Lewati pembacaan nama perangkat Windows)")

    print("\n=== PROBE INDEX KAMERA OPENCV (CAP_MSMF) ===")
    found = False
    for idx in range(MAX_CAMERA_SCAN):
        cap = cv2.VideoCapture(idx, cv2.CAP_MSMF)
        if cap.isOpened():
            w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
            h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
            print(f"  --camera {idx}  -> TERDETEKSI ({w}x{h})")
            found = True
        cap.release()
    if not found:
        print("  Tidak ada kamera yang terdeteksi.")
    print("\nJalankan dengan: python follow_me.py --camera <INDEX>")


def resize_for_processing(frame):
    """Kecilkan frame HD dari kamera HP agar YOLO tetap responsif & pas di layar."""
    h, w = frame.shape[:2]
    max_dim = max(h, w)
    if max_dim > MAX_PROCESS_DIM:
        scale = MAX_PROCESS_DIM / float(max_dim)
        frame = cv2.resize(frame, (int(w * scale), int(h * scale)))
    return frame


def make_waiting_frame(cam_label: str, elapsed: float):
    img = np.zeros((480, 640, 3), dtype=np.uint8)
    cv2.putText(img, f"Menunggu kamera ({cam_label})...", (95, 195),
                cv2.FONT_HERSHEY_SIMPLEX, 0.85, (0, 215, 255), 2)
    cv2.putText(img, "Jika pakai Kamera HP Windows (Phone Link):", (95, 240),
                cv2.FONT_HERSHEY_SIMPLEX, 0.58, (220, 220, 220), 1)
    cv2.putText(img, "-> Ketuk notifikasi 'Izinkan / Mulai' di HP kamu", (95, 270),
                cv2.FONT_HERSHEY_SIMPLEX, 0.58, (0, 255, 150), 1)
    cv2.putText(img, f"Waktu tunggu: {elapsed:.1f}s / {CAMERA_WAIT_TIMEOUT:.0f}s  |  [C] Ganti Cam  [Q] Keluar",
                (75, 330), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (180, 180, 180), 1)
    return img


def cycle_camera(current_source, current_cap):
    """Pindah ke index kamera berikutnya (0 -> 1 -> 2 -> ... -> 0)."""
    if current_cap is not None:
        current_cap.release()

    start_idx = (current_source + 1) if isinstance(current_source, int) else 0
    for offset in range(MAX_CAMERA_SCAN):
        candidate = (start_idx + offset) % MAX_CAMERA_SCAN
        print(f"[KAMERA] Mencoba kamera index {candidate} ...")
        cap = open_camera(candidate)
        if cap.isOpened():
            print(f"[KAMERA] Berhasil pindah ke kamera index {candidate}.")
            return candidate, cap
        cap.release()

    print("[PERINGATAN] Tidak menemukan kamera lain, kembali ke sumber awal.")
    return current_source, open_camera(current_source)


# ==============================================================================
# PROGRAM UTAMA
# ==============================================================================
def main():
    parser = argparse.ArgumentParser(description="Robot Follow Me (YOLOv8 + ESP32 Serial)")
    parser.add_argument("--port", default=DEFAULT_PORT, help="Port serial ESP32 (contoh: COM11)")
    parser.add_argument(
        "--camera",
        default=str(DEFAULT_CAMERA),
        help="Index kamera (0=webcam laptop, 1/2=Kamera HP Windows) atau URL IP Webcam",
    )
    parser.add_argument("--list-cameras", action="store_true", help="Tampilkan daftar kamera yang tersedia lalu keluar")
    parser.add_argument("--model", default=MODEL_PATH, help="Path model YOLOv8 (default: yolov8n.pt)")
    parser.add_argument("--simulate", action="store_true", help="Jalankan tanpa koneksi serial")
    parser.add_argument("--no-turn", action="store_true", help="Matikan belok kiri/kanan (maju-mundur saja)")
    parser.add_argument("--allow-backward", action="store_true", help="Aktifkan mundur otomatis saat target sangat dekat")
    parser.add_argument("--no-still-stop", action="store_true", help="Matikan fitur auto-stop saat target diam")
    parser.add_argument("--flip", action="store_true", help="Balik gambar kamera secara horizontal")
    args = parser.parse_args()

    if args.list_cameras:
        list_cameras()
        return

    cam_source = parse_camera_source(args.camera)
    print(f"[KAMERA] Membuka kamera: {cam_source} ...")
    cap = open_camera(cam_source)

    if not cap.isOpened():
        print(f"[ERROR] Gagal membuka kamera: {cam_source}")
        print("        Coba jalankan: python follow_me.py --list-cameras")
        return

    print(f"[INFO] Memuat model {args.model} ...")
    model = YOLO(args.model)

    robot = RobotController(args.port, BAUDRATE, simulate=args.simulate, pulse_turn=PULSE_TURN)
    locker = PersonLocker(lost_timeout=TARGET_LOST_TIMEOUT)

    # Mulai dalam keadaan PAUSED demi keamanan (tekan SPACE untuk mengaktifkan follow)
    paused = True
    allow_turn = not args.no_turn
    allow_backward = DEFAULT_ALLOW_BACKWARD or args.allow_backward
    stop_when_still = DEFAULT_STOP_WHEN_STILL and (not args.no_still_stop)
    flip_camera = args.flip
    prev_distance_state = "0"
    prev_time = time.monotonic()
    empty_frame_since = None

    print("\n=== ROBOT FOLLOW ME SIAP ===")
    print("Robot dimulai dalam mode PAUSED demi keamanan.")
    print("Tips Kamera HP Windows: tekan tombol 'C' untuk pindah antara Webcam Laptop <-> Kamera HP.")
    print("Tekan SPACE di jendela kamera untuk mulai mengikuti, atau Q untuk keluar.\n")

    try:
        while True:
            cam_label = f"Cam:{cam_source}" if isinstance(cam_source, int) else "Cam:URL"
            ok, frame = cap.read()

            if not ok or frame is None:
                # Kamera HP Windows bisa jeda beberapa detik saat klik "Izinkan" atau ganti depan/belakang
                robot.send("0", force=True)
                now = time.monotonic()
                if empty_frame_since is None:
                    empty_frame_since = now
                    print(f"[INFO] Menunggu stream dari {cam_label}... (cek notifikasi di HP jika pakai Windows Phone Link)")
                elapsed = now - empty_frame_since

                cv2.imshow("Robot Follow Me - EAS Robotika", make_waiting_frame(cam_label, elapsed))
                key = cv2.waitKey(100) & 0xFF
                if key in (ord("q"), ord("Q"), 27):
                    break
                elif key in (ord("c"), ord("C")):
                    cam_source, cap = cycle_camera(cam_source, cap)
                    locker.reset()
                    empty_frame_since = None
                    continue

                if elapsed > CAMERA_WAIT_TIMEOUT:
                    print(f"[ERROR] Timeout menunggu frame dari {cam_label}. Coba tekan 'C' atau cek koneksi kamera HP.")
                    break
                continue

            empty_frame_since = None
            frame = resize_for_processing(frame)

            if flip_camera:
                frame = cv2.flip(frame, 1)

            h, w = frame.shape[:2]

            # Deteksi khusus kelas 0 ('person')
            results = model(frame, classes=[0], conf=CONF_THRESHOLD, verbose=False)
            detections = []
            for box in results[0].boxes:
                x1, y1, x2, y2 = map(int, box.xyxy[0].tolist())
                conf = float(box.conf[0])
                detections.append((x1, y1, x2, y2, conf))

            # Kunci 1 orang target
            target_det, _ = locker.update(detections, w, h)

            # Tentukan perintah gerak
            cmd, reason, prev_distance_state = decide_command(
                target_det=target_det,
                locker=locker,
                frame_w=w,
                frame_h=h,
                paused=paused,
                allow_turn=allow_turn,
                allow_backward=allow_backward,
                stop_when_still=stop_when_still,
                prev_distance_state=prev_distance_state,
            )
            robot.send(cmd)

            # Hitung FPS
            now = time.monotonic()
            fps = 1.0 / max(1e-6, now - prev_time)
            prev_time = now

            # Gambar HUD
            draw_hud(
                frame=frame,
                detections=detections,
                target_det=target_det,
                robot=robot,
                reason=reason,
                paused=paused,
                allow_turn=allow_turn,
                allow_backward=allow_backward,
                stop_when_still=stop_when_still,
                fps=fps,
                cam_label=cam_label,
            )
            cv2.imshow("Robot Follow Me - EAS Robotika", frame)

            # Kontrol keyboard OpenCV
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), ord("Q"), 27):  # Q atau ESC
                break
            elif key == ord(" "):  # SPACE: Pause / Resume
                paused = not paused
                locker.clear_motion()
                if paused:
                    robot.send("0", force=True)
                    prev_distance_state = "0"
                    print("[STATE] PAUSED -> Robot berhenti.")
                else:
                    print("[STATE] FOLLOW AKTIF -> Robot mulai mengikuti.")
            elif key in (ord("d"), ord("D")):
                stop_when_still = not stop_when_still
                locker.clear_motion()
                print(f"[MODE] Auto-Stop saat target diam: {'ON' if stop_when_still else 'OFF'}")
            elif key in (ord("c"), ord("C")):  # C: Ganti kamera (Laptop <-> HP Windows)
                robot.send("0", force=True)
                paused = True
                prev_distance_state = "0"
                cam_source, cap = cycle_camera(cam_source, cap)
                locker.reset()
                empty_frame_since = None
                print("[STATE] Robot otomatis PAUSED saat ganti kamera. Tekan SPACE jika sudah siap.")
            elif key in (ord("l"), ord("L")):
                locker.reset()
                print("[TARGET] Kunci target di-reset, mencari orang terdekat di tengah...")
            elif key in (ord("t"), ord("T")):
                allow_turn = not allow_turn
                robot.send("0", force=True)
                print(f"[MODE] Belok kiri/kanan: {'ON' if allow_turn else 'OFF (Maju-Mundur saja)'}")
            elif key in (ord("b"), ord("B")):
                allow_backward = not allow_backward
                print(f"[MODE] Mundur otomatis: {'ON' if allow_backward else 'OFF'}")
            elif key in (ord("f"), ord("F")):
                flip_camera = not flip_camera
                print(f"[KAMERA] Flip horizontal: {'ON' if flip_camera else 'OFF'}")

    except KeyboardInterrupt:
        print("\n[INFO] Dihentikan oleh pengguna (Ctrl+C).")
    finally:
        robot.close()
        if cap is not None:
            cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
