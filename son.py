import sys
import time
import json
import threading
import math
import zmq
import numpy as np
from scipy.optimize import linear_sum_assignment
from dronekit import connect, VehicleMode, LocationGlobalRelative
from pymavlink import mavutil

NODES = {
    "1": {"sitl": "tcp:127.0.0.1:8100", "pub": 5555, "subs": [5556, 5557, 5558]},
    "2": {"sitl": "tcp:127.0.0.1:8200", "pub": 5556, "subs": [5555, 5557, 5558]},
    "3": {"sitl": "tcp:127.0.0.1:8300", "pub": 5557, "subs": [5555, 5556, 5558]},
    "4": {"sitl": "tcp:127.0.0.1:8400", "pub": 5558, "subs": [5555, 5556, 5557]},
}

EXPECTED_SWARM_SIZE = 4   # Kalkış için beklenen İHA sayısı
TARGET_ALTITUDE = 15.0    # Hedef irtifa (Metre)

# Senkronizasyon Kademeleri (Race Condition önleyici seviyeler)
STATE_LEVELS = {
    "INIT": 0,
    "WAITING_SWARM": 1,
    "ARMED": 2,
    "TAKEOFF": 3,
    "AIRBORNE": 4,
    "MISSION": 5,
    "RTL": 6
}


class Drone:
    def __init__(self, drone_id):
        self.drone_id = str(drone_id)

        if self.drone_id not in NODES:
            raise ValueError(f"NODES icinde '{self.drone_id}' id'li bir drone tanimi yok.")

        self.config = NODES[self.drone_id]
        self.connection_string = self.config["sitl"]
        self.pub_port = self.config["pub"]
        self.sub_ports = self.config["subs"]

        self.vehicle = None
        self.state = "INIT"

        # Formasyon bayrakları
        self.squareFormation = False
        self.diamondFormation = False
        self.lineFormation = False
        self.vFormation = False

        # ==========================================================
        # FORMASYON, ROTASYON VE HIZ PARAMETRELERİ
        # ==========================================================
        self.formation_type = "auto"       # 'auto', 'square', 'triangle', 'line', 'v'
        self.formation_spacing = 5.0      # İHA'lar arası net mesafe: 5.0 Metre
        self.formation_heading = 0.0      # Formasyon açısı (0°: Kare, 45°: Baklava)
        self.active_formation_name = "KARE (0°)"
        
        # Hız Sınırları ve Konsensüs Parametreleri
        self.target_speed_mps = 5.0       # İstenen maksimum seyir hızı (5 m/s)
        self.velocity_gain = 0.15         # Hız eşitleme kazancı (kv)

        # Konum Consensus Kazancı ve Maksimum Esneme Limiti
        self.consensus_gain = 0.05        # Komşuluk uzlaşım katsayısı (kc)
        self.consensus_max_corr = 0.4     # Maksimum izin verilen consensus sapması (metre)

        # ==========================================================
        # DOKUNUŞ 2: CENTROID EMA (ALÇAK GEÇİREN FİLTRE) DEĞİŞKENLERİ
        # ==========================================================
        self.filtered_centroid = None     # Yumuşatılmış sürüklenme önleyici merkez
        self.centroid_alpha = 0.15        # Filtre katsayısı (0.15: ani sıçramaları filtreler)

        # ==========================================================
        # ROBOTİK YÖNELİM VE ATTITUDE (ROLL, PITCH, YAW) DEĞİŞKENLERİ
        # ==========================================================
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0
        self.target_yaw_deg = 0.0
        self.face_centroid_active = True  # Merkeze kilitlenme bayrağı

        # Kendi dronemuzu da activeDrones içine ekliyoruz
        self.activeDrones = {
            self.drone_id: {
                "lat": 0.0,
                "lon": 0.0,
                "alt": 0.0,
                "vx": 0.0,
                "vy": 0.0,
                "roll": 0.0,
                "pitch": 0.0,
                "yaw": 0.0,
                "state": self.state,
                "state_level": STATE_LEVELS[self.state],
                "last_seen": time.time(),
            }
        }
        self.lock = threading.Lock()
        self.heartbeat_timeout = 3.0

        # ZeroMQ Kurulumu
        self.context = zmq.Context()
        self.pub_socket = self.context.socket(zmq.PUB)
        self.pub_socket.bind(f"tcp://127.0.0.1:{self.pub_port}")

        self.sub_socket = self.context.socket(zmq.SUB)
        for sub_port in self.sub_ports:
            self.sub_socket.connect(f"tcp://127.0.0.1:{sub_port}")
        self.sub_socket.setsockopt_string(zmq.SUBSCRIBE, "")

        print(f"Drone {self.drone_id} initialized with connection string: {self.connection_string}")

    # ==========================================================
    # HIZ VE YÖNELİM SINIRLANDIRMA METODU
    # ==========================================================
    def configure_speed_limits(self):
        if self.vehicle is None:
            return

        try:
            speed_cms = int(self.target_speed_mps * 100) # 5.0 m/s -> 500 cm/s
            self.vehicle.parameters['WPNAV_SPEED'] = speed_cms
            self.vehicle.parameters['WPNAV_ACCEL'] = 150 # 1.5 m/s^2 yumuşak ivmelenme
            self.vehicle.groundspeed = self.target_speed_mps
            self.vehicle.parameters['RTL_ALT_FINAL'] = 0 # RTL'de yere inme garantisi
            self.vehicle.parameters['RTL_LOIT_TIME'] = 0

            # OTOPİLOTUN KAFASINA GÖRE DÖNMESİNİ ENGELLE:
            # 0: Otopilot burnu otomatik hedefe çevirmez, verdiğimiz yönelim kodunu korur
            self.vehicle.parameters['WP_YAW_BEHAVIOR'] = 0

            print(f"[HIZ LİMİTİ] Drone {self.drone_id}: Seyir hızı {self.target_speed_mps} m/s sabitlendi, WP_YAW_BEHAVIOR=0 ayarlandı.")
        except Exception as e:
            print(f"[UYARI] Drone {self.drone_id} hız parametresi güncellenemedi: {e}")

    # ==========================================================
    # ROBOTİK YÖNELİM: EULER DÖNÜŞÜMÜ VE ATTITUDE GÖNDERİMİ
    # ==========================================================
    @staticmethod
    def euler_to_quaternion(roll, pitch, yaw):
        """Roll, Pitch, Yaw (radyan) -> Quaternion [w, x, y, z] dönüşümü"""
        cr = math.cos(roll * 0.5)
        sr = math.sin(roll * 0.5)
        cp = math.cos(pitch * 0.5)
        sp = math.sin(pitch * 0.5)
        cy = math.cos(yaw * 0.5)
        sy = math.sin(yaw * 0.5)

        w = cr * cp * cy + sr * sp * sy
        x = sr * cp * cy - cr * sp * sy
        y = cr * cp * cy + sr * sp * sy
        z = cr * cp * sy - sr * sp * cy
        return [w, x, y, z]

    def send_attitude_target(self, roll_deg=0.0, pitch_deg=0.0, yaw_deg=None, thrust=0.5):
        """MAVLink SET_ATTITUDE_TARGET ile doğrudan yönelim açısı gönderme"""
        if self.vehicle is None:
            return

        roll_rad = math.radians(roll_deg)
        pitch_rad = math.radians(pitch_deg)
        yaw_rad = math.radians(yaw_deg) if yaw_deg is not None else self.yaw

        q = self.euler_to_quaternion(roll_rad, pitch_rad, yaw_rad)

        type_mask = 0b00000111

        msg = self.vehicle.message_factory.set_attitude_target_encode(
            0,
            0, 0,
            type_mask,
            q,
            0.0, 0.0, 0.0,
            thrust
        )
        self.vehicle.send_mavlink(msg)

    def set_condition_yaw(self, heading_deg, relative=False):
        """MAV_CMD_CONDITION_YAW ile en kısa açıdan (Shortest-Path) dönme ve 360 tur atmasını engelleme"""
        if self.vehicle is None:
            return

        if not relative:
            # Mevcut anlık yaw açısı (derece cinsinden)
            cur_yaw = math.degrees(self.vehicle.attitude.yaw) if self.vehicle.attitude else self.yaw
            
            # En kısa dönüş farkını hesapla (-180° ile +180° arası)
            diff = (heading_deg - cur_yaw + 180.0) % 360.0 - 180.0
            
            # 4 dereceden küçük mikro titreşimlerde komut gönderme (Deadband)
            if abs(diff) < 4.0:
                return

            direction = 1 if diff > 0 else -1  # 1: Saat yönü, -1: Saat yönünün tersi
            target_angle = abs(float(diff))
            is_relative = 1  # Bağıl fark kadar döneceğini bildiriyoruz
        else:
            target_angle = abs(float(heading_deg))
            direction = 1 if heading_deg >= 0 else -1
            is_relative = 1

        msg = self.vehicle.message_factory.command_long_encode(
            0, 0,
            mavutil.mavlink.MAV_CMD_CONDITION_YAW,
            0,
            target_angle,       # Param 1: Kaç derece dönecek
            25.0,               # Param 2: Dönüş hızı (deg/s) - sarsıntısız dönüş
            direction,          # Param 3: En kısa yön (-1 veya 1)
            is_relative,        # Param 4: 1 = Bağıl (Relative) dönüş
            0, 0, 0
        )
        self.vehicle.send_mavlink(msg)

    def set_yaw_to_centroid_smart(self, target_yaw_deg):
        """Merkez yönelimini çağıran fonksiyon"""
        self.set_condition_yaw(target_yaw_deg, relative=False)

    def calculate_bearing_to_centroid(self, my_east, my_north):
        """İHA'nın ENU konumundan sürünün GPS ağırlık merkezine bakan açıyı hesaplar"""
        d_east = -my_east
        d_north = -my_north
        bearing_rad = math.atan2(d_east, d_north)
        bearing_deg = (math.degrees(bearing_rad) + 360.0) % 360.0
        return round(bearing_deg, 2)

    # ==========================================================
    # PYMAVLINK: KONUM VE YÖNELİM KİLİTLİ HEDEF GÖNDERİMİ
    # ==========================================================
    def goto_global_gps_pymavlink(self, target_lat, target_lon, target_alt, vx=0.0, vy=0.0, vz=0.0, yaw_deg=None):
        if self.vehicle is None:
            return

        if yaw_deg is not None:
            type_mask = 0b0000011111111000
            yaw_rad = math.radians(yaw_deg)
        else:
            type_mask = 0b0000111111111000
            yaw_rad = 0.0

        msg = self.vehicle.message_factory.set_position_target_global_int_encode(
            0,
            0, 0,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            type_mask,
            int(target_lat * 1e7),
            int(target_lon * 1e7),
            float(target_alt),
            0, 0, 0,
            0, 0, 0,
            float(yaw_rad), 0.0
        )
        self.vehicle.send_mavlink(msg)

    # ==========================================================
    # KOORDİNAT DÖNÜŞÜM VE CENTROID HESAPLAMA METOTLARI
    # ==========================================================
    @staticmethod
    def gps_to_enu(lat, lon, alt, ref_lat, ref_lon, ref_alt):
        d_lat = lat - ref_lat
        d_lon = lon - ref_lon
        north = d_lat * 111139.0
        east = d_lon * 111320.0 * math.cos(math.radians(ref_lat))
        up = alt - ref_alt
        return east, north, up

    @staticmethod
    def enu_to_gps(east, north, up, ref_lat, ref_lon, ref_alt):
        lat = ref_lat + (north / 111139.0)
        lon = ref_lon + (east / (111320.0 * math.cos(math.radians(ref_lat))))
        alt = ref_alt + up
        return lat, lon, alt

    def get_swarm_centroid_and_enu(self):
        with self.lock:
            snapshot = dict(self.activeDrones)

        if not snapshot:
            return None, {}

        n = len(snapshot)
        raw_lat = sum(d["lat"] for d in snapshot.values()) / n
        raw_lon = sum(d["lon"] for d in snapshot.values()) / n
        raw_alt = sum(d["alt"] for d in snapshot.values()) / n

        # Centroid Üzerinde EMA (Alçak Geçiren Filtre)
        if self.filtered_centroid is None:
            self.filtered_centroid = {
                "lat": raw_lat,
                "lon": raw_lon,
                "alt": raw_alt
            }
        else:
            alpha = self.centroid_alpha
            self.filtered_centroid["lat"] = (1.0 - alpha) * self.filtered_centroid["lat"] + alpha * raw_lat
            self.filtered_centroid["lon"] = (1.0 - alpha) * self.filtered_centroid["lon"] + alpha * raw_lon
            self.filtered_centroid["alt"] = (1.0 - alpha) * self.filtered_centroid["alt"] + alpha * raw_alt

        centroid_lat = self.filtered_centroid["lat"]
        centroid_lon = self.filtered_centroid["lon"]
        centroid_alt = self.filtered_centroid["alt"]

        swarm_enu = {}
        for d_id, data in snapshot.items():
            x, y, z = self.gps_to_enu(
                data["lat"], data["lon"], data["alt"],
                centroid_lat, centroid_lon, centroid_alt
            )
            swarm_enu[d_id] = {
                "x_east": round(x, 2),
                "y_north": round(y, 2),
                "z_up": round(z, 2),
                "vx": data.get("vx", 0.0),
                "vy": data.get("vy", 0.0)
            }

        centroid = {
            "lat": centroid_lat,
            "lon": centroid_lon,
            "alt": round(centroid_alt, 2)
        }
        return centroid, swarm_enu

    # ==========================================================
    # DİNAMİK GRAF TOPOLOJİSİ VE LAPLACIAN (L = D - A)
    # ==========================================================
    def compute_laplacian(self):
        with self.lock:
            active_ids = sorted(list(self.activeDrones.keys()))

        N = len(active_ids)
        if N < 2:
            return active_ids, None, None, 0.0, False

        A = np.ones((N, N)) - np.eye(N)
        D = np.diag(np.sum(A, axis=1))
        L = D - A

        eigvals = np.sort(np.real(np.linalg.eigvals(L)))
        lambda_2 = float(eigvals[1])
        is_connected = lambda_2 > 1e-4

        return active_ids, A, L, lambda_2, is_connected

    # ==========================================================
    # PARAMETRİK FORMASYON ŞABLONLARI VE 2D ROTASYON
    # ==========================================================
    @staticmethod
    def rotate_2d(points, heading_deg):
        theta = math.radians(heading_deg)
        cos_t = math.cos(theta)
        sin_t = math.sin(theta)

        rotated_points = []
        for x, y in points:
            x_rot = x * cos_t - y * sin_t
            y_rot = x * sin_t + y * cos_t
            rotated_points.append((round(x_rot, 2), round(y_rot, 2)))
        return rotated_points

    def generate_formation_targets(self, N=None):
        if N is None:
            with self.lock:
                N = len(self.activeDrones)

        if N == 0:
            return []

        s = self.formation_spacing
        shape = self.formation_type

        if shape == "auto":
            if N == 4:
                shape = "square"
            elif N == 3:
                shape = "triangle"
            elif N == 2:
                shape = "line"
            else:
                shape = "v"

        base_points = []

        if shape == "square" and N == 4:
            d = s / 2.0
            base_points = [
                (-d,  d),
                ( d,  d),
                ( d, -d),
                (-d, -d)
            ]
        elif shape == "triangle" and N == 3:
            r = s / math.sqrt(3)
            base_points = [
                (0.0, r),
                (r * math.cos(math.radians(210)), r * math.sin(math.radians(210))),
                (r * math.cos(math.radians(330)), r * math.sin(math.radians(330)))
            ]
        elif shape == "line":
            for i in range(N):
                x = (i - (N - 1) / 2.0) * s
                base_points.append((x, 0.0))
        elif shape == "v":
            base_points.append((0.0, (N - 1) * s * 0.3))
            for i in range(1, N):
                side = -1 if i % 2 == 1 else 1
                row = (i + 1) // 2
                base_points.append((side * row * s * 0.7, ((N - 1) * s * 0.3) - (row * s * 0.7)))
        else:
            for i in range(N):
                angle = 2 * math.pi * i / N
                base_points.append(((s * 0.8) * math.cos(angle), (s * 0.8) * math.sin(angle)))

        return self.rotate_2d(base_points, self.formation_heading)

    # ==========================================================
    # HUNGARIAN ALGORİTMASI İLE OPTİMAL HEDEF EŞLEŞTİRMESİ
    # ==========================================================
    @staticmethod
    def solve_hungarian_assignment(current_positions, target_positions):
        N = len(current_positions)
        if N == 0 or len(target_positions) != N:
            return {}

        cost_matrix = np.zeros((N, N))
        for i in range(N):
            cur_x, cur_y = current_positions[i]
            for j in range(N):
                tar_x, tar_y = target_positions[j]
                cost_matrix[i, j] = math.hypot(cur_x - tar_x, cur_y - tar_y)

        row_ind, col_ind = linear_sum_assignment(cost_matrix)
        return {r: c for r, c in zip(row_ind, col_ind)}

    # ==========================================================
    # 1. VE 2. DERECE LAPLACIAN CONSENSUS (FİLTRELİ VE SALINIMSIZ)
    # ==========================================================
    def compute_laplacian_consensus(self, active_ids, swarm_enu, targets_enu, assignment, L):
        N = len(active_ids)
        if N < 2 or L is None or self.drone_id not in active_ids:
            return np.array([0.0, 0.0]), np.array([0.0, 0.0])

        my_idx = active_ids.index(self.drone_id)

        relative_positions = np.zeros((N, 2))
        velocities = np.zeros((N, 2))

        for idx, d_id in enumerate(active_ids):
            cur_x = swarm_enu[d_id]["x_east"]
            cur_y = swarm_enu[d_id]["y_north"]
            assigned_tgt_idx = assignment.get(idx, idx)
            off_x, off_y = targets_enu[assigned_tgt_idx]
            relative_positions[idx] = [cur_x - off_x, cur_y - off_y]
            
            velocities[idx] = [swarm_enu[d_id]["vy"], swarm_enu[d_id]["vx"]]

        # 1. Konum Düzeltmesi (Position Consensus)
        laplacian_pos_diff = np.dot(L[my_idx], relative_positions)
        pos_correction = -self.consensus_gain * laplacian_pos_diff

        # 2. Hız Eşitlemesi (Velocity Consensus)
        laplacian_vel_diff = np.dot(L[my_idx], velocities)
        vel_alignment = -self.velocity_gain * laplacian_vel_diff

        # Sürünün ortalama ortak hızı
        swarm_common_vel = np.mean(velocities, axis=0)

        # 0.3 m/s altındaki mikro sensör titreşimlerini filtrele (Deadband)
        if np.linalg.norm(swarm_common_vel) < 0.3:
            swarm_common_vel = np.array([0.0, 0.0])

        target_velocity = swarm_common_vel + vel_alignment

        # Konum için Deadband kontrolü (50 cm tolerans)
        my_assigned_idx = assignment.get(my_idx, my_idx)
        my_target = targets_enu[my_assigned_idx]
        dist_to_target = math.hypot(
            swarm_enu[self.drone_id]["x_east"] - my_target[0],
            swarm_enu[self.drone_id]["y_north"] - my_target[1]
        )
        if dist_to_target < 0.5:
            pos_correction = np.array([0.0, 0.0])

        # Clamping
        corr_mag = np.linalg.norm(pos_correction)
        if corr_mag > self.consensus_max_corr:
            pos_correction = (pos_correction / corr_mag) * self.consensus_max_corr

        return pos_correction, target_velocity

    # ==========================================================
    # SENKRONİZE KALKIŞ VE DAĞITIK GÖREV MOTORU (FSM)
    # ==========================================================
    def set_state(self, new_state):
        self.state = new_state
        with self.lock:
            if self.drone_id in self.activeDrones:
                self.activeDrones[self.drone_id]["state"] = new_state
                self.activeDrones[self.drone_id]["state_level"] = STATE_LEVELS[new_state]

    def mission_controller(self):
        print(f"[FSM] Drone {self.drone_id}: Otopilot EKF ve GPS bekleniyor...")

        while self.vehicle is None or not self.vehicle.is_armable:
            time.sleep(1)

        self.configure_speed_limits()

        print(f"[FSM] Drone {self.drone_id}: Otopilot hazır! Sürü üyeleri bekleniyor...")
        self.set_state("WAITING_SWARM")

        # 1. Aşama: Sürü üyelerini bekle
        while True:
            with self.lock:
                count = len(self.activeDrones)
            if count >= EXPECTED_SWARM_SIZE:
                print(f"[FSM] Drone {self.drone_id}: Sürü toplandı ({count}/{EXPECTED_SWARM_SIZE}). GUIDED moduna geçiliyor.")
                break
            time.sleep(1)

        # 2. Aşama: GUIDED ve ARM
        self.vehicle.mode = VehicleMode("GUIDED")
        while self.vehicle.mode.name != "GUIDED":
            time.sleep(0.3)

        self.vehicle.armed = True
        while not self.vehicle.armed:
            print(f"[FSM] Drone {self.drone_id}: Motorların devreye girmesi bekleniyor...")
            time.sleep(0.5)

        self.set_state("ARMED")
        print(f"[FSM] Drone {self.drone_id}: MOTORLAR ARM OLDU! Sürünün ARM olması bekleniyor...")

        # 3. Aşama: Bariyer Senkronizasyonu
        while True:
            with self.lock:
                all_ready_to_takeoff = all(
                    d.get("state_level", 0) >= STATE_LEVELS["ARMED"] 
                    for d in self.activeDrones.values()
                )
                count = len(self.activeDrones)

            if all_ready_to_takeoff and count >= EXPECTED_SWARM_SIZE:
                print(f"[FSM] Drone {self.drone_id}: TÜM DRONE'LAR HAZIR! EŞZAMANLI KALKIŞ BAŞLADI!")
                break
            time.sleep(0.2)

        # 4. Aşama: Eşzamanlı Takeoff
        self.set_state("TAKEOFF")
        self.vehicle.simple_takeoff(TARGET_ALTITUDE)

        while True:
            current_alt = self.vehicle.location.global_relative_frame.alt
            if current_alt >= TARGET_ALTITUDE * 0.95:
                print(f"[FSM] Drone {self.drone_id}: 15 metre irtifaya ulaşıldı!")
                if self.vehicle.attitude:
                    self.yaw = self.vehicle.attitude.yaw
                break
            time.sleep(0.5)

        self.set_state("AIRBORNE")

        # 5. Aşama: Havada Bekleme Kilidi
        print(f"[FSM] Drone {self.drone_id}: Havada kilitlendi. Diğer drone'ların tırmanması bekleniyor...")
        while True:
            with self.lock:
                all_airborne = all(
                    d.get("state_level", 0) >= STATE_LEVELS["AIRBORNE"] 
                    for d in self.activeDrones.values()
                )
            if all_airborne:
                print(f"[FSM] Drone {self.drone_id}: TÜM SÜRÜ HAVADA! Dinamik Formasyon Döngüsü Başlatılıyor.")
                break
            time.sleep(0.5)

        self.set_state("MISSION")

        # 6. Aşama: Dinamik Formasyon ve Ortak Sürü Hareketi
        while True:
            if self.state == "RTL":
                time.sleep(2)
                continue

            cycle = int(time.time() // 10) % 2
            if cycle == 0:
                self.formation_heading = 0.0
                self.active_formation_name = "KARE (0°)"
                self.squareFormation = True
                self.diamondFormation = False
            else:
                self.formation_heading = 45.0
                self.active_formation_name = "BAKLAVA DİLİMİ (45°)"
                self.squareFormation = False
                self.diamondFormation = True

            centroid, swarm_enu = self.get_swarm_centroid_and_enu()
            active_ids, _, L, _, _ = self.compute_laplacian()
            targets_enu = self.generate_formation_targets(len(active_ids))

            if centroid and self.drone_id in active_ids and len(targets_enu) == len(active_ids):
                current_enu_list = [
                    (swarm_enu[d_id]["x_east"], swarm_enu[d_id]["y_north"])
                    for d_id in active_ids
                ]

                # 1. Hungarian Ataması
                assignment = self.solve_hungarian_assignment(current_enu_list, targets_enu)

                # 2. 1. ve 2. Derece Consensus (Gürültü Filtreli)
                pos_corr, target_vel = self.compute_laplacian_consensus(
                    active_ids, swarm_enu, targets_enu, assignment, L
                )

                my_idx = active_ids.index(self.drone_id)
                assigned_target_idx = assignment[my_idx]
                target_east, target_north = targets_enu[assigned_target_idx]

                final_east = target_east + pos_corr[0]
                final_north = target_north + pos_corr[1]

                # 3. GPS Çevrimi
                target_lat, target_lon, _ = self.enu_to_gps(
                    final_east, final_north, 0.0,
                    centroid["lat"], centroid["lon"], centroid["alt"]
                )

                # 3.5. Hedefe Mesafe Ölçümü ve Deadband Kontrolü
                dist_to_target = math.hypot(
                    swarm_enu[self.drone_id]["x_east"] - final_east,
                    swarm_enu[self.drone_id]["y_north"] - final_north
                )

                # 4. Robotik Yönelim Hesaplama (GPS Ağırlık Merkezine Bakış)
                if self.face_centroid_active:
                    my_cur_east = swarm_enu[self.drone_id]["x_east"]
                    my_cur_north = swarm_enu[self.drone_id]["y_north"]
                    dist_to_center = math.hypot(my_cur_east, my_cur_north)

                    # Merkez tekillik koruması: Drone merkeze 0.8m'den yakınsa yaw açısını çılgınca döndürme
                    if dist_to_center > 0.8:
                        self.target_yaw_deg = self.calculate_bearing_to_centroid(my_cur_east, my_cur_north)

                # Araç hedefe 40 cm'den yakınsa yeni komut göndermeyi kesip yerinde sabit tutuyoruz
                if dist_to_target > 0.40:
                    self.goto_global_gps_pymavlink(
                        target_lat, target_lon, TARGET_ALTITUDE,
                        vx=target_vel[1], vy=target_vel[0], vz=0.0,
                        yaw_deg=self.target_yaw_deg
                    )
                else:
                    # Noktada sabitken de merkeze en kısa açıdan yönelimi korur
                    if self.face_centroid_active:
                        self.set_condition_yaw(self.target_yaw_deg)

            time.sleep(0.5)

    # ==========================================================
    # HABERLEŞME VE HEARTBEAT
    # ==========================================================
    def connect_vehicle(self):
        print(f"Drone {self.drone_id} vehicle'a baglaniyor: {self.connection_string} ...")
        try:
            self.vehicle = connect(self.connection_string, wait_ready=True, timeout=30)
            print(f"Drone {self.drone_id} vehicle'a baglandi.")
        except Exception as e:
            print(f"Drone {self.drone_id} baglanti hatasi: {e}")
            self.vehicle = None

    def publish(self):
        while True:
            try:
                if self.vehicle is not None:
                    loc = self.vehicle.location.global_relative_frame
                    lat = loc.lat if loc.lat is not None else 0.0
                    lon = loc.lon if loc.lon is not None else 0.0
                    alt = round(loc.alt, 2) if loc.alt is not None else 0.0
                    
                    vel = self.vehicle.velocity
                    vx = round(vel[0], 2) if vel is not None and vel[0] is not None else 0.0
                    vy = round(vel[1], 2) if vel is not None and vel[1] is not None else 0.0

                    att = self.vehicle.attitude
                    if att is not None:
                        self.roll = round(math.degrees(att.roll), 2)
                        self.pitch = round(math.degrees(att.pitch), 2)
                        self.yaw = round(math.degrees(att.yaw), 2)
                else:
                    with self.lock:
                        me = self.activeDrones[self.drone_id]
                    lat, lon, alt = me["lat"], me["lon"], me["alt"]
                    vx, vy = me.get("vx", 0.0), me.get("vy", 0.0)
                    self.roll = me.get("roll", 0.0)
                    self.pitch = me.get("pitch", 0.0)
                    self.yaw = me.get("yaw", 0.0)

                message = {
                    "id": self.drone_id,
                    "lat": lat,
                    "lon": lon,
                    "alt": alt,
                    "vx": vx,
                    "vy": vy,
                    "roll": self.roll,
                    "pitch": self.pitch,
                    "yaw": self.yaw,
                    "state": self.state,
                    "state_level": STATE_LEVELS.get(self.state, 0)
                }
                self.pub_socket.send_json(message)

                with self.lock:
                    self.activeDrones[self.drone_id] = {
                        "lat": lat,
                        "lon": lon,
                        "alt": alt,
                        "vx": vx,
                        "vy": vy,
                        "roll": self.roll,
                        "pitch": self.pitch,
                        "yaw": self.yaw,
                        "state": self.state,
                        "state_level": STATE_LEVELS.get(self.state, 0),
                        "last_seen": time.time(),
                    }
            except Exception as e:
                print(f"Drone {self.drone_id} publish hatasi: {e}")

            time.sleep(0.5)

    def subscribe(self):
        while True:
            try:
                message = self.sub_socket.recv_json()
                drone_id = str(message["id"])

                with self.lock:
                    self.activeDrones[drone_id] = {
                        "lat": message["lat"],
                        "lon": message["lon"],
                        "alt": message.get("alt", 0.0),
                        "vx": message.get("vx", 0.0),
                        "vy": message.get("vy", 0.0),
                        "roll": message.get("roll", 0.0),
                        "pitch": message.get("pitch", 0.0),
                        "yaw": message.get("yaw", 0.0),
                        "state": message.get("state", "INIT"),
                        "state_level": message.get("state_level", 0),
                        "last_seen": time.time(),
                    }
            except Exception as e:
                print(f"Drone {self.drone_id} subscribe hatasi: {e}")

    def heartbeat_watcher(self):
        while True:
            time.sleep(1)
            now = time.time()
            with self.lock:
                expired = [
                    d_id for d_id, info in self.activeDrones.items()
                    if d_id != self.drone_id and now - info["last_seen"] > self.heartbeat_timeout
                ]
                for d_id in expired:
                    del self.activeDrones[d_id]
                    print(f"\n[UYARI] Drone {self.drone_id}: {d_id} zaman asimina ugradi, cikartildi.")
                
                active_count = len(self.activeDrones)

            if self.state in ["AIRBORNE", "MISSION"]:
                if active_count <= 1:
                    if self.vehicle and self.vehicle.mode.name != 'RTL':
                        print(f"\n[FAILSAFE] Drone {self.drone_id}: Sürü bağlantısı KOPTU! RTL moduna geçiliyor.")
                        self.set_state("RTL")
                        self.vehicle.mode = VehicleMode('RTL')
                
                elif self.vehicle and self.vehicle.battery.level is not None and self.vehicle.battery.level < 15:
                    if self.vehicle and self.vehicle.mode.name != 'RTL':
                        print(f"\n[FAILSAFE] Drone {self.drone_id}: Kritik batarya! RTL moduna geçiliyor.")
                        self.set_state("RTL")
                        self.vehicle.mode = VehicleMode('RTL')

    def print_status(self):
        centroid, swarm_enu = self.get_swarm_centroid_and_enu()
        active_ids, A, L, lambda_2, is_connected = self.compute_laplacian()
        targets = self.generate_formation_targets(len(active_ids))
        time_left = 10 - (int(time.time()) % 10)

        with self.lock:
            snapshot = dict(self.activeDrones)

        print(f"\n{'='*75}")
        print(f"--- Drone {self.drone_id} | Durum: [{self.state}] | Sürü: {len(snapshot)} İHA ---")
        if centroid:
            print(f"Centroid (Merkez): Lat={centroid['lat']:.6f}, Lon={centroid['lon']:.6f}, Alt={centroid['alt']}m")
        
        durum_str = "BAĞLI (Consensus Yakınsar)" if is_connected else "KOPUK (Riskli!)"
        print(f"Topoloji Grafı: Düğümler={active_ids} | Fiedler Değeri (λ₂)={lambda_2:.2f} [{durum_str}]")
        print(f"Aktif Formasyon: {self.active_formation_name} (Sonraki Geçişe: {time_left}s) | Aralık: {self.formation_spacing}m | Hız: {self.target_speed_mps}m/s")
        print(f"Robotik Yönelim: Roll={self.roll:+.1f}° | Pitch={self.pitch:+.1f}° | Yaw={self.yaw:+.1f}° (Hedef Merkez Yaw: {self.target_yaw_deg:.1f}°)")

        if L is not None:
            print(f"Laplacian (L):\n{L}")

        if len(active_ids) == len(targets) and len(targets) > 0 and L is not None:
            current_enu_list = [(swarm_enu[d]["x_east"], swarm_enu[d]["y_north"]) for d in active_ids]
            assignment = self.solve_hungarian_assignment(current_enu_list, targets)
            assign_str = ", ".join([f"İHA-{active_ids[r]} -> Nokta-{assignment[r]}" for r in range(len(active_ids))])
            
            pos_corr, target_vel = self.compute_laplacian_consensus(active_ids, swarm_enu, targets, assignment, L)
            print(f"Hungarian Eşleşmesi: {assign_str}")
            print(f"Sürü Hedef Hızı (V_Doğu, V_Kuzey): ({target_vel[0]:+.2f} m/s, {target_vel[1]:+.2f} m/s)")

        print(f"{'-'*75}")
        for d_id, info in sorted(snapshot.items()):
            enu = swarm_enu.get(d_id, {"x_east": 0.0, "y_north": 0.0, "z_up": 0.0})
            gecikme = time.time() - info['last_seen']
            print(f" Drone {d_id} -> Durum: {info.get('state', 'N/A'):<10} | "
                  f"Yönelim (Y/P/R): ({info.get('yaw', 0.0):+5.1f}°, {info.get('pitch', 0.0):+4.1f}°, {info.get('roll', 0.0):+4.1f}°) | "
                  f"ENU: ({enu['x_east']:+5.1f}m, {enu['y_north']:+5.1f}m) | Gecikme: {gecikme:.1f}s")
        print(f"{'='*75}")

    def start(self):
        t1 = threading.Thread(target=self.publish, daemon=True)
        t2 = threading.Thread(target=self.subscribe, daemon=True)
        t3 = threading.Thread(target=self.heartbeat_watcher, daemon=True)
        t4 = threading.Thread(target=self.mission_controller, daemon=True)

        t1.start()
        t2.start()
        t3.start()
        t4.start()

        return [t1, t2, t3, t4]


def run_single(drone_id):
    if drone_id not in NODES:
        print(f"Hata: '{drone_id}' NODES icinde tanimli degil. Gecerli id'ler: {list(NODES.keys())}")
        sys.exit(1)

    drone = Drone(drone_id)
    drone.connect_vehicle()
    drone.start()

    try:
        while True:
            time.sleep(2)
            drone.print_status()
    except KeyboardInterrupt:
        print(f"Drone {drone_id} sonlandiriliyor...")
        sys.exit(0)


def run_all():
    drones = [Drone(d_id) for d_id in NODES]

    for d in drones:
        d.connect_vehicle()
        d.start()

    try:
        while True:
            time.sleep(2)
            for d in drones:
                d.print_status()
    except KeyboardInterrupt:
        print("Program sonlandiriliyor...")
        sys.exit(0)


def main():
    if len(sys.argv) > 1:
        drone_id = sys.argv[1]
        run_single(drone_id)
    else:
        run_all()


if __name__ == "__main__":
    main()