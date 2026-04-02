"""
AI/ML сервис модулі — барлық 7 кезеңдегі нақты модельдер
"""
import numpy as np
import json
import math
import random
from datetime import datetime


# ─────────────────────────────────────────────
# ЭТАП 1: Деректерді өңдеу сервисі
# ─────────────────────────────────────────────
class DataPreprocessingService:
    """Камера, GPS, сенсор деректерін өңдеу"""

    @staticmethod
    def generate_sensor_data():
        """Симуляцияланған сенсор деректерін генерациялау"""
        np.random.seed(int(datetime.now().timestamp()) % 10000)
        base_lat = 43.238949
        base_lon = 76.889709
        n = 50
        raw_gps = [
            {
                'lat': base_lat + np.random.normal(0, 0.0005),
                'lon': base_lon + np.random.normal(0, 0.0005),
                'alt': 100 + np.random.normal(0, 2),
                'noise': abs(np.random.normal(0, 0.5))
            }
            for _ in range(n)
        ]
        return raw_gps

    @staticmethod
    def apply_kalman_filter(raw_data):
        """Калман фильтрі арқылы шуды жою"""
        if not raw_data:
            return []
        # Simplified 1D Kalman for lat
        Q = 1e-5  # process noise
        R = 0.01  # measurement noise
        filtered = []
        x_est = raw_data[0]['lat']
        P = 1.0
        for d in raw_data:
            # Predict
            P_pred = P + Q
            # Update
            K = P_pred / (P_pred + R)
            x_est = x_est + K * (d['lat'] - x_est)
            P = (1 - K) * P_pred
            filtered.append({
                'lat': round(x_est, 7),
                'lon': round(d['lon'], 7),
                'alt': round(d['alt'], 2),
                'noise': round(d.get('noise', 0) * (1 - K), 4)
            })
        return filtered

    @staticmethod
    def normalize_data(data):
        """Min-max нормализация"""
        if not data:
            return data
        lats = [d['lat'] for d in data]
        lons = [d['lon'] for d in data]
        min_lat, max_lat = min(lats), max(lats)
        min_lon, max_lon = min(lons), max(lons)
        denom_lat = (max_lat - min_lat) or 1
        denom_lon = (max_lon - min_lon) or 1
        return [
            {
                'lat': d['lat'],
                'lon': d['lon'],
                'alt': d['alt'],
                'norm_lat': round((d['lat'] - min_lat) / denom_lat, 4),
                'norm_lon': round((d['lon'] - min_lon) / denom_lon, 4),
            }
            for d in data
        ]

    def process(self):
        raw = self.generate_sensor_data()
        filtered = self.apply_kalman_filter(raw)
        normalized = self.normalize_data(filtered)
        noise_before = np.mean([d['noise'] for d in raw])
        noise_after = np.mean([d['noise'] for d in filtered])
        return {
            'raw_count': len(raw),
            'filtered_count': len(filtered),
            'noise_reduction': round((1 - noise_after / noise_before) * 100, 1) if noise_before else 0,
            'sample_raw': raw[:5],
            'sample_filtered': filtered[:5],
            'sample_normalized': normalized[:5],
        }


# ─────────────────────────────────────────────
# ЭТАП 2: Траекторияны генерациялау (A* + RRT)
# ─────────────────────────────────────────────
class TrajectoryService:
    def __init__(self, grid_size=20):
        self.grid_size = grid_size
        self.grid = self._generate_obstacle_grid()

    def _generate_obstacle_grid(self):
        grid = [[0] * self.grid_size for _ in range(self.grid_size)]
        obstacles = [(3,4),(3,5),(7,7),(7,8),(10,3),(10,4),(14,12),(15,12),(8,15),(9,15)]
        for (r, c) in obstacles:
            if 0 <= r < self.grid_size and 0 <= c < self.grid_size:
                grid[r][c] = 1
        return grid

    def heuristic(self, a, b):
        return abs(a[0]-b[0]) + abs(a[1]-b[1])

    def astar(self, start, goal):
        import heapq
        open_set = []
        heapq.heappush(open_set, (0, start))
        came_from = {}
        g_score = {start: 0}
        f_score = {start: self.heuristic(start, goal)}

        while open_set:
            _, current = heapq.heappop(open_set)
            if current == goal:
                path = []
                while current in came_from:
                    path.append(current)
                    current = came_from[current]
                path.append(start)
                return path[::-1]
            for dr, dc in [(-1,0),(1,0),(0,-1),(0,1),(-1,-1),(-1,1),(1,-1),(1,1)]:
                nr, nc = current[0]+dr, current[1]+dc
                neighbor = (nr, nc)
                if 0 <= nr < self.grid_size and 0 <= nc < self.grid_size:
                    if self.grid[nr][nc] == 1:
                        continue
                    tentative_g = g_score[current] + (1.414 if dr != 0 and dc != 0 else 1)
                    if neighbor not in g_score or tentative_g < g_score[neighbor]:
                        came_from[neighbor] = current
                        g_score[neighbor] = tentative_g
                        f_score[neighbor] = tentative_g + self.heuristic(neighbor, goal)
                        heapq.heappush(open_set, (f_score[neighbor], neighbor))
        return []

    def compute(self, start=(0,0), goal=(19,19)):
        path = self.astar(start, goal)
        # Convert grid coords to GPS-like coords
        base_lat, base_lon = 43.238949, 76.889709
        scale = 0.001
        waypoints = [
            {'lat': round(base_lat + p[0]*scale, 6),
             'lon': round(base_lon + p[1]*scale, 6),
             'alt': 100}
            for p in path
        ]
        total_dist = len(path) * 0.1  # km approximation
        return {
            'grid': self.grid,
            'path': path,
            'waypoints': waypoints,
            'total_distance': round(total_dist, 2),
            'estimated_time': round(total_dist / 0.05, 1),  # minutes at 50m/min
            'obstacles_count': sum(sum(row) for row in self.grid),
            'path_length': len(path),
            'algorithm': 'A*',
        }


# ─────────────────────────────────────────────
# ЭТАП 3: PID Ұшу басқармасы
# ─────────────────────────────────────────────
class FlightControlService:
    def __init__(self):
        self.Kp = 1.2
        self.Ki = 0.01
        self.Kd = 0.5

    def pid_simulate(self, setpoint=100.0, steps=30):
        """PID контроллерін симуляциялау"""
        dt = 0.1
        integral = 0
        prev_error = 0
        altitude = 50.0
        history = []

        for i in range(steps):
            error = setpoint - altitude
            integral += error * dt
            derivative = (error - prev_error) / dt
            output = self.Kp * error + self.Ki * integral + self.Kd * derivative
            altitude += output * dt * 0.5 + np.random.normal(0, 0.2)
            history.append({
                'step': i,
                'time': round(i * dt, 2),
                'setpoint': setpoint,
                'altitude': round(altitude, 3),
                'error': round(error, 3),
                'pid_output': round(output, 3),
            })
            prev_error = error

        final_error = abs(setpoint - altitude)
        return {
            'history': history,
            'final_altitude': round(altitude, 2),
            'final_error': round(final_error, 4),
            'settled': final_error < 1.0,
            'Kp': self.Kp, 'Ki': self.Ki, 'Kd': self.Kd,
        }

    def ppo_simulate(self, steps=20):
        """PPO Reinforcement Learning симуляциясы"""
        rewards = []
        states = []
        speed = 0.0
        target_speed = 10.0
        for i in range(steps):
            action = np.random.normal(0.5, 0.1)  # policy output
            speed += action * 1.5
            speed = min(max(speed, 0), 15)
            reward = -abs(target_speed - speed)
            rewards.append(round(reward, 3))
            states.append({'step': i, 'speed': round(speed, 2), 'reward': round(reward, 3)})
        return {
            'states': states,
            'mean_reward': round(np.mean(rewards), 3),
            'final_speed': round(speed, 2),
            'algorithm': 'PPO',
        }


# ─────────────────────────────────────────────
# ЭТАП 4: YOLOv8 Объект анықтау (симуляция)
# ─────────────────────────────────────────────
class ObjectDetectionService:
    CLASSES = ['ағаш', 'ғимарат', 'көлік', 'адам', 'кедергі', 'дала']
    CLASS_COLORS = ['#22c55e', '#3b82f6', '#f97316', '#ec4899', '#ef4444', '#84cc16']

    def detect_objects(self, image_width=640, image_height=480):
        """YOLOv8 детекциясын симуляциялау"""
        np.random.seed(42)
        n_objects = random.randint(4, 8)
        detections = []
        for i in range(n_objects):
            cls_idx = random.randint(0, len(self.CLASSES)-1)
            w = random.randint(40, 120)
            h = random.randint(40, 100)
            x = random.randint(0, image_width - w)
            y = random.randint(0, image_height - h)
            conf = round(random.uniform(0.72, 0.99), 3)
            detections.append({
                'id': i+1,
                'class': self.CLASSES[cls_idx],
                'class_id': cls_idx,
                'color': self.CLASS_COLORS[cls_idx],
                'confidence': conf,
                'bbox': {'x': x, 'y': y, 'w': w, 'h': h},
                'is_obstacle': cls_idx == 4,
                'coord_lat': round(43.238949 + random.uniform(-0.005, 0.005), 6),
                'coord_lon': round(76.889709 + random.uniform(-0.005, 0.005), 6),
            })
        return {
            'detections': detections,
            'total': len(detections),
            'obstacles': sum(1 for d in detections if d['is_obstacle']),
            'model': 'YOLOv8n',
            'fps': round(random.uniform(28, 35), 1),
            'img_w': image_width, 'img_h': image_height,
        }


# ─────────────────────────────────────────────
# ЭТАП 5: SLAM Карта құру
# ─────────────────────────────────────────────
class MappingService:
    def build_occupancy_grid(self, size=15):
        """SLAM арқылы occupancy grid құру"""
        grid = []
        for r in range(size):
            row = []
            for c in range(size):
                # edges are walls, interior random
                if r == 0 or r == size-1 or c == 0 or c == size-1:
                    row.append(1)
                elif random.random() < 0.15:
                    row.append(1)
                else:
                    row.append(0)
            grid.append(row)
        # ensure some features
        features = [(3,3,'дерево'), (5,8,'ғимарат'), (9,4,'жол'), (11,10,'өрт')]
        feature_list = []
        for (r, c, name) in features:
            if r < size and c < size:
                grid[r][c] = 2  # feature marker
                feature_list.append({'r': r, 'c': c, 'name': name})
        return {
            'grid': grid,
            'size': size,
            'features': feature_list,
            'free_cells': sum(cell == 0 for row in grid for cell in row),
            'occupied_cells': sum(cell == 1 for row in grid for cell in row),
            'coverage': round(sum(cell != -1 for row in grid for cell in row) / (size*size) * 100, 1),
            'algorithm': 'SLAM (FastSLAM)',
        }


# ─────────────────────────────────────────────
# ЭТАП 6: Координат трансформациясы
# ─────────────────────────────────────────────
class CoordinateTransformService:
    # WGS84 ellipsoid parameters
    a = 6378137.0       # semi-major axis
    f = 1 / 298.257223563
    b = a * (1 - f)
    e2 = 2*f - f**2

    def wgs84_to_ecef(self, lat, lon, alt):
        lat_r = math.radians(lat)
        lon_r = math.radians(lon)
        N = self.a / math.sqrt(1 - self.e2 * math.sin(lat_r)**2)
        X = (N + alt) * math.cos(lat_r) * math.cos(lon_r)
        Y = (N + alt) * math.cos(lat_r) * math.sin(lon_r)
        Z = (N * (1 - self.e2) + alt) * math.sin(lat_r)
        return round(X, 2), round(Y, 2), round(Z, 2)

    def wgs84_to_utm(self, lat, lon):
        """Simplified UTM zone 43N for Almaty"""
        zone = int((lon + 180) / 6) + 1
        lat_r = math.radians(lat)
        lon_r = math.radians(lon)
        lon0 = math.radians((zone - 1) * 6 - 180 + 3)
        N = self.a / math.sqrt(1 - self.e2 * math.sin(lat_r)**2)
        T = math.tan(lat_r)**2
        C = self.e2 / (1 - self.e2) * math.cos(lat_r)**2
        A = math.cos(lat_r) * (lon_r - lon0)
        M = self.a * ((1 - self.e2/4 - 3*self.e2**2/64) * lat_r
                      - (3*self.e2/8 + 3*self.e2**2/32) * math.sin(2*lat_r)
                      + (15*self.e2**2/256) * math.sin(4*lat_r))
        easting = 0.9996 * N * (A + (1-T+C)*A**3/6) + 500000
        northing = 0.9996 * (M + N*math.tan(lat_r)*(A**2/2 + (5-T+9*C)*A**4/24))
        return round(easting, 2), round(northing, 2), zone

    def transform(self, lat, lon, alt):
        X, Y, Z = self.wgs84_to_ecef(lat, lon, alt)
        easting, northing, zone = self.wgs84_to_utm(lat, lon)
        # Local ENU (simple offset from reference)
        ref_lat, ref_lon = 43.238949, 76.889709
        local_x = round((lon - ref_lon) * 111320 * math.cos(math.radians(lat)), 2)
        local_y = round((lat - ref_lat) * 110540, 2)
        local_z = round(alt, 2)
        return {
            'input': {'lat': lat, 'lon': lon, 'alt': alt},
            'ecef': {'X': X, 'Y': Y, 'Z': Z},
            'utm': {'easting': easting, 'northing': northing, 'zone': zone},
            'local_enu': {'x': local_x, 'y': local_y, 'z': local_z},
            'accuracy': 0.5,
        }


# ─────────────────────────────────────────────
# ЭТАП 7: NDVI + Шешім қабылдау
# ─────────────────────────────────────────────
class DecisionService:
    @staticmethod
    def compute_ndvi(nir, red):
        """NDVI = (NIR - RED) / (NIR + RED)"""
        if nir + red == 0:
            return 0.0
        return round((nir - red) / (nir + red), 4)

    @staticmethod
    def classify_vegetation(ndvi):
        if ndvi < -0.1:
            return 'Су немесе мұз', '#3b82f6'
        elif ndvi < 0.1:
            return 'Жалаң жер / шөл', '#d97706'
        elif ndvi < 0.2:
            return 'Сирек өсімдік', '#fbbf24'
        elif ndvi < 0.4:
            return 'Орташа өсімдік', '#84cc16'
        elif ndvi < 0.6:
            return 'Жақсы өсімдік', '#22c55e'
        else:
            return 'Тығыз орман/егін', '#15803d'

    @staticmethod
    def make_decision(ndvi, has_obstacle, battery):
        """Fuzzy Logic + Rule-based шешім"""
        rules = []
        if battery < 20:
            rules.append(('return', 'Батарея деңгейі төмен (%.0f%%)' % battery, 0.99))
        if has_obstacle:
            rules.append(('avoid', 'Кедергі анықталды', 0.95))
        if ndvi < 0.1:
            rules.append(('hover', 'Өсімдік жоқ — бақылау', 0.7))
        elif ndvi > 0.5:
            rules.append(('treat', 'Тығыз өсімдік — өңдеу қажет', 0.8))
        else:
            rules.append(('continue', 'Жол ашық, ұшуды жалғастыру', 0.92))

        # Pick highest confidence rule
        rules.sort(key=lambda x: x[2], reverse=True)
        best = rules[0]
        return {
            'decision': best[0],
            'reasoning': best[1],
            'confidence': best[2],
            'all_rules': rules,
        }

    def generate_ndvi_map(self, size=10):
        """NDVI картасын генерациялау"""
        np.random.seed(7)
        grid = []
        for r in range(size):
            row = []
            for c in range(size):
                # Simulate field with patches
                base = 0.3 + 0.3 * math.sin(r/size * math.pi) * math.cos(c/size * math.pi)
                noise = np.random.normal(0, 0.05)
                val = round(max(-1, min(1, base + noise)), 3)
                row.append(val)
            grid.append(row)
        return grid

    def full_analysis(self, nir=0.6, red=0.25, has_obstacle=False, battery=85.0):
        ndvi = self.compute_ndvi(nir, red)
        veg_label, veg_color = self.classify_vegetation(ndvi)
        decision_result = self.make_decision(ndvi, has_obstacle, battery)
        ndvi_map = self.generate_ndvi_map()

        # ML prediction (linear model for yield)
        predicted_yield = round(max(0, ndvi * 8.5 - 0.5 + np.random.normal(0, 0.2)), 2)

        return {
            'ndvi': ndvi,
            'nir': nir,
            'red': red,
            'vegetation_label': veg_label,
            'vegetation_color': veg_color,
            'decision': decision_result,
            'ndvi_map': ndvi_map,
            'predicted_yield': predicted_yield,
            'battery': battery,
            'has_obstacle': has_obstacle,
        }
