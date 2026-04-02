from django.db import models
import json


class DataCollection(models.Model):
    """Этап 1: Деректерді жинау"""
    timestamp = models.DateTimeField(auto_now_add=True)
    camera_stream_url = models.CharField(max_length=255, default='rtsp://drone_cam/stream')
    gps_latitude = models.FloatField(default=43.238949)
    gps_longitude = models.FloatField(default=76.889709)
    gps_altitude = models.FloatField(default=100.0)
    target_latitude = models.FloatField(default=43.250000)
    target_longitude = models.FloatField(default=76.900000)
    map_data = models.TextField(default='{}')
    noise_level = models.FloatField(default=0.0)
    is_filtered = models.BooleanField(default=False)
    is_normalized = models.BooleanField(default=False)

    class Meta:
        verbose_name = 'Деректер жинағы'
        verbose_name_plural = 'Деректер жинақтары'

    def __str__(self):
        return f"Деректер #{self.pk} — {self.timestamp}"


class TrajectoryPlan(models.Model):
    """Этап 2: Траекторияны генерациялау"""
    data_collection = models.ForeignKey(DataCollection, on_delete=models.CASCADE, null=True, blank=True)
    timestamp = models.DateTimeField(auto_now_add=True)
    start_lat = models.FloatField(default=43.238949)
    start_lon = models.FloatField(default=76.889709)
    end_lat = models.FloatField(default=43.250000)
    end_lon = models.FloatField(default=76.900000)
    waypoints = models.TextField(default='[]')  # JSON list of waypoints
    algorithm_used = models.CharField(max_length=100, default='A*')
    total_distance = models.FloatField(default=0.0)
    estimated_time = models.FloatField(default=0.0)
    obstacles_avoided = models.IntegerField(default=0)
    is_optimal = models.BooleanField(default=False)

    class Meta:
        verbose_name = 'Траектория жоспары'

    def __str__(self):
        return f"Траектория #{self.pk} ({self.algorithm_used})"

    def get_waypoints(self):
        return json.loads(self.waypoints)


class FlightControl(models.Model):
    """Этап 3: Ұшуды басқару"""
    trajectory = models.ForeignKey(TrajectoryPlan, on_delete=models.CASCADE, null=True, blank=True)
    timestamp = models.DateTimeField(auto_now_add=True)
    ALGORITHM_CHOICES = [('PID', 'PID Controller'), ('PPO', 'PPO (RL)'), ('MPC', 'MPC')]
    algorithm = models.CharField(max_length=20, choices=ALGORITHM_CHOICES, default='PID')
    speed = models.FloatField(default=10.0)
    direction = models.FloatField(default=0.0)
    altitude = models.FloatField(default=100.0)
    roll = models.FloatField(default=0.0)
    pitch = models.FloatField(default=0.0)
    yaw = models.FloatField(default=0.0)
    battery_level = models.FloatField(default=100.0)
    pid_kp = models.FloatField(default=1.2)
    pid_ki = models.FloatField(default=0.01)
    pid_kd = models.FloatField(default=0.5)
    status = models.CharField(max_length=50, default='Дайын')

    class Meta:
        verbose_name = 'Ұшу басқармасы'

    def __str__(self):
        return f"Ұшу #{self.pk} — {self.algorithm} — {self.status}"


class ObjectDetection(models.Model):
    """Этап 4: Объектілерді анықтау"""
    OBJECT_TYPES = [
        ('tree', 'Ағаш'), ('building', 'Ғимарат'), ('vehicle', 'Көлік'),
        ('person', 'Адам'), ('obstacle', 'Кедергі'), ('field', 'Дала'),
    ]
    timestamp = models.DateTimeField(auto_now_add=True)
    object_type = models.CharField(max_length=50, choices=OBJECT_TYPES, default='obstacle')
    confidence = models.FloatField(default=0.95)
    bbox_x = models.FloatField(default=0.0)
    bbox_y = models.FloatField(default=0.0)
    bbox_w = models.FloatField(default=50.0)
    bbox_h = models.FloatField(default=50.0)
    coord_lat = models.FloatField(default=43.238949)
    coord_lon = models.FloatField(default=76.889709)
    model_used = models.CharField(max_length=50, default='YOLOv8')
    is_obstacle = models.BooleanField(default=False)
    image_path = models.CharField(max_length=255, blank=True)

    class Meta:
        verbose_name = 'Объект анықтау'

    def __str__(self):
        return f"{self.get_object_type_display()} ({self.confidence:.0%})"


class MapData(models.Model):
    """Этап 5: Картаны құру"""
    timestamp = models.DateTimeField(auto_now_add=True)
    MAP_TYPES = [('2D', '2D Карта'), ('3D', '3D Карта'), ('topographic', 'Топографиялық')]
    map_type = models.CharField(max_length=20, choices=MAP_TYPES, default='2D')
    algorithm = models.CharField(max_length=50, default='SLAM')
    center_lat = models.FloatField(default=43.238949)
    center_lon = models.FloatField(default=76.889709)
    zoom_level = models.IntegerField(default=15)
    grid_data = models.TextField(default='[]')  # JSON occupancy grid
    feature_count = models.IntegerField(default=0)
    coverage_area = models.FloatField(default=0.0)
    resolution = models.FloatField(default=0.5)

    class Meta:
        verbose_name = 'Карта деректері'

    def __str__(self):
        return f"Карта #{self.pk} — {self.map_type} ({self.algorithm})"


class CoordinateTransform(models.Model):
    """Этап 6: Координаттарды өзгерту"""
    timestamp = models.DateTimeField(auto_now_add=True)
    SOURCE_SYSTEMS = [('WGS84', 'WGS84 (GPS)'), ('UTM', 'UTM'), ('LOCAL', 'Жергілікті')]
    TARGET_SYSTEMS = [('LOCAL', 'Жергілікті'), ('UTM', 'UTM'), ('WGS84', 'WGS84')]
    source_system = models.CharField(max_length=20, choices=SOURCE_SYSTEMS, default='WGS84')
    target_system = models.CharField(max_length=20, choices=TARGET_SYSTEMS, default='LOCAL')
    input_lat = models.FloatField(default=43.238949)
    input_lon = models.FloatField(default=76.889709)
    input_alt = models.FloatField(default=100.0)
    output_x = models.FloatField(default=0.0)
    output_y = models.FloatField(default=0.0)
    output_z = models.FloatField(default=0.0)
    accuracy_meters = models.FloatField(default=0.5)
    transform_matrix = models.TextField(default='[]')

    class Meta:
        verbose_name = 'Координат түрлендіру'

    def __str__(self):
        return f"Түрлендіру #{self.pk}: {self.source_system} → {self.target_system}"


class DecisionMaking(models.Model):
    """Этап 7: Шешім қабылдау + NDVI"""
    timestamp = models.DateTimeField(auto_now_add=True)
    DECISIONS = [
        ('continue', 'Ұшуды жалғастыру'),
        ('avoid', 'Кедергіні айналып өту'),
        ('land', 'Қону'),
        ('return', 'Базаға оралу'),
        ('hover', 'Қалықтау'),
        ('treat', 'Аймақты өңдеу'),
    ]
    decision = models.CharField(max_length=50, choices=DECISIONS, default='continue')
    ndvi_value = models.FloatField(default=0.0)
    nir_band = models.FloatField(default=0.5)
    red_band = models.FloatField(default=0.3)
    confidence = models.FloatField(default=0.85)
    vegetation_health = models.CharField(max_length=50, default='Қалыпты')
    action_taken = models.TextField(default='')
    ml_model_output = models.TextField(default='{}')
    reasoning = models.TextField(default='')

    class Meta:
        verbose_name = 'Шешім қабылдау'

    def __str__(self):
        return f"Шешім #{self.pk}: {self.get_decision_display()} (NDVI={self.ndvi_value:.3f})"
