import json
import numpy as np
from django.shortcuts import render
from django.http import JsonResponse
from django.views.decorators.http import require_http_methods
from django.views.decorators.csrf import csrf_exempt

from .models import (DataCollection, TrajectoryPlan, FlightControl,
                     ObjectDetection, MapData, CoordinateTransform, DecisionMaking)
from .services import (DataPreprocessingService, TrajectoryService, FlightControlService,
                       ObjectDetectionService, MappingService, CoordinateTransformService,
                       DecisionService)


def home(request):
    """Басты бет — 7 кезеңнің схемасы"""
    stages = [
        {'num': 1, 'title': 'Деректерді жинау', 'icon': '📡',
         'desc': 'Камера, GPS, сенсор деректерін жинау және фильтрациялау',
         'url': 'stage1', 'color': '#6366f1'},
        {'num': 2, 'title': 'Траекторияны генерациялау', 'icon': '🗺️',
         'desc': 'A* алгоритмімен оптималды маршрутты есептеу',
         'url': 'stage2', 'color': '#8b5cf6'},
        {'num': 3, 'title': 'Ұшуды басқару', 'icon': '🚁',
         'desc': 'PID/PPO алгоритмдерімен нақты уақыт режимінде басқару',
         'url': 'stage3', 'color': '#a855f7'},
        {'num': 4, 'title': 'Объектілерді анықтау', 'icon': '👁️',
         'desc': 'YOLOv8 нейрондық желісімен объектілерді тану',
         'url': 'stage4', 'color': '#d946ef'},
        {'num': 5, 'title': 'Картаны құру', 'icon': '🗺️',
         'desc': 'SLAM алгоритмімен 2D/3D карта жасау',
         'url': 'stage5', 'color': '#ec4899'},
        {'num': 6, 'title': 'Координат түрлендіру', 'icon': '📐',
         'desc': 'GPS → UTM → жергілікті координаттар',
         'url': 'stage6', 'color': '#f43f5e'},
        {'num': 7, 'title': 'Шешім қабылдау', 'icon': '🧠',
         'desc': 'NDVI есептеу және интеллектуалды шешім қабылдау',
         'url': 'stage7', 'color': '#ef4444'},
    ]
    return render(request, 'uav_system/home.html', {'stages': stages})


def stage1(request):
    """Этап 1: Деректерді жинау және өңдеу"""
    result = None
    saved = None
    if request.method == 'POST':
        svc = DataPreprocessingService()
        result = svc.process()
        obj = DataCollection.objects.create(
            gps_latitude=result['sample_filtered'][0]['lat'] if result['sample_filtered'] else 43.238949,
            gps_longitude=result['sample_filtered'][0]['lon'] if result['sample_filtered'] else 76.889709,
            noise_level=round(result['noise_reduction'], 2),
            is_filtered=True,
            is_normalized=True,
        )
        saved = obj.pk
    recent = DataCollection.objects.order_by('-timestamp')[:5]
    return render(request, 'uav_system/stage1.html', {
        'result': result, 'saved_id': saved, 'recent': recent,
        'stage_num': 1,
    })


def stage2(request):
    """Этап 2: Траекторияны генерациялау"""
    result = None
    saved = None
    if request.method == 'POST':
        svc = TrajectoryService()
        result = svc.compute()
        obj = TrajectoryPlan.objects.create(
            waypoints=json.dumps(result['waypoints'][:10]),
            algorithm_used=result['algorithm'],
            total_distance=result['total_distance'],
            estimated_time=result['estimated_time'],
            obstacles_avoided=result['obstacles_count'],
            is_optimal=True,
        )
        saved = obj.pk
    recent = TrajectoryPlan.objects.order_by('-timestamp')[:5]
    return render(request, 'uav_system/stage2.html', {
        'result': result, 'saved_id': saved, 'recent': recent,
        'stage_num': 2,
    })


def stage3(request):
    """Этап 3: Ұшуды басқару"""
    result = None
    ppo_result = None
    saved = None
    if request.method == 'POST':
        algorithm = request.POST.get('algorithm', 'PID')
        svc = FlightControlService()
        if algorithm == 'PPO':
            ppo_result = svc.ppo_simulate()
            obj = FlightControl.objects.create(
                algorithm='PPO',
                speed=ppo_result['final_speed'],
                status='Ұшуда'
            )
        else:
            result = svc.pid_simulate()
            obj = FlightControl.objects.create(
                algorithm='PID',
                altitude=result['final_altitude'],
                pid_kp=result['Kp'],
                pid_ki=result['Ki'],
                pid_kd=result['Kd'],
                status='Тұрақтандырылды' if result['settled'] else 'Орнықпаған'
            )
        saved = obj.pk
    recent = FlightControl.objects.order_by('-timestamp')[:5]
    return render(request, 'uav_system/stage3.html', {
        'result': result, 'ppo_result': ppo_result,
        'saved_id': saved, 'recent': recent, 'stage_num': 3,
    })


def stage4(request):
    """Этап 4: Объектілерді анықтау"""
    result = None
    saved_ids = []
    if request.method == 'POST':
        svc = ObjectDetectionService()
        result = svc.detect_objects()
        for det in result['detections']:
            obj = ObjectDetection.objects.create(
                object_type='obstacle' if det['is_obstacle'] else 'building',
                confidence=det['confidence'],
                bbox_x=det['bbox']['x'], bbox_y=det['bbox']['y'],
                bbox_w=det['bbox']['w'], bbox_h=det['bbox']['h'],
                coord_lat=det['coord_lat'], coord_lon=det['coord_lon'],
                model_used='YOLOv8',
                is_obstacle=det['is_obstacle'],
            )
            saved_ids.append(obj.pk)
    recent = ObjectDetection.objects.order_by('-timestamp')[:8]
    return render(request, 'uav_system/stage4.html', {
        'result': result, 'saved_ids': saved_ids, 'recent': recent, 'stage_num': 4,
    })


def stage5(request):
    """Этап 5: Картаны құру"""
    result = None
    saved = None
    if request.method == 'POST':
        svc = MappingService()
        result = svc.build_occupancy_grid()
        obj = MapData.objects.create(
            map_type='2D',
            algorithm=result['algorithm'],
            feature_count=len(result['features']),
            coverage_area=result['coverage'],
        )
        saved = obj.pk
    recent = MapData.objects.order_by('-timestamp')[:5]
    return render(request, 'uav_system/stage5.html', {
        'result': result, 'saved_id': saved, 'recent': recent, 'stage_num': 5,
    })


def stage6(request):
    """Этап 6: Координат түрлендіру"""
    result = None
    saved = None
    lat = 43.238949
    lon = 76.889709
    alt = 100.0
    if request.method == 'POST':
        try:
            lat = float(request.POST.get('lat', 43.238949))
            lon = float(request.POST.get('lon', 76.889709))
            alt = float(request.POST.get('alt', 100.0))
        except (ValueError, TypeError):
            pass
        svc = CoordinateTransformService()
        result = svc.transform(lat, lon, alt)
        obj = CoordinateTransform.objects.create(
            input_lat=lat, input_lon=lon, input_alt=alt,
            output_x=result['local_enu']['x'],
            output_y=result['local_enu']['y'],
            output_z=result['local_enu']['z'],
            accuracy_meters=result['accuracy'],
        )
        saved = obj.pk
    recent = CoordinateTransform.objects.order_by('-timestamp')[:5]
    return render(request, 'uav_system/stage6.html', {
        'result': result, 'saved_id': saved, 'recent': recent,
        'default_lat': lat, 'default_lon': lon, 'default_alt': alt,
        'stage_num': 6,
    })


def stage7(request):
    """Этап 7: Шешім қабылдау + NDVI"""
    result = None
    saved = None
    nir = 0.6
    red = 0.25
    battery = 85.0
    has_obstacle = False

    if request.method == 'POST':
        try:
            nir = float(request.POST.get('nir', 0.6))
            red = float(request.POST.get('red', 0.25))
            battery = float(request.POST.get('battery', 85.0))
            has_obstacle = request.POST.get('obstacle') == 'on'
        except (ValueError, TypeError):
            pass
        svc = DecisionService()
        result = svc.full_analysis(nir, red, has_obstacle, battery)
        obj = DecisionMaking.objects.create(
            ndvi_value=result['ndvi'],
            nir_band=nir,
            red_band=red,
            decision=result['decision']['decision'],
            confidence=result['decision']['confidence'],
            vegetation_health=result['vegetation_label'],
            reasoning=result['decision']['reasoning'],
        )
        saved = obj.pk

    recent = DecisionMaking.objects.order_by('-timestamp')[:5]
    return render(request, 'uav_system/stage7.html', {
        'result': result, 'saved_id': saved, 'recent': recent,
        'default_nir': nir, 'default_red': red,
        'default_battery': battery, 'stage_num': 7,
    })


# ─── AJAX API ───
@csrf_exempt
@require_http_methods(["POST"])
def api_preprocess(request):
    svc = DataPreprocessingService()
    data = svc.process()
    return JsonResponse(data)


@csrf_exempt
@require_http_methods(["POST"])
def api_trajectory(request):
    svc = TrajectoryService()
    data = svc.compute()
    return JsonResponse(data)


@csrf_exempt
@require_http_methods(["POST"])
def api_pid(request):
    svc = FlightControlService()
    data = svc.pid_simulate()
    return JsonResponse(data)


@csrf_exempt
@require_http_methods(["POST"])
def api_detect(request):
    svc = ObjectDetectionService()
    data = svc.detect_objects()
    return JsonResponse(data)


@csrf_exempt
@require_http_methods(["POST"])
def api_ndvi(request):
    try:
        body = json.loads(request.body)
        nir = float(body.get('nir', 0.6))
        red = float(body.get('red', 0.25))
        battery = float(body.get('battery', 85))
        obstacle = bool(body.get('obstacle', False))
    except Exception:
        nir, red, battery, obstacle = 0.6, 0.25, 85, False
    svc = DecisionService()
    data = svc.full_analysis(nir, red, obstacle, battery)
    # Convert ndvi_map to JSON-serializable
    data['ndvi_map'] = data['ndvi_map']
    return JsonResponse(data)
