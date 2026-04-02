from django.contrib import admin
from .models import (DataCollection, TrajectoryPlan, FlightControl,
                     ObjectDetection, MapData, CoordinateTransform, DecisionMaking)

admin.site.register(DataCollection)
admin.site.register(TrajectoryPlan)
admin.site.register(FlightControl)
admin.site.register(ObjectDetection)
admin.site.register(MapData)
admin.site.register(CoordinateTransform)
admin.site.register(DecisionMaking)

admin.site.site_header = 'UAV Интеллектуалды Жүйе'
admin.site.site_title = 'UAV Admin'
