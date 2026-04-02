from django.urls import path
from . import views

urlpatterns = [
    path('', views.home, name='home'),
    path('stage/1/', views.stage1, name='stage1'),
    path('stage/2/', views.stage2, name='stage2'),
    path('stage/3/', views.stage3, name='stage3'),
    path('stage/4/', views.stage4, name='stage4'),
    path('stage/5/', views.stage5, name='stage5'),
    path('stage/6/', views.stage6, name='stage6'),
    path('stage/7/', views.stage7, name='stage7'),
    # AJAX APIs
    path('api/preprocess/', views.api_preprocess, name='api_preprocess'),
    path('api/trajectory/', views.api_trajectory, name='api_trajectory'),
    path('api/pid/', views.api_pid, name='api_pid'),
    path('api/detect/', views.api_detect, name='api_detect'),
    path('api/ndvi/', views.api_ndvi, name='api_ndvi'),
]
