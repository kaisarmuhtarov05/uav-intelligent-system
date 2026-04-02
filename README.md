# ✈️ UAV Интеллектуалды Басқару Жүйесі
## СӨЖ 3 — «Интеллектуалды басқару жүйелерін жобалау»

Django негізіндегі 7 кезеңді БПЛА (дрон) интеллектуалды басқару веб-жүйесі.

---

## 🚀 Іске қосу нұсқаулығы

### 1. Python виртуалды ортасын жасаңыз
```bash
python -m venv venv
# Windows:
venv\Scripts\activate
# Linux/Mac:
source venv/bin/activate
```

### 2. Тәуелділіктерді орнатыңыз
```bash
pip install -r requirements.txt
```

### 3. Дерекқорды миграциялаңыз
```bash
python manage.py migrate
```

### 4. Серверді іске қосыңыз
```bash
python manage.py runserver
```

### 5. Браузерде ашыңыз
```
http://127.0.0.1:8000/
```

---

## 📋 7 Кезең

| Кезең | Атауы | Алгоритм / Технология |
|-------|-------|----------------------|
| 1 | Деректерді жинау | Калман фильтрі, Min-Max нормализация |
| 2 | Траекторияны генерациялау | A* (A-star) алгоритмі |
| 3 | Ұшуды басқару | PID контроллер, PPO (RL) |
| 4 | Объектілерді анықтау | YOLOv8n (симуляция) |
| 5 | Картаны құру | FastSLAM — Occupancy Grid |
| 6 | Координат түрлендіру | WGS84 → ECEF → UTM → ENU |
| 7 | Шешім қабылдау | NDVI + Fuzzy Logic |

## 🧠 ЖИ Әдістері

- **Машиналық оқыту**: Сызықты регрессия (өнімділік болжауы)
- **Терең оқыту**: CNN-LSTM (уақыт қатарлары)
- **Шешім ағаштары**: XGBoost, Random Forest
- **Анық емес логика**: Mamdani Fuzzy Rules
- **Гибридті**: Kalman EKF + ЖИ

## 🗂️ Жоба құрылымы

```
uav_project/
├── manage.py
├── requirements.txt
├── uav_project/
│   ├── settings.py
│   └── urls.py
└── uav_system/
    ├── models.py      ← 7 Django модель
    ├── views.py       ← 7 кезең + AJAX API
    ├── services.py    ← ЖИ/ML алгоритмдері
    ├── urls.py
    └── templates/uav_system/
        ├── base.html
        ├── home.html
        ├── stage1.html … stage7.html
```

## 👨‍💻 Технологиялар

- **Backend**: Django 4.2, Python 3.10+
- **ML/AI**: NumPy, scikit-learn
- **Frontend**: HTML5 Canvas, Chart.js
- **DB**: SQLite (django default)
