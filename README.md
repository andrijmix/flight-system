# Flight Processing System — Архітектура

## Огляд

Мультитредова C++ система для обробки польотних даних в реальному часі:
- Отримання телеметрії MAVLink
- Захоплення кадрів камери
- Синхронізація кадру та телеметрії
- Обробка кадрів (dX, dY, dYaw) на 4 та 8 FPS
- Логування JSON + зображень

## Архітектура тредів

```
┌──────────────┐  ┌──────────────┐  ┌──────────────┐
│ MAVLink      │  │ Camera       │  │ Sync         │
│ Thread       │  │ Thread       │  │ Thread       │
│ (50 Hz)      │  │ (30 fps)     │  │ (30 Hz)      │
└──────┬───────┘  └──────┬───────┘  └──────┬───────┘
       │                 │                 │
       ▼                 ▼                 ▼
┌──────────────────────────────────────────────────┐
│              SharedData (mutex-protected)         │
│  Telemetry │ Frame │ SyncedSnapshot │ Displacement│
│  std::shared_mutex — read many / write one       │
└──────────────────────┬───────────────────────────┘
                       │
            ┌──────────┴──────────┐
            ▼                     ▼
   ┌────────────────┐   ┌────────────────┐
   │ Processing     │   │ Processing     │
   │ @ 4 FPS        │   │ @ 8 FPS        │
   │ (Optical Flow) │   │ (ORB Match)    │
   └───────┬────────┘   └───────┬────────┘
           │                     │
           ▼                     ▼
   ┌──────────────────────────────────────┐
   │         Logger Thread (async queue)  │
   ├──────────┬───────────┬───────────────┤
   │ JSON     │ Raw       │ Processed     │
   │ telemetry│ frames    │ frames        │
   └──────────┴───────────┴───────────────┘
```

## Структура файлів

```
flight-system/
├── CMakeLists.txt
├── README.md
├── include/
│   ├── shared_data.hpp         # SharedData + структури даних
│   ├── mavlink_thread.hpp      # 3 методи отримання телеметрії
│   ├── camera_thread.hpp       # V4L2/GStreamer/RTSP capture
│   ├── sync_thread.hpp         # Часова синхронізація frame+telem
│   ├── processing_thread.hpp   # dX/dY/dYaw: LK, ORB, Phase Corr.
│   └── logger_thread.hpp       # Async запис JSON + зображень
└── src/
    └── main.cpp                # Entry point, конфігурація, моніторинг
```

## Методи обробки кадрів (dX, dY, dYaw)

| Метод | Клас | Швидкість | Точність | Коментар |
|-------|------|-----------|----------|----------|
| **Lucas-Kanade Optical Flow** | `OPTICAL_FLOW_LK` | Швидко | Добра для малих зсувів | Sparse, goodFeaturesToTrack → calcOpticalFlowPyrLK → estimateAffinePartial2D |
| **ORB Feature Matching** | `FEATURE_MATCH_ORB` | Середньо | Добра для великих зсувів | ORB detect → BFMatcher → RANSAC homography |
| **Phase Correlation** | `PHASE_CORRELATION` | Найшвидший | Субпіксельна для dX/dY | FFT-based, додатково log-polar для dYaw |

## 3 методи комунікації (middleware)

### Метод 1: MAVSDK (рекомендовано)

**Переваги:**
- Нативний C++ API для MAVLink
- Callback-based підписка на телеметрію (async)
- Мінімальний overhead, header-only по суті
- Прямий доступ до всіх MAVLink повідомлень
- Підтримка SITL, serial, UDP, TCP
- Не потрібен ROS, мінімальні залежності

**Недоліки:**
- Лише MAVLink (не universal middleware)
- Потрібно самому писати IPC між процесами

**Збірка:**
```bash
mkdir build && cd build
cmake .. -DUSE_MAVSDK=ON
make -j$(nproc)
```

### Метод 2: ROS2 (MAVROS)

**Переваги:**
- Ecosystem: RViz, rosbag, tf2, diagnostics
- MAVROS — ready-made MAVLink bridge
- Topic-based pub/sub для всіх компонентів
- Вбудоване логування (rosbag2)
- Launch files для конфігурації
- cv_bridge для OpenCV інтеграції

**Недоліки:**
- Важкий: DDS overhead, серіалізація
- Складна збірка (colcon, ament)
- Латентність вища (DDS discovery, QoS)
- Overkill якщо немає інших ROS-нод

**Збірка:**
```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select flight_system
```

### Метод 3: LCM (Lightweight Communications and Marshalling)

**Переваги:**
- Мінімальний overhead (~10μs latency)
- UDP multicast — zero-copy де можливо
- Прості типи повідомлень (lcm-gen)
- Replay з логів (lcm-log)
- Ідеальний для embedded/drones

**Недоліки:**
- Менший ecosystem ніж ROS2
- Немає built-in visualization
- UDP only (не TCP, не shared memory)
- Треба писати свої .lcm типи

**Збірка:**
```bash
mkdir build && cd build
cmake .. -DUSE_LCM=ON
make -j$(nproc)
```

## Порівняльна таблиця

| Критерій | MAVSDK | ROS2 | LCM |
|----------|--------|------|-----|
| Латентність | ~1ms | ~5-20ms | ~0.01ms |
| RAM overhead | ~20MB | ~200MB+ | ~5MB |
| Залежності | OpenCV, MAVSDK | ROS2 full, MAVROS | OpenCV, lcm |
| Час збірки | ~1 хв | ~10+ хв | ~1 хв |
| Логування | Своє (цей проект) | rosbag2 | lcm-log |
| Візуалізація | Своя або QGC | RViz, rqt | lcm-spy |
| Production ready | ✅ | ✅ | ✅ |
| Best for | Drone-only system | Multi-robot + viz | Low-latency embed |

## Рекомендація

**Для вашого випадку (єдиний дрон, камера + MAVLink + обробка):**

1. **Почати з MAVSDK** — мінімальні залежності, прямий контроль
2. **Додати LCM** якщо потрібна міжпроцесна комунікація з іншими модулями
3. **Перейти на ROS2** лише якщо з'являться вимоги до ecosystem (RViz, tf2, nav2)

## Запуск

```bash
# Default (MAVSDK simulation mode)
./flight_system

# З камерою та MAVLink
./flight_system --mavlink udp://:14540 --camera /dev/video0

# З GStreamer pipeline
./flight_system --camera "v4l2src device=/dev/video0 ! videoconvert ! appsink"

# Результати логів
ls ./flight_logs/YYYYMMDD_HHMMSS/
#   json/               — JSON телеметрії + displacement
#   raw_frames/         — Оригінальні кадри
#   processed_frames/   — Кадри з overlay dX/dY/dYaw
#   session.json        — Метадані сесії
```

## Приклад JSON логу

```json
{
  "timestamp_us": 1713000000000,
  "frame_id": 42,
  "sync_error_ms": 3.2,
  "telemetry": {
    "latitude": 50.45010000,
    "longitude": 30.52340000,
    "altitude": 120.5,
    "roll": 0.02,
    "pitch": -0.01,
    "yaw": 1.57,
    "vx": 5.0,
    "vy": 0.5,
    "vz": -0.1,
    "battery_voltage": 22.2,
    "battery_remaining": 84.5
  },
  "displacement": {
    "dX": 12.3,
    "dY": -4.7,
    "dYaw": 0.015,
    "confidence": 0.87,
    "frame_id_prev": 41,
    "frame_id_curr": 42
  }
}
```
