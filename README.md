# UGV Route Planning

Методы автоматического построения маршрутов для беспилотной наземной
сельскохозяйственной техники. Код и воспроизводимые эксперименты ВКР.

**Актуальная среда:** Isaac Lab 3.0.0, Isaac Sim 6.2.0, PhysX.
Рабочий контейнер `isaac-lab-base-vkr-3-0-0`.
Предыдущий EA checkout сохранён для истории, не используется для новых заездов.

## Что уже проверено

- Модель двух независимых гусениц Stage 3 с surface velocity и fixed joints.
- Известная 2D-карта Agro Field v0, USD reference, без второго пола.
- A* с учётом полного габарита робота из PDF (1,16 × 1,07 × 1,02 м).
- Контроллер прохождения маршрутных точек и независимый интерфейс привода.
- Два успешных физических CPU-заезда до и после рефакторинга привода:
  путь 17,10527 м, время 189,28333 с, ошибка цели 0,056448 м, 4/4 точки.
  Все 1894 записи совпали по исходным столбцам.
- После реорганизации пакетов найден третий CPU-заезд с идентичным CSV.
  Проверка снимка и новая итерация описаны в [инструкции по датчикам и ROS 2](docs/SENSORS.md).

Навигация по-прежнему использует известную карту и ground-truth позу PhysX.
Опция `--lidar` добавляет запись плоских сканов. На хосте их можно
проверять и публиковать в ROS 2. В паре физических CPU-заездов траектории
с LiDAR и без него совпали побайтно. В окне Kit проверена отрисовка
плана, следа и 1892 сканов. Файлы сканов с отрисовкой и без неё идентичны.
[Результаты четырёх заездов](reports/lidar_navigation_2026-12-29.md).
В ROS 2 Jazzy подтверждены сериализация и приём 20 последовательных
сканов на 10 Гц вместе с позой, TF и временем при воспроизведении записи.
Проверка по сети с Jetson, полная IMU, управление по оценке позы и PPO впереди.
Геометрический контроль зазора не заменяет измерение контактов.
Масса 50 кг — предварительный параметр симуляционной модели, не измеренная
масса реального робота.

## Структура репозитория

```text
ugv-route-planning/
├── src/ugv_route_planning/
│   ├── planning/            # scenario.py, astar.py
│   ├── control/             # path_follower.py
│   ├── drive/               # interface.py, physx_backend.py
│   ├── simulation/          # scene.py, pose.py, navigation_overlay.py
│   ├── sensors/             # сканы, запросы PhysX, запись, XY-эталон
│   ├── localization/        # интегрирование плоского движения
│   ├── ros2/                # публикация наблюдений на хосте
│   ├── experiments/         # classical.py, kinematic.py, provenance.py
│   ├── geometry.py          # общие координаты и геометрические функции
│   └── filesystem.py        # контрольные суммы
├── scripts/                 # стабильные CLI и калибровочные инструменты
├── assets/agro-field-v0/     # field.usda и scenario.json — малые входы
├── configs/                 # параметры/паспорт эксперимента
├── tests/                   # автономные тесты
├── docker/                  # настройки контейнера GA и исторический EA
├── reports/                 # технические результаты и история проверок
├── docs/                    # структура рабочего пространства и материалы ВКР
└── ROADMAP.md
```

[Карта рабочего пространства и правила хранения](docs/WORKSPACE.md)
объясняет, где находятся USD, CAD, данные и результаты на хосте и в контейнере.
[ROADMAP](ROADMAP.md) — текущий план реализации и критерии завершения.

## Быстрый запуск

### Автономная проверка на хосте (без Isaac)

```bash
cd ~/robotics/ugv-route-planning
python3 -m unittest discover -s tests -v
python3 scripts/plan_agro_field.py --output-dir "$(mktemp -d)/run"
```

Эта проверка использует стандартную библиотеку Python 3.10+.
Она сохраняет план, приближённую кинематическую траекторию и результат;
физику контакта не запускает.

### Физический заезд: внутри GA-контейнера

```bash
cd /workspace/isaaclab
./isaaclab.sh -p /workspace/ugv-route-planning/scripts/run_agro_field.py \
  --viz kit --device cpu --render
```

Для headless замените параметры на `--viz none --device cpu`.
Для подготовки только USD добавьте `--prepare-only`.
Используется venv Isaac Lab, не прямой `/isaac-sim/python.sh`.
Загрузить сохранённую сцену без контроллера можно в обычном Isaac Sim
через File → Open. Вход, сборка и mounts: [docker/README.md](docker/README.md).

Результаты каждого заезда сохраняются вне Git:

- контейнер: `/workspace/research-data/runs/agro_field_classical/<UTC-метка>/`;
- хост: `~/robotics/research-data/runs/isaaclab-3.0.0/agro_field_classical/<UTC-метка>/`.

Внутри находятся `scene_copy/`, `plan.json`, `trajectory.csv`, `metadata.json`,
`result.json` и снимок `code/`. Код записывается с путями относительно
корня репозитория, SHA-256 и фактическим HEAD/dirty-state.
Старые артефакты до реорганизации содержат плоские снимки и не переписываются.

### Изолированная проверка LiDAR

На хосте из корня проекта при запущенном GA-контейнере выполните
`bash scripts/check_lidar_isaac.sh`. Будут созданы два отдельных CPU-заезда,
без датчика и с ним. В [инструкции](docs/SENSORS.md) есть также запуск
без Isaac, проверка данных, топики ROS 2 и ограничения модели.

Для просмотра нового заезда в Isaac Sim запустите на хосте
`bash scripts/show_navigation.sh`. Будут показаны план A*, пройденный
путь и скан LiDAR. Для всех лучей с попаданиями добавьте `--ray-step 1`.

## Технические материалы

| Документ | Назначение |
|---|---|
| [gyro_replay](reports/gyro_replay_2026-12-29.md) | Счисление пути и чувствительность к смещению гироскопа |
| [lidar_navigation](reports/lidar_navigation_2026-12-29.md) | LiDAR, отрисовка в Kit, повторяемость и пограничные случаи |
| [agro_field_classical](reports/agro_field_classical.md) | Поле, A*, запуск, физические метрики |
| [drive_interface](reports/drive_interface.md) | Команды привода, калибровка и проверка рефакторинга |
| [isaaclab_3_0_0_migration](reports/isaaclab_3_0_0_migration_2026-11-05.md) | Переход EA → GA и проверенные версии |
| [ugv_stage3_calibration](reports/ugv_stage3_calibration_2026-10-09.md) | Первичная калибровка привода (история) |
| [ugv_programmed_probe](reports/ugv_programmed_probe_2026-10-16.md) | Короткие физические пробы и GPU readback (история) |
| [ugv_data_snapshot](reports/ugv_data_snapshot_2026-10-09.md) | Исходные CAD/USD, архив и контрольные суммы |

Для нового эксперимента используйте [configs/experiment.example.yaml](configs/experiment.example.yaml)
как паспорт (не входной файл CLI). Не обновляйте задним числом старые
конфигурации и результаты: они фиксируют условия уже выполненных испытаний.
