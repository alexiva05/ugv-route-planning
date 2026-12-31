# Рабочее пространство UGV

Актуальное устройство на 29.12.2026. Схема соответствует GA-контейнеру;
исторические отчёты могут содержать пути и версии EA.

## Основные каталоги Ubuntu

```text
~/robotics/
├── IsaacLab/                     # 3.0.0-EA, исторический baseline
├── IsaacLab-3.0.0/               # 3.0.0 GA, используем сейчас
├── ugv-route-planning/           # единственный рабочий Git-репозиторий проекта
└── research-data/                # данные и результаты вне Git
    ├── assets/ugv/
    │   ├── originals/            # исходные STEP/FBX, неизменяемые
    │   └── working/
    │       ├── ugv_tracks_stage3_mass50_2026-10-09.usd
    │       ├── props/            # 85 связанных USD-деталей
    │       ├── sources/          # CAD/STEP/FBX для работы
    │       ├── archive/          # исторические сцены/скрипты
    │       ├── notes/
    │       └── tools/
    ├── runs/
    │   ├── programmed_probe/     # EA-калибровка
    │   └── isaaclab-3.0.0/
    │       ├── programmed_probe/
    │       └── agro_field_classical/
    ├── backups/
    ├── datasets/
    ├── checkpoints/
    └── logs/
```

Скрытые `.cache`, `.nv`, `.local` и иные служебные папки в research-data
созданы инструментами, а не являются исходным кодом. Рабочие временные
копии ChatGPT/Codex находятся отдельно в `~/.codex/.chatgpt-projects/`;
их нельзя путать с Git-репозиторием. Патчи следует применять к
`~/robotics/ugv-route-planning`.

## Соответствие путей при запуске GA

| Хост (от ~/robotics) | Внутри GA-контейнера | Режим |
|---|---|---|
| ugv-route-planning | /workspace/ugv-route-planning | чтение |
| research-data | /workspace/research-data | чтение |
| research-data/runs/isaaclab-3.0.0 | /workspace/research-data/runs | запись |
| IsaacLab-3.0.0/source | /workspace/isaaclab/source | штатный bind mount |
| IsaacLab-3.0.0/scripts, docs, tools | /workspace/isaaclab/scripts, docs, tools | штатные bind mounts |

Вложенный writable mount runs перекрывает только прямой путь runs в
контейнере, поэтому его содержимое отображается на хосте в
`research-data/runs/isaaclab-3.0.0/`. Не добавляйте второй сегмент
isaaclab-3.0.0 при задании пути внутри контейнера.

**Каноническая рабочая сцена**:
`/workspace/research-data/assets/ugv/working/ugv_tracks_stage3_mass50_2026-10-09.usd`.
SHA-256: `45f80a229b406570b31eca00e4ce6b2f394957ec05db890b537455ae3df8173a`.
Исходник не перезаписываем. В рабочей сцене есть относительные ссылки
на props, поэтому нельзя переносить её отдельно от этих деталей.

## Код и назначение каталогов

- `planning/scenario.py`: типы карты и геометрический зазор; без Isaac.
- `planning/astar.py`: A* и план; не зависит от drive/control/simulation.
- `control/path_follower.py`: локальная команда из позы и маршрутной точки.
- `drive/interface.py`: команды, профиль, ограничения и смешивание.
- `drive/physx_backend.py`: запись локальных скоростей гусениц в USD.
- `simulation/scene.py`: композиция поля и копирование USD.
- `simulation/pose.py`: преобразования PhysX pose/anchor.
- `simulation/navigation_overlay.py` рисует план, след и текущий скан в Kit.
  Запуск `scripts/show_navigation.sh` сохраняет результаты в `agro_field_classical/` и
  записывает количество обновлений в `result.json` в поле `overlay_frames`.
- `experiments/classical.py`: последовательность шагов физического заезда.
- `experiments/kinematic.py`: автономная проверка следования.
- `experiments/provenance.py`: снимок кода по относительным путям и хеши.
- `scripts/run_agro_field.py`, `scripts/plan_agro_field.py`: прежние CLI.
- `scripts/ugv_programmed_probe.py`, `ugv_track_teleop.py`,
  `ugv_pose_logger.py`, инспекторы: независимые исторические инструменты
  калибровки/проверки. Они не вызываются новым classical runner.
- `assets/agro-field-v0`: небольшие текстовые USD и JSON карты в Git.
- `configs` и `reports`: паспорта и результаты, историю не уничтожаем.
- `docs/thesis`: материалы ВКР, не runtime.

- `sensors/` содержит сбор и запись сканов, а также автономный XY-эталон.
- `localization/` содержит счисление пути и калибровку гироскопа.
- `experiments/sensor_replay.py` синхронизирует гироскоп, одометрию и сканы.
- `ros2/bridge.py` публикует данные в ROS 2. Проверки проходят в контейнере
  Jazzy, отдельно от Isaac Lab. Журналы `scripts/check_ros2_live.sh`
  сохраняются в `research-data/runs/isaaclab-3.0.0/ros-live-*/`.
  `ros.log` лежит рядом с каталогом UTC. Для анализа точек передайте
  сам каталог UTC команде `python3 scripts/audit_waypoints.py`.
- `scripts/check_lidar_isaac.sh` пишет пары запусков в отдельные
  `research-data/runs/isaaclab-3.0.0/lidar-ab-*/{baseline,lidar}/<UTC>/`.
  [Команды и форматы](SENSORS.md). Файлы сканов храним вне Git.

Модуль RL создаём по мере реализации. Логику в CLI не дублируем.

## Что считать копиями и как их хранить

На 21.12.2026 обнаружено около 430 МиБ точных дубликатов (файлы ≥100 КБ)
в assets/runs: большая часть — сохранённые снимки USD для калибровочных
опытов, плюс копии STEP/FBX и два одинаковых составных USD поля.
Это не лишние рабочие исходники.

Правила:
1. В Git — код, тесты, малые входные сценарии, конфигурации и сводные отчёты.
2. В research-data — большие CAD/USD, датасеты, логи, checkpoints, результаты.
3. В runs сохранение снимков намеренное: сцена, карта, код, метаданные.
   Ссылка props в копии сцены не является полной независимой копией деталей.
   Для архива вне контейнера следует сохранить сами props или доступный
   архив активов и его контрольную сумму.
4. Не удалять старые проверенные прогоны только потому, что часть файлов
   идентична. При росте данных лучше отдельный неизменяемый asset store
   по хешам и явные ссылки в эксперименте; миграцию делать отдельно после
   проверки переносимости, а не hardlink на изменяемый оригинал.
5. IsaacLab EA/GA — два разных checkout. Старый EA сохранить до отдельного
   решения об архивировании. Кэши контейнера не являются данными ВКР.
6. Резервные копии уникальных активов и ценных результатов — на другом
   носителе/хранилище; локальный архив на том же диске недостаточен.

## Воспроизведение заезда

У каждой папки runs собственные UTC timestamp и metadata. Новые снимки
`code/` сохраняют структуру репозитория; для запуска сохранённого
entrypoint нужно указать `--field` и `--scenario` из `scene_copy/`
и использовать канонический исходный UGV, не уже скомпонованный USD.
Старые снимки с плоской структурой сохраняются как исторические.
Не редактировать закончившийся run: сохранять новые версии в новых каталогах.
