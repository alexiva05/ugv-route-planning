# Контейнер ВКР — Isaac Lab 3.0.0 GA

Проверенная рабочая среда (21.12.2026):

| Компонент | Значение |
|---|---|
| Isaac Lab checkout | `~/robotics/IsaacLab-3.0.0` |
| Isaac Lab commit | `e3f7d9ff1f5d7f8280de3ece9000b7117f66bcf4` |
| Isaac Sim | 6.2.0 |
| Compose project | `ugv-vkr-3-0-0` |
| Контейнер | `isaac-lab-base-vkr-3-0-0` |
| Образ | `isaac-lab-base-vkr-3-0-0:latest` |
| Дополнение Compose | `docker/compose.vkr-3.0.0.yaml` |
| Python | `/workspace/isaaclab/isaaclab.sh -p` (venv контейнера) |

Исторический EA checkout `~/robotics/IsaacLab`,
`compose.vkr.yaml` и контейнер `isaac-lab-base-vkr` оставлены для старых
экспериментов; не использовать их для новых запусков.
Проверенные исторические ID образов и версии указаны в
[отчёте миграции](../reports/isaaclab_3_0_0_migration_2026-11-05.md).

## Запуск существующего контейнера

На хосте Ubuntu:

```bash
docker ps -a --filter name=isaac-lab-base-vkr-3-0-0
docker start isaac-lab-base-vkr-3-0-0   # только если остановлен
docker exec -it isaac-lab-base-vkr-3-0-0 bash
```

Изнутри: `exit` завершает только оболочку.

## Создание/обновление контейнера (если нужно)

Нужны Docker Compose, NVIDIA Container Toolkit, рабочий драйвер и X11
для GUI. Не пересобирайте запущенный проверенный контейнер без причины.

На хосте:

```bash
mkdir -p "$HOME/robotics/research-data/runs/isaaclab-3.0.0"
cd "$HOME/robotics/IsaacLab-3.0.0"
./docker/container.py config base \
  --files ../../ugv-route-planning/docker/compose.vkr-3.0.0.yaml \
  --suffix vkr-3-0-0

./docker/container.py start base \
  --files ../../ugv-route-planning/docker/compose.vkr-3.0.0.yaml \
  --suffix vkr-3-0-0
```

При первом запросе X11 forwarding ответьте y. Используется актуальный DISPLAY.
start может пересобрать образ и пересоздать контейнер; файлы, находящиеся
только внутри него, не считаются сохранёнными данными.

Для штатного входа:
```bash
./docker/container.py enter base --suffix vkr-3-0-0
```

## Пути (главное отличие от EA)

`ugv-route-planning` и `research-data` смонтированы только для чтения,
а вложенный `/workspace/research-data/runs` — отдельный writable mount
в `~/robotics/research-data/runs/isaaclab-3.0.0`.
Редактировать код и выполнять Git следует на хосте.
Подробная карта: [WORKSPACE](../docs/WORKSPACE.md).

## Isaac / запуск сценариев

Внутри контейнера:

```bash
cd /workspace/isaaclab
./isaaclab.sh -p -c "import isaaclab; print(isaaclab.__file__)"
nvidia-smi
```

Python-зависимости находятся в виртуальном окружении GA.
Прямой `/isaac-sim/python.sh` для Isaac Lab сценариев приводил к
ModuleNotFoundError. Не устанавливайте заново зависимости в контейнер.

Основной заезд:

```bash
./isaaclab.sh -p /workspace/ugv-route-planning/scripts/run_agro_field.py \
  --viz kit --device cpu --render
```

Для вычисления без окна: `--viz none --device cpu`.
Для открытия уже существующего USD без контроллера:

```bash
cd /isaac-sim
./isaac-sim.sh
```

В GUI File → Open выберите рабочую сцену или `scene_copy/` конкретного
заезда. Не сохраняйте изменения поверх исходника или законченного прогона.
Если нужно сохранить экспериментальную копию, создайте новый writable
каталог в runs и сохраните рядом все необходимые зависимости.

`scripts/gui.sh` также запускает пустую сцену через launcher GA
(интеграционную проверку этого обновлённого helper ещё предстоит выполнить).

Исторический диагностический probe (при необходимости):

```bash
cd /workspace/isaaclab
./isaaclab.sh -p /workspace/ugv-route-planning/scripts/ugv_programmed_probe.py \
  --viz none --motion sequence --device cpu
```

## Остановка и воспроизводимость

На хосте:

```bash
docker stop isaac-lab-base-vkr-3-0-0
docker inspect --format '{{.Image}}' isaac-lab-base-vkr-3-0-0
```

Для обычной остановки используйте docker stop: container.py stop в этой
версии вызывает compose down --volumes и может удалить тома.
При проблемах с X11 после перезагрузки возобновите штатный start
с теми же GA-параметрами.

Фактический ID образа, коммиты, seed, входы, параметры и команда
сохраняются в паспорте [experiment.example.yaml](../configs/experiment.example.yaml).
Текущее имя latest само по себе не фиксирует версию.
