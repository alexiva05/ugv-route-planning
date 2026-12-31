# Agro Field v1

Основной сценарий для новых экспериментов с управлением. На участке 15 × 13 м
четыре грядки длиной 9 м и шириной 1 м. Смещённые торцы двух средних грядок
задают три прохода шириной 2 м. A* строит маршрут от (−3,5, −3) до (3,5, 3)
по известной карте. [Протокол и идентификаторы заездов](../../reports/agro_field_v1_2026-12-31.md).

## Запуск из корня проекта на хосте

Для кинематической проверки достаточно Python 3.10+ и карты из Git.

```bash
python3 scripts/plan_agro_field.py --scenario assets/agro-field-v1/scenario.json \
  --output-dir "$(mktemp -d)/run"
```

Для просмотра при запущенном [GA-контейнере](../../docker/README.md)
и подготовленных моделях выполните `bash scripts/show_agro_field_v1.sh`.
Это новый заезд по одометрии с гироскопом +0,1°/с и визуализацией LiDAR.
Журналы появятся в `~/robotics/research-data/runs/isaaclab-3.0.0/agro-field-v1-gui/`.

Для отдельного заезда без окна используйте команду ниже. При парном сравнении
повторите её с `--pose-source odometry`, сохранив остальные параметры.

```bash
dir=/workspace/research-data/assets/agro-field-v1-preview
docker exec -w /workspace/isaaclab isaac-lab-base-vkr-3-0-0 \
  ./isaaclab.sh -p /workspace/ugv-route-planning/scripts/run_agro_field.py \
  --field "$dir/field.usda" --scenario /workspace/ugv-route-planning/assets/agro-field-v1/scenario.json \
  --device cpu --viz none --lidar --gyro --bias-deg-s 0.1 --pose-source physx \
  --output-dir /workspace/research-data/runs/agro-field-v1
```

## Внешние модели и сборка

В каталоге `~/robotics/research-data/assets/` храните следующие папки.
Имена файлов и SHA-256 приведены в двух манифестах рядом с картой.

- `fieldforge-ab0784c/` содержит `Corn/` и `LICENSE` из
  [FieldForge, data/sample_models](https://github.com/l-pit/pit.fieldforge/tree/ab0784c529e92df8e8cd5551278d4e70c9de9a80/data/sample_models).
  Модели и текстуры кукурузы © 2026 Łukasiewicz – PIT,
  [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/).
  Использованы 10 вариантов V3. Генератор поворачивает растения из Y-up
  в Z-up, увеличивает их для наглядности и размещает в два ряда на грядке.
  Условия автора для моделей, производных изображений и датасетов включают
  некоммерческое использование, указание авторства и сохранение лицензии.
- `polyhaven-agro-v1/` содержит [Jacaranda Tree](https://polyhaven.com/a/jacaranda_tree)
  в формате USD 1K с папкой `textures/`, а также диффузные карты JPG 2K
  [Farm Soil](https://polyhaven.com/a/farm_soil) и [Brown Mud Dry](https://polyhaven.com/a/brown_mud_dry).
  Источник — Poly Haven, [CC0](https://polyhaven.com/license).
  Деревья уменьшены и повёрнуты относительно исходной модели.

Если сборка уже есть, повторно создавать её не нужно. Для первой сборки
из локальных ресурсов выполните

```bash
python3 scripts/build_agro_field_v1.py \
  --output-dir "$HOME/robotics/research-data/assets/agro-field-v1-preview"
```

Генератор проверяет контрольные суммы и создаёт только новый каталог.
Суффикс `-preview` сохранён для совместимости с первыми заездами.
Слой `field.usda` использует пути контейнера `/workspace/research-data/assets/`.
Для переноса нужны оба каталога моделей, включая текстуры и вложенные USD.
Копия сцены заезда содержит ссылки на эти файлы.

## Геометрия

Рельеф грядок, 192 растения, кроны и текстура грунта относятся к визуализации.
В PhysX остаётся одна плоская опора Stage 3. Для LiDAR и физики используются
четыре прямоугольных коллайдера грядок и шесть цилиндрических стволов.
Виртуальные границы карты не создают стен. Текущая проверка зазора
геометрическая, физические контакты отдельно не регистрируются.
