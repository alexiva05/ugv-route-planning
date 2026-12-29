# Единый интерфейс дифференциального привода (21.12.2026)

Рефакторинг поверх физически проверенного A* baseline
`20261221T140717_443712Z` на ветке migration/isaaclab-3.0.0, bbd1fa2.
Модель сцены и её физические параметры не изменены.

## Слои

```text
Follower / будущая RL-политика / будущий ROS 2 адаптер
                  |
              MotionCommand(v, w)
                  |
             DifferentialDrive
    ограничение -> slew -> смешивание
                  |
        TrackCommand(PosX, NegX)
                  |
       TrackBackend (write(command))
           /                  \
PhysxSurfaceVelocityBackend   MemoryTrackBackend (offline)
           |
         PhysX
```

- `src/ugv_route_planning/drive/interface.py` — без Isaac и ROS:
  неизменяемые команды, параметры профиля, ограничения,
  плавный разгон/торможение, дифференциальное смешивание,
  немедленная команда нулевой скорости при остановке.
- `src/ugv_route_planning/drive/physx_backend.py` — единственная точка записи
  команд на две USD-гусеницы во время заезда. Использует
  уже подготовленные `physxSurfaceVelocity:surfaceVelocity` и локальную +Y.
- `Follower.target(x, y, heading, applied)` выдаёт команды корпуса,
  а не команды конкретных USD-атрибутов. Последняя применённая **команда**
  `applied` позволяет сохранить остановку перед следующим waypoint.
- `DifferentialDrive.step(target, dt)` возвращает применённую пару
  гусеничных команд; `drive.current` — применённая команда корпуса,
  а не одометрия. Ограничения и формула остались прежними.

Пример автономного использования:

```python
from ugv_route_planning.drive import (
    DifferentialDrive, MemoryTrackBackend, MotionCommand,
)

drive = DifferentialDrive(MemoryTrackBackend())
tracks = drive.step(MotionCommand(forward_mps=0.225, yaw_rad_s=0.0), dt=1/60)
print(tracks)
drive.stop()
```

В Isaac вместо MemoryTrackBackend используется
`PhysxSurfaceVelocityBackend(attrs, Gf.Vec3f)`.

Профиль Stage 3: колея 0,80 м, продольная команда ±0,225 м/с,
угловая ±0,375 рад/с, ограничение скорости изменения
0,25 м/с² и 0,50 рад/с². PosX = v + 0,4w, NegX = v - 0,4w.
Это калиброванная шкала команд *симулятора*, не истинная скорость корпуса.
Для стандартного ROS 2 /cmd_vel потребуется калиброванное сопоставление
физических целевых скоростей с командами привода и watchdog; настоящий
hardware backend, энкодеры, E-stop, ROS 2 и RL пока не реализованы.
Python-интерфейс рассчитан на одиночный заезд; для векторизованного RL
потребуется эквивалентная тензорная реализация.

При ошибке backend пытается обнулить обе стороны. Ошибка фиксируется
в драйвере, следующий шаг запрещён до явного успешного stop().
Это предотвращает продолжение команд в программе, но не гарантирует
физический останов при неисправности backend.

## Проверка

```bash
python3 -m unittest discover -s tests -v
python3 scripts/plan_agro_field.py --output-dir /tmp/agro-drive-refactor
```

32 автономных теста. Для заезда отдельно проверено, что до и после
рефакторинга `plan.json`, `kinematic_trajectory.csv`, `result.json`
совпадают побайтно. Тест сравнения исторических формул прогоняет 1000
последовательных комбинаций команд. Новый Isaac runner добавляет
в CSV два столбца: forward_command_mps, yaw_command_rad_s; в metadata —
профиль и хеши обоих новых модулей. Никаких изменений в полях/коллайдерах.
Исторические probe и teleop оставлены как независимые калибровочные
скрипты, а не перенесены в новый интерфейс.

## Фактическая проверка

21.12.2026 выполнен повторный CPU-заезд `20261221T153951_498921Z`.
`result.json` полностью совпал с первым физическим заездом,
а все 1894 записи CSV совпали по исходным столбцам. Для новых двух
столбцов команды справедливы PosX = v+0,4w и NegX = v-0,4w с нулевой
численной невязкой. Ошибка цели 0,056448 м. Исходная модель неизменна.

В текущей структуре файлов интерфейс размещён в пакете drive;
`from ugv_route_planning.drive import MotionCommand, DifferentialDrive`
остаётся рабочим публичным импортом. Рефакторинг структуры прошёл
34 автономных теста; новый физический заезд необходим отдельно.
Инструкция запуска: [README](../README.md).
