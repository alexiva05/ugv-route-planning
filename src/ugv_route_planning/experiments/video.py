"""Presentation of recorded v1 navigation runs. No live simulator dependencies."""
from dataclasses import dataclass

from ..sensors.lidar import PERIOD_NS

DEMO = (("crossing/crossing", 1), ("lane/temporary", 2), ("noise/west-turn-43", 6))
CREDITS = (
    "Автономная навигация гусеничного робота",
    "Agro Field v1    /    NVIDIA Isaac Sim    /    Запись PhysX",
    "Управление по одометрии и LiDAR. Физика 60 Гц, сканы 10 Гц.",
    "Кукуруза © 2026 Łukasiewicz – PIT   •   FieldForge   •   поворот и масштаб",
    "github.com/l-pit/pit.fieldforge/tree/ab0784c/data/sample_models",
    "Деревья и текстуры грунта — Poly Haven, CC0",
    "CC BY-NC-SA 4.0    •    creativecommons.org/licenses/by-nc-sa/4.0/",
)


@dataclass(frozen=True)
class Clip:
    case: str
    stride: int
    run: str
    scans: int
    record: dict

    @property
    def frames(self):
        return len(range(0, self.scans, self.stride))

    @property
    def title(self):
        name = self.case.split("/")[-1]
        if name == "track-crossing":
            return "Сопровождение цилиндра по LiDAR"
        name = name.removeprefix("track-")
        if name == "crossing":
            return "Пересечение пути"
        if name == "temporary":
            return "Временное препятствие"
        if name in ("static", "fixed"):
            return "Остановка перед препятствием"
        if self.case.endswith("clear"):
            return "Свободный маршрут"
        if self.case.endswith("side"):
            return "Препятствие сбоку"
        return "Объезд по новому плану A*"

    def captions(self):
        """One caption at a time, derived from the recorded simulation clock."""
        changes = {0: "Робот следует по маршруту A* с обратной связью по одометрии."}
        if self.record.get("noise_seed") is not None:
            changes[0] = f"Шум гироскопа σ = 0,005°/с. Начальное значение генератора — {int(self.record['noise_seed'])}."
        events = self.record["navigation_events"]
        for order, e in enumerate(events):
            frame = (e["stamp_ns"]-1)//PERIOD_NS
            index = max(0, (frame+self.stride-1)//self.stride)
            labels = {
                "detected": "LiDAR обнаружил препятствие. Контроллер начал торможение.",
                "mapped": "Объект добавлен на карту. Коридор маршрута свободен.",
                "waiting": "Привод остановлен. Робот ждёт, пока путь освободится.",
                "replanned": "A* построил объезд. Робот следует по новому маршруту.",
                "resumed": "Три скана подтвердили свободный путь. Робот продолжил движение.",
            }
            if self.case.endswith("/track-crossing") and e["action"] == "waiting":
                changes[index] = "Привод остановлен. Фиолетовый контур следует за цилиндром."
            elif self.case.endswith("/crossing") and order > 0 and e["action"] == "detected":
                changes[index] = "Два фиолетовых контура — две оценки положения одного цилиндра."
            elif e["action"] in labels:
                changes[index] = labels[e["action"]]
        if self.record["status"] == "goal_reached":
            error = f"{100*self.record['goal_error_m']:.2f}".replace(".", ",")
            final = f"Цель достигнута. Ошибка финиша по PhysX — {error} см."
            changes[self.frames] = final
        else:
            changes[self.frames] = "Путь остался перекрыт. Заезд завершён с остановленным приводом."
        return sorted((i, text) for i, text in changes.items() if i <= self.frames)


def text_filter(text, x, y, size, color="white", *, bold=False, enable=None):
    """Only fixed captions and formatted numeric measurements enter the filter."""
    font = "DejaVuSans-Bold" if bold else "DejaVuSans"
    value = (f"drawtext=fontfile=/usr/share/fonts/truetype/dejavu/{font}.ttf:"
             f"text='{text}':expansion=none:x={x}:y={y}:fontsize={size}:fontcolor={color}")
    return value if enable is None else value+f":enable='{enable}'"


def clip_filter(clip):
    filters = [
        "scale=1280:720:flags=lanczos", "setsar=1", "format=yuv420p",
        "tpad=stop_mode=clone:stop_duration=2.5",
        "drawbox=x=0:y=0:w=iw:h=74:color=0x071f25@0.91:t=fill",
        "drawbox=x=0:y=624:w=iw:h=96:color=0x071f25@0.94:t=fill",
        text_filter(clip.title, 30, 18, 32, bold=True),
        text_filter(f"ISAAC SIM    /    ЗАПИСЬ PHYSX    /    ×{clip.stride}", "w-tw-30", 26, 19, "0x94edcb", bold=True),
    ]
    for x, label, color in [(32, "План A*", "0x4Aff65"), (215, "След робота", "0xFFE451"),
                            (454, "Лучи LiDAR", "0x56D7FF"), (695, "Попадания", "0xFF736C"),
                            (924, "Оценка препятствия", "0xE295FF")]:
        filters.append(text_filter(label, x, 682, 20, color, bold=True))
    captions = clip.captions()
    for i, (start, text) in enumerate(captions):
        stop = captions[i+1][0] if i+1 < len(captions) else clip.frames+25
        filters.append(text_filter(text, 30, 638, 25, enable=f"between(n,{start},{stop-1})"))
    return ",".join(filters+["fps=30"])


def credit_filter():
    return ",".join(text_filter(line, "(w-tw)/2", y, size, color, bold=i == 0)
                    for i, (line, y, size, color) in enumerate(zip(
                        CREDITS, (123, 194, 257, 390, 433, 479, 551),
                        (40, 26, 24, 21, 20, 21, 23),
                        ("white", "0x94edcb", "white", "white", "0xbadad3", "white", "0x94edcb"))))
