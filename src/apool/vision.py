"""Камера и задержки. Здесь не про физику шара, а про то, успеет ли система.

Реактивно корректировать катящийся шар не выйдет: покадровая цепочка даёт
десятки миллисекунд. Поэтому архитектура — предсказание траектории сразу
после удара и заранее назначенный импульс, а не обратная связь по видео.
"""

import math

from . import params as P
from .ball import outer_r


def mm_per_px():
    return P.TABLE_MM[0] / P.CAM_PX[0]


def ball_px():
    return P.BALL_D / mm_per_px()


def parallax_mm(tilt_deg=None):
    """Видимый центр сферы смещён от точки контакта на h·tan(наклон).

    У надголовной камеры ~0, у наклонной — до трети шара. Калибруется,
    но забыть про это = систематическая ошибка прицела.
    """
    tilt = P.CAM_TILT_DEG if tilt_deg is None else tilt_deg
    return (outer_r() * 1000.0) * math.tan(math.radians(tilt))


def latency_ms():
    return P.LAT_CAM_MS + P.LAT_INFER_MS + P.LAT_RADIO_MS


def travel_during_latency(v):
    """Сколько шар проедет, пока система думает — это и есть бюджет на исправление."""
    return v * latency_ms() / 1000.0
