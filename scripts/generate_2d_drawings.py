# -*- coding: utf-8 -*-
"""
Генератор комплекта 2D-чертежей внутренней компоновки и общего расположения
тримарана на подводных крыльях пр. ЮЦСС-40СПК «Тритан-Карго».

Выходные форматы:
1. DXF R2010 (ЕСКД / слои для прямого открытия и редактирования в КОМПАС-3D):
   - drawings_2d/Tritan_Cargo_40_General_Arrangement_KOMPAS.dxf (сводный чертёж 4 видов со штампом ЕСКД)
   - drawings_2d/Sheet1_Longitudinal_Section_KOMPAS.dxf (продольный разрез по отсекам I-VIII)
   - drawings_2d/Sheet2_Transverse_Midship_Section_KOMPAS.dxf (поперечный разрез С1б/С2ц/С3б + ПП + СПК)
   - drawings_2d/Sheet3_Deck_Plans_Hold_PP_Cargo_KOMPAS.dxf (планы трюма, ПП и грузовой палубы)
2. Высокочёткие инженерные листы PNG (300 DPI) и векторные SVG для визуального контроля и отчёта.
"""

from pathlib import Path
import math
import ezdxf
from ezdxf.enums import TextEntityAlignment
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patches as patches
from matplotlib.lines import Line2D

PROJECT_ROOT = Path(__file__).resolve().parent.parent
OUT_DIR = PROJECT_ROOT / "drawings_2d"
OUT_DIR.mkdir(parents=True, exist_ok=True)

# Координаты 7 главных поперечных водонепроницаемых переборок (м от транца X=0):
BULKHEADS_X = [4.0, 11.5, 14.0, 19.5, 26.0, 31.0, 35.0]

COMPARTMENTS = [
    ("I",   0.0,  4.0,  "Водомётный отсек (3хВД-710)"),
    ("II",  4.0,  11.5, "Машинное отд. (3хДД 16M33) + КК"),
    ("III", 11.5, 14.0, "Электростанция (2хДГ 75кВт, ГРЩ)"),
    ("IV",  14.0, 19.5, "Топливный отсек (2хТР по 10 т)"),
    ("V",   19.5, 26.0, "Сухой тех. трюм / ЗИП / ОВКВ"),
    ("VI",  26.0, 31.0, "Отсек носового СПК и НПУ 90кВт"),
    ("VII", 31.0, 35.0, "Форпик-буфер и цепной ящик"),
    ("VIII",35.0, 40.0, "Носовой отсек БЭС: АКБ, платы, дат."),
]


def setup_dxf_layers(doc):
    layers = [
        ("HULL_OUTLINE", 7, 50),       # белый/чёрный основной контур 0.50 мм
        ("BULKHEADS_WT", 1, 35),       # красный - водонепроницаемые переборки
        ("FOILS_SPK", 5, 40),          # синий - система подводных крыльев
        ("EQUIPMENT_ENG", 3, 30),      # зелёный - двигатели, водомёты, баки
        ("AUTOMATION_BES", 6, 25),     # пурпурный - АКБ, платы, сенсоры БЭС
        ("CARGO_RORO", 30, 25),        # оранжевый - груз и аппарель
        ("WATERLINES_CG", 4, 18),      # голубой - КВЛ, ВЛ крыла, ЦТ, метацентр
        ("DIMENSIONS", 8, 18),         # серый - размерные линии
        ("TEXT_NOTES", 7, 25),         # подписи
        ("ESKD_FRAME", 7, 50),         # рамка и штамп ГОСТ 2.104
    ]
    for name, color, lw in layers:
        if name not in doc.layers:
            doc.layers.add(name=name, color=color, lineweight=lw)


def add_dxf_dim_h(msp, x1, x2, y_ref, y_dim, label):
    msp.add_line((x1, y_ref), (x1, y_dim), dxfattribs={"layer": "DIMENSIONS"})
    msp.add_line((x2, y_ref), (x2, y_dim), dxfattribs={"layer": "DIMENSIONS"})
    msp.add_line((x1, y_dim), (x2, y_dim), dxfattribs={"layer": "DIMENSIONS"})
    msp.add_text(
        label,
        dxfattribs={"layer": "TEXT_NOTES", "height": 0.32},
    ).set_placement(((x1 + x2) / 2.0, y_dim + 0.12), align=TextEntityAlignment.BOTTOM_CENTER)


def add_dxf_dim_v(msp, x_ref, x_dim, z1, z2, label):
    msp.add_line((x_ref, z1), (x_dim, z1), dxfattribs={"layer": "DIMENSIONS"})
    msp.add_line((x_ref, z2), (x_dim, z2), dxfattribs={"layer": "DIMENSIONS"})
    msp.add_line((x_dim, z1), (x_dim, z2), dxfattribs={"layer": "DIMENSIONS"})
    msp.add_text(
        label,
        dxfattribs={"layer": "TEXT_NOTES", "height": 0.30, "rotation": 90},
    ).set_placement((x_dim - 0.15, (z1 + z2) / 2.0), align=TextEntityAlignment.BOTTOM_CENTER)


def draw_longitudinal_dxf(msp, ox=0.0, oz=0.0):
    """Продольный разрез тримарана (масштаб 1:1 в метрах, адаптирован под КОМПАС-3D)."""
    # Внешний контур корпуса: транец X=0, киль Z=0..X=35, подъём волнопронзающего форштевня X=35..40 до Z=3.8
    hull_pts = [
        (ox + 0.0, oz + 0.0),
        (ox + 34.5, oz + 0.0),
        (ox + 38.5, oz + 1.2),
        (ox + 40.0, oz + 3.6),
        (ox + 36.2, oz + 4.0),
        (ox + 35.0, oz + 4.0),
        (ox + 33.2, oz + 6.5),
        (ox + 0.5, oz + 6.5),
        (ox + 0.0, oz + 4.0),
        (ox + 0.0, oz + 0.0),
    ]
    msp.add_lwpolyline(hull_pts, dxfattribs={"layer": "HULL_OUTLINE"})

    # Палуба трюма Z=2.5 м (0..38.8 м) и палуба ПП / грузовая палуба Z=4.0 м (0..36.2 м)
    msp.add_line((ox + 0.0, oz + 2.5), (ox + 39.0, oz + 2.5), dxfattribs={"layer": "HULL_OUTLINE"})
    msp.add_line((ox + 0.0, oz + 4.0), (ox + 36.2, oz + 4.0), dxfattribs={"layer": "HULL_OUTLINE"})
    # Двойное дно Z=0.45 м
    msp.add_line((ox + 4.0, oz + 0.45), (ox + 35.0, oz + 0.45), dxfattribs={"layer": "DIMENSIONS"})

    # 7 водонепроницаемых переборок (Z=0..4.0 м)
    for bx in BULKHEADS_X:
        msp.add_line((ox + bx, oz + 0.0), (ox + bx, oz + 4.0), dxfattribs={"layer": "BULKHEADS_WT"})
    # Переборка между грузовым ангаром Ro-Ro и жилым блоком экипажа (3 чел.) на X=25.5 м (Z=4.0..6.5 м)
    msp.add_line((ox + 25.5, oz + 4.0), (ox + 25.5, oz + 6.5), dxfattribs={"layer": "BULKHEADS_WT"})

    # Подводные крылья (вылет до Z=-2.00 м => общая высота 8.50 м):
    for fx, chord, name in [(9.0, 1.28, "Кормовое СПК (S=12.8 м2)"), (28.5, 1.10, "Носовое СПК (S=10.56 м2)")]:
        # Стойка
        msp.add_lwpolyline([
            (ox + fx - 0.31, oz + 1.4),
            (ox + fx + 0.31, oz + 1.4),
            (ox + fx + 0.28, oz - 1.90),
            (ox + fx - 0.28, oz - 1.90),
            (ox + fx - 0.31, oz + 1.4),
        ], dxfattribs={"layer": "FOILS_SPK"})
        # Профиль крыла на Z=-2.0..-1.88
        msp.add_lwpolyline([
            (ox + fx - chord * 0.5, oz - 1.94),
            (ox + fx - chord * 0.15, oz - 1.88),
            (ox + fx + chord * 0.5, oz - 1.95),
            (ox + fx - chord * 0.15, oz - 2.00),
            (ox + fx - chord * 0.5, oz - 1.94),
        ], dxfattribs={"layer": "FOILS_SPK"})
        msp.add_text(name, dxfattribs={"layer": "FOILS_SPK", "height": 0.26}).set_placement(
            (ox + fx, oz - 2.40), align=TextEntityAlignment.TOP_CENTER
        )

    # Оборудование внутри отсеков:
    # Водомёт ВД-710 (X=0..3.6)
    msp.add_lwpolyline([
        (ox + 2.8, oz + 0.0), (ox + 1.2, oz + 0.9), (ox + 0.0, oz + 0.9),
        (ox + -0.5, oz + 1.15), (ox + 0.0, oz + 1.45), (ox + 1.6, oz + 1.45), (ox + 3.5, oz + 0.0)
    ], dxfattribs={"layer": "EQUIPMENT_ENG"})
    # Главный дизель Baudouin 16M33.3 (X=5.8..8.56, Z=1.45..3.37 -> зазор 51 см до потолка ПП 3.88!)
    msp.add_lwpolyline([
        (ox + 5.8, oz + 1.45), (ox + 8.56, oz + 1.45), (ox + 8.56, oz + 3.37),
        (ox + 5.8, oz + 3.37), (ox + 5.8, oz + 1.45)
    ], dxfattribs={"layer": "EQUIPMENT_ENG"})
    msp.add_line((ox + 3.2, oz + 1.25), (ox + 5.8, oz + 1.75), dxfattribs={"layer": "EQUIPMENT_ENG"})
    # ДГ 2х75 кВт и ГРЩ (X=12.0..13.6)
    msp.add_lwpolyline([
        (ox + 12.0, oz + 2.50), (ox + 13.6, oz + 2.50), (ox + 13.6, oz + 3.65),
        (ox + 12.0, oz + 3.65), (ox + 12.0, oz + 2.50)
    ], dxfattribs={"layer": "EQUIPMENT_ENG"})
    # Топливный резервуар 10 т (проекция из С1б/С3б: X=14.3..19.3, Z=1.80..3.60 -> зазор 28 см до 3.88!)
    msp.add_lwpolyline([
        (ox + 14.3, oz + 1.80), (ox + 19.3, oz + 1.80), (ox + 19.3, oz + 3.60),
        (ox + 14.3, oz + 3.60), (ox + 14.3, oz + 1.80)
    ], dxfattribs={"layer": "EQUIPMENT_ENG"})
    # НПУ 90 кВт (X=29.8, Z=0.75)
    msp.add_circle((ox + 29.8, oz + 0.80), radius=0.33, dxfattribs={"layer": "EQUIPMENT_ENG"})

    # Носовой 5-метровый отсек БЭС (X=35.2..39.0): АКБ сверху в ПП, платы ниже, датчики в киле!
    msp.add_lwpolyline([
        (ox + 35.3, oz + 2.60), (ox + 37.8, oz + 2.60), (ox + 37.8, oz + 3.70),
        (ox + 35.3, oz + 3.70), (ox + 35.3, oz + 2.60)
    ], dxfattribs={"layer": "AUTOMATION_BES"})
    msp.add_lwpolyline([
        (ox + 35.3, oz + 1.25), (ox + 37.3, oz + 1.25), (ox + 37.3, oz + 2.35),
        (ox + 35.3, oz + 2.35), (ox + 35.3, oz + 1.25)
    ], dxfattribs={"layer": "AUTOMATION_BES"})
    msp.add_circle((ox + 36.0, oz + 0.55), radius=0.25, dxfattribs={"layer": "AUTOMATION_BES"})

    # Грузовые контейнеры/паллеты Ro-Ro на верхней палубе (X=1.8..24.6, Z=4.0..6.1) + кормовая рампа
    for cx in [2.0, 8.3, 14.6, 20.9]:
        msp.add_lwpolyline([
            (ox + cx, oz + 4.05), (ox + cx + 3.4, oz + 4.05),
            (ox + cx + 3.4, oz + 5.95), (ox + cx, oz + 5.95), (ox + cx, oz + 4.05)
        ], dxfattribs={"layer": "CARGO_RORO"})
    # Кормовая аппарель Ro-Ro (в походном и пунктиром опущенном положении)
    msp.add_lwpolyline([
        (ox + 0.0, oz + 4.0), (ox + 0.45, oz + 6.35), (ox + 0.20, oz + 6.35), (ox - 0.20, oz + 4.0)
    ], dxfattribs={"layer": "CARGO_RORO"})

    # Складная сенсорная мачта МАНС на крыше рубки (X=30.5, Z=6.5..8.5)
    msp.add_lwpolyline([
        (ox + 30.3, oz + 6.5), (ox + 30.7, oz + 6.5), (ox + 30.55, oz + 8.3), (ox + 30.45, oz + 8.3), (ox + 30.3, oz + 6.5)
    ], dxfattribs={"layer": "AUTOMATION_BES"})
    msp.add_lwpolyline([
        (ox + 29.7, oz + 8.3), (ox + 31.3, oz + 8.3), (ox + 31.3, oz + 8.5), (ox + 29.7, oz + 8.5), (ox + 29.7, oz + 8.3)
    ], dxfattribs={"layer": "AUTOMATION_BES"})

    # Ватерлинии и ЦТ:
    msp.add_line((ox - 1.5, oz + 1.28), (ox + 41.5, oz + 1.28), dxfattribs={"layer": "WATERLINES_CG"})
    msp.add_line((ox - 1.5, oz - 0.85), (ox + 41.5, oz - 0.85), dxfattribs={"layer": "WATERLINES_CG"})
    msp.add_circle((ox + 17.41, oz + 3.14), radius=0.28, dxfattribs={"layer": "WATERLINES_CG"})
    msp.add_text("ЦТ (Xg=17.41м; Zg=3.14м)", dxfattribs={"layer": "WATERLINES_CG", "height": 0.28}).set_placement(
        (ox + 17.8, oz + 3.25), align=TextEntityAlignment.BOTTOM_LEFT
    )

    # Подписи отсеков
    for rom, x1, x2, desc in COMPARTMENTS:
        msp.add_text(f"Отсек {rom}", dxfattribs={"layer": "TEXT_NOTES", "height": 0.28}).set_placement(
            (ox + (x1 + x2) / 2.0, oz + 0.65), align=TextEntityAlignment.BOTTOM_CENTER
        )

    # Габаритные размеры
    add_dxf_dim_h(msp, ox + 0.0, ox + 35.0, oz + 6.5, oz + 9.1, "Промежуточная и грузовая палубы: 35 000 мм")
    add_dxf_dim_h(msp, ox + 35.0, ox + 40.0, oz + 4.0, oz + 9.1, "Нос: 5 000 мм")
    add_dxf_dim_h(msp, ox + 0.0, ox + 40.0, oz + 0.0, oz + 9.9, "Длина габаритная LOA = 40 000 мм")
    add_dxf_dim_v(msp, ox + 0.0, ox - 1.8, oz - 2.0, oz + 0.0, "СПК 2000")
    add_dxf_dim_v(msp, ox + 0.0, ox - 1.8, oz + 0.0, oz + 2.5, "Трюм 2500")
    add_dxf_dim_v(msp, ox + 0.0, ox - 1.8, oz + 2.5, oz + 4.0, "ПП 1500")
    add_dxf_dim_v(msp, ox + 0.0, ox - 1.8, oz + 4.0, oz + 6.5, "Груз 2500")
    add_dxf_dim_v(msp, ox + 0.0, ox - 2.9, oz - 2.0, oz + 6.5, "Hобщ = 8 500 мм")


def draw_transverse_dxf(msp, oy=52.0, oz=0.0):
    """Поперечный разрез по миделю (эскизы №1, 2, 4, 5: С1б 3м + С2ц 5м + С3б 3м = 11м)."""
    # 3 V-образных корпуса трюма:
    hulls = [
        ("С1б (3.0 м)", -5.5, -2.5, -4.0),
        ("С2ц (5.0 м)", -2.5, +2.5,  0.0),
        ("С3б (3.0 м)", +2.5, +5.5, +4.0),
    ]
    for label, y1, y2, yc in hulls:
        pts = [
            (oy + y1, oz + 2.5),
            (oy + y1, oz + 1.6),
            (oy + yc, oz + 0.0),
            (oy + y2, oz + 1.6),
            (oy + y2, oz + 2.5),
        ]
        msp.add_lwpolyline(pts, dxfattribs={"layer": "HULL_OUTLINE"})
        msp.add_circle((oy + yc, oz + 0.42), radius=0.16, dxfattribs={"layer": "AUTOMATION_BES"})
        msp.add_text("дат", dxfattribs={"layer": "AUTOMATION_BES", "height": 0.22}).set_placement(
            (oy + yc, oz + 0.62), align=TextEntityAlignment.BOTTOM_CENTER
        )

    # ПП (Z=2.5..4.0) и Грузовой ангар (Z=4.0..6.5) со скруглением крыши
    msp.add_lwpolyline([
        (oy - 5.5, oz + 2.5), (oy + 5.5, oz + 2.5),
        (oy + 5.5, oz + 6.1), (oy + 5.0, oz + 6.5),
        (oy - 5.0, oz + 6.5), (oy - 5.5, oz + 6.1),
        (oy - 5.5, oz + 2.5),
    ], dxfattribs={"layer": "HULL_OUTLINE"})
    msp.add_line((oy - 5.5, oz + 4.0), (oy + 5.5, oz + 4.0), dxfattribs={"layer": "HULL_OUTLINE"})
    msp.add_line((oy - 5.5, oz + 3.88), (oy + 5.5, oz + 3.88), dxfattribs={"layer": "DIMENSIONS"})

    # Топливные резервуары ТР-1 (Y=-4.0) и ТР-2 (Y=+4.0), D=1.80 м, Z_center=2.70 м (верх 3.60 м, зазор 28 см!)
    for yc, tname in [(-4.0, "ТР-1 (10 т)"), (+4.0, "ТР-2 (10 т)")]:
        msp.add_circle((oy + yc, oz + 2.70), radius=0.90, dxfattribs={"layer": "EQUIPMENT_ENG"})
        msp.add_text(tname, dxfattribs={"layer": "EQUIPMENT_ENG", "height": 0.25}).set_placement(
            (oy + yc, oz + 2.70), align=TextEntityAlignment.MIDDLE_CENTER
        )

    # Центральный корпус: ДД / АКБ + платы автоматики
    msp.add_lwpolyline([
        (oy - 0.76, oz + 1.45), (oy + 0.76, oz + 1.45),
        (oy + 0.76, oz + 3.37), (oy - 0.76, oz + 3.37), (oy - 0.76, oz + 1.45)
    ], dxfattribs={"layer": "EQUIPMENT_ENG"})
    msp.add_text("ДД 16M33", dxfattribs={"layer": "EQUIPMENT_ENG", "height": 0.24}).set_placement(
        (oy, oz + 2.40), align=TextEntityAlignment.MIDDLE_CENTER
    )

    # Подводное крыло и 3 стойки (Y=-4.0; 0.0; +4.0, Z=0..-2.0 м, размах 10.0 м < 11.0 м!)
    for ys in [-4.0, 0.0, +4.0]:
        msp.add_lwpolyline([
            (oy + ys - 0.14, oz + 0.2), (oy + ys + 0.14, oz + 0.2),
            (oy + ys + 0.11, oz - 1.90), (oy + ys - 0.11, oz - 1.90), (oy + ys - 0.14, oz + 0.2)
        ], dxfattribs={"layer": "FOILS_SPK"})
    msp.add_lwpolyline([
        (oy - 5.0, oz - 1.90), (oy + 5.0, oz - 1.90),
        (oy + 5.0, oz - 2.00), (oy - 5.0, oz - 2.00), (oy - 5.0, oz - 1.90)
    ], dxfattribs={"layer": "FOILS_SPK"})

    # ЦТ, ЦВ и поперечный метацентр
    msp.add_circle((oy, oz + 0.84), radius=0.18, dxfattribs={"layer": "WATERLINES_CG"})
    msp.add_text("ЦВ (Zc=0.84м)", dxfattribs={"layer": "WATERLINES_CG", "height": 0.22}).set_placement(
        (oy + 0.28, oz + 0.84), align=TextEntityAlignment.MIDDLE_LEFT
    )
    msp.add_circle((oy, oz + 3.14), radius=0.22, dxfattribs={"layer": "WATERLINES_CG"})
    msp.add_text("ЦТ (Zg=3.14м)", dxfattribs={"layer": "WATERLINES_CG", "height": 0.24}).set_placement(
        (oy + 0.32, oz + 3.50), align=TextEntityAlignment.MIDDLE_LEFT
    )

    # Размеры ширины 3 + 5 + 3 = 11 м
    add_dxf_dim_h(msp, oy - 5.5, oy - 2.5, oz + 2.5, oz + 7.2, "3 000")
    add_dxf_dim_h(msp, oy - 2.5, oy + 2.5, oz + 2.5, oz + 7.2, "5 000")
    add_dxf_dim_h(msp, oy + 2.5, oy + 5.5, oz + 2.5, oz + 7.2, "3 000")
    add_dxf_dim_h(msp, oy - 5.5, oy + 5.5, oz + 6.5, oz + 8.0, "Ширина габаритная BOA = 11 000 мм")
    add_dxf_dim_h(msp, oy - 5.0, oy + 5.0, oz - 2.0, oz - 2.7, "Размах СПК = 10 000 мм (внутри габарита шлюза!)")


def draw_deck_plans_dxf(msp, ox=0.0, oy_base=-18.0):
    """3 горизонтальных плана палуб: Трюмы (24 отсека), Промежуточная палуба ПП, Грузовая палуба Ro-Ro."""
    plans = [
        ("ПЛАН ТРЮМОВ (Z = 1.50 м) — 24 водонепроницаемых отсека", oy_base),
        ("ПЛАН ПРОМЕЖУТОЧНОЙ ПАЛУБЫ ПП (Z = 3.20 м) — Баки 2х10т, ГД, ГРЩ, АКБ", oy_base - 15.5),
        ("ПЛАН ВЕРХНЕЙ ГРУЗОВОЙ ПАЛУБЫ Ro-Ro И МОДУЛЯ ЭКИПАЖА 3 ЧЕЛ. (Z = 4.80 м)", oy_base - 31.0),
    ]
    for idx, (title, yc) in enumerate(plans):
        msp.add_text(title, dxfattribs={"layer": "TEXT_NOTES", "height": 0.42}).set_placement(
            (ox + 20.0, yc + 6.2), align=TextEntityAlignment.BOTTOM_CENTER
        )
        if idx == 0:
            # 3 отдельных корпуса в плане трюмов
            # Центральный корпус С2ц (-2.5..+2.5, X=0..40)
            msp.add_lwpolyline([
                (ox + 0.0, yc - 2.5), (ox + 35.0, yc - 2.5), (ox + 40.0, yc + 0.0),
                (ox + 35.0, yc + 2.5), (ox + 0.0, yc + 2.5), (ox + 0.0, yc - 2.5)
            ], dxfattribs={"layer": "HULL_OUTLINE"})
            # Боковые корпуса С1б (+2.5..+5.5) и С3б (-5.5..-2.5), X=0..38
            for sgn in [+1, -1]:
                msp.add_lwpolyline([
                    (ox + 0.0, yc + sgn * 2.5), (ox + 34.0, yc + sgn * 2.5),
                    (ox + 38.0, yc + sgn * 4.0), (ox + 34.0, yc + sgn * 5.5),
                    (ox + 0.0, yc + sgn * 5.5), (ox + 0.0, yc + sgn * 2.5)
                ], dxfattribs={"layer": "HULL_OUTLINE"})
            for bx in BULKHEADS_X:
                y_lim = 5.5 if bx <= 34.5 else 2.5
                msp.add_line((ox + bx, yc - y_lim), (ox + bx, yc + y_lim), dxfattribs={"layer": "BULKHEADS_WT"})
            # 3 водомёта и 3 ГД
            for y_eng in [-4.0, 0.0, +4.0]:
                msp.add_lwpolyline([
                    (ox + 0.2, yc + y_eng - 0.55), (ox + 3.4, yc + y_eng - 0.55),
                    (ox + 3.4, yc + y_eng + 0.55), (ox + 0.2, yc + y_eng + 0.55), (ox + 0.2, yc + y_eng - 0.55)
                ], dxfattribs={"layer": "EQUIPMENT_ENG"})
                msp.add_lwpolyline([
                    (ox + 5.8, yc + y_eng - 0.76), (ox + 8.56, yc + y_eng - 0.76),
                    (ox + 8.56, yc + y_eng + 0.76), (ox + 5.8, yc + y_eng + 0.76), (ox + 5.8, yc + y_eng - 0.76)
                ], dxfattribs={"layer": "EQUIPMENT_ENG"})
        elif idx == 1:
            # Промежуточная палуба ПП: X=0..35, ширина 11 м + носовой конус 35..39
            msp.add_lwpolyline([
                (ox + 0.0, yc - 5.5), (ox + 35.0, yc - 5.5), (ox + 38.8, yc + 0.0),
                (ox + 35.0, yc + 5.5), (ox + 0.0, yc + 5.5), (ox + 0.0, yc - 5.5)
            ], dxfattribs={"layer": "HULL_OUTLINE"})
            for bx in BULKHEADS_X:
                msp.add_line((ox + bx, yc - 5.5), (ox + bx, yc + 5.5), dxfattribs={"layer": "BULKHEADS_WT"})
            # 2 Топливных бака ТР-1 и ТР-2 по 10 т (X=14.3..19.3, Y=+-4.0, D=1.80)
            for y_tk, nm in [(+4.0, "ТР-1 (10 т СМТ)"), (-4.0, "ТР-2 (10 т СМТ)")]:
                msp.add_lwpolyline([
                    (ox + 14.3, yc + y_tk - 0.90), (ox + 19.3, yc + y_tk - 0.90),
                    (ox + 19.3, yc + y_tk + 0.90), (ox + 14.3, yc + y_tk + 0.90), (ox + 14.3, yc + y_tk - 0.90)
                ], dxfattribs={"layer": "EQUIPMENT_ENG"})
                msp.add_text(nm, dxfattribs={"layer": "EQUIPMENT_ENG", "height": 0.28}).set_placement(
                    (ox + 16.8, yc + y_tk), align=TextEntityAlignment.MIDDLE_CENTER
                )
            # Кабельная магистраль и коммутация по ДП (эскиз №1)
            msp.add_line((ox + 11.5, yc + 0.0), (ox + 35.5, yc + 0.0), dxfattribs={"layer": "AUTOMATION_BES"})
            # АКБ LiFePO4 в носу
            msp.add_lwpolyline([
                (ox + 35.2, yc - 1.6), (ox + 37.8, yc - 1.6),
                (ox + 37.8, yc + 1.6), (ox + 35.2, yc + 1.6), (ox + 35.2, yc - 1.6)
            ], dxfattribs={"layer": "AUTOMATION_BES"})
        else:
            # Верхняя грузовая палуба Ro-Ro (X=0..35, Y=-5.5..+5.5)
            msp.add_lwpolyline([
                (ox + 0.0, yc - 5.5), (ox + 33.0, yc - 5.5), (ox + 35.0, yc - 3.5),
                (ox + 35.0, yc + 3.5), (ox + 33.0, yc + 5.5), (ox + 0.0, yc + 5.5), (ox + 0.0, yc - 5.5)
            ], dxfattribs={"layer": "HULL_OUTLINE"})
            msp.add_line((ox + 25.5, yc - 5.5), (ox + 25.5, yc + 5.5), dxfattribs={"layer": "BULKHEADS_WT"})
            # 2 ряда грузовых мест (8 евроконтейнеров / укрупнённых паллет-модулей суммарно 35 т)
            for row_y in [-2.6, +2.6]:
                for cx in [2.0, 8.0, 14.0, 20.0]:
                    msp.add_lwpolyline([
                        (ox + cx, yc + row_y - 1.25), (ox + cx + 4.8, yc + row_y - 1.25),
                        (ox + cx + 4.8, yc + row_y + 1.25), (ox + cx, yc + row_y + 1.25), (ox + cx, yc + row_y - 1.25)
                    ], dxfattribs={"layer": "CARGO_RORO"})
            # Кормовая аппарель Ro-Ro (4.4 x 4.2 м)
            msp.add_lwpolyline([
                (ox - 4.2, yc - 2.2), (ox + 0.0, yc - 2.2),
                (ox + 0.0, yc + 2.2), (ox - 4.2, yc + 2.2), (ox - 4.2, yc - 2.2)
            ], dxfattribs={"layer": "CARGO_RORO"})
            # 3 каюты экипажа + ходовой пост БЭС (X=25.5..34.5)
            for ky, kname in [(-3.4, "Каюта №1"), (0.0, "Пост БЭС / Рубка"), (+3.4, "Каюты №2-3 / Камбуз")]:
                msp.add_lwpolyline([
                    (ox + 26.2, yc + ky - 1.4), (ox + 32.5, yc + ky - 1.4),
                    (ox + 32.5, yc + ky + 1.4), (ox + 26.2, yc + ky + 1.4), (ox + 26.2, yc + ky - 1.4)
                ], dxfattribs={"layer": "AUTOMATION_BES"})
                msp.add_text(kname, dxfattribs={"layer": "TEXT_NOTES", "height": 0.28}).set_placement(
                    (ox + 29.35, yc + ky), align=TextEntityAlignment.MIDDLE_CENTER
                )


def generate_all_dxf():
    # 1. Сводный мастер-чертёж для КОМПАС-3D
    doc = ezdxf.new("R2010")
    doc.units = ezdxf.units.M
    setup_dxf_layers(doc)
    msp = doc.modelspace()
    draw_longitudinal_dxf(msp, ox=0.0, oz=0.0)
    draw_transverse_dxf(msp, oy=53.0, oz=0.0)
    draw_deck_plans_dxf(msp, ox=0.0, oy_base=-13.0)

    # Рамка и штамп ЕСКД (ГОСТ 2.104-2006)
    msp.add_lwpolyline([(-6.0, -53.0), (63.0, -53.0), (63.0, 12.5), (-6.0, 12.5), (-6.0, -53.0)], dxfattribs={"layer": "ESKD_FRAME"})
    msp.add_lwpolyline([(39.0, -53.0), (63.0, -53.0), (63.0, -47.5), (39.0, -47.5), (39.0, -53.0)], dxfattribs={"layer": "ESKD_FRAME"})
    msp.add_text("ЮЦСС-40СПК.00.00.000 ВО | Тримаран на СПК «Тритан-Карго» (40х11х8.5 м)", dxfattribs={"layer": "ESKD_FRAME", "height": 0.42}).set_placement(
        (51.0, -49.5), align=TextEntityAlignment.MIDDLE_CENTER
    )
    msp.add_text("Чертёж общего расположения и внутренних отсеков (Астрахань, РМРС) | Адаптировано для КОМПАС-3D", dxfattribs={"layer": "ESKD_FRAME", "height": 0.30}).set_placement(
        (51.0, -51.2), align=TextEntityAlignment.MIDDLE_CENTER
    )
    doc.saveas(OUT_DIR / "Tritan_Cargo_40_General_Arrangement_KOMPAS.dxf")

    # 2. Отдельные листы DXF для удобства импорта в чертежи КОМПАС-3D (.cdw/.frw):
    doc1 = ezdxf.new("R2010")
    setup_dxf_layers(doc1)
    draw_longitudinal_dxf(doc1.modelspace(), 0.0, 0.0)
    doc1.saveas(OUT_DIR / "Sheet1_Longitudinal_Section_KOMPAS.dxf")

    doc2 = ezdxf.new("R2010")
    setup_dxf_layers(doc2)
    draw_transverse_dxf(doc2.modelspace(), 0.0, 0.0)
    doc2.saveas(OUT_DIR / "Sheet2_Transverse_Midship_Section_KOMPAS.dxf")

    doc3 = ezdxf.new("R2010")
    setup_dxf_layers(doc3)
    draw_deck_plans_dxf(doc3.modelspace(), 0.0, 0.0)
    doc3.saveas(OUT_DIR / "Sheet3_Deck_Plans_Hold_PP_Cargo_KOMPAS.dxf")


def generate_engineering_png_sheets():
    """Строит высокодетализированные русскоязычные конструкторские чертежи PNG и SVG (ГОСТ-стиль)."""
    plt.rcParams["font.sans-serif"] = ["Segoe UI", "Arial", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False

    # ================= ЛИСТ 1: ПРОДОЛЬНЫЙ РАЗРЕЗ И ПЛАНЫ ПАЛУБ =================
    fig = plt.figure(figsize=(20, 14), dpi=240, facecolor="#F8FAFC")
    gs = fig.add_gridspec(3, 1, height_ratios=[1.35, 0.95, 0.95], hspace=0.34)

    # --- 1. Продольный разрез ---
    ax1 = fig.add_subplot(gs[0])
    ax1.set_facecolor("#FFFFFF")
    ax1.set_title(
        "ЛИСТ 1. ПРОДОЛЬНЫЙ РАЗРЕЗ ПО ОТСЕКАМ I–VIII И ВНУТРЕННЯЯ КОМПОНОВКА ТРИМАРАНА ПР. ЮЦСС-40СПК «ТРИТАН-КАРГО» (40,0 × 11,0 × 8,50 м)",
        fontsize=12.5, fontweight="bold", color="#0F172A", pad=10,
    )

    # Заливка ярусов корпуса
    hull_poly = patches.Polygon(
        [(0, 0), (34.5, 0), (38.5, 1.2), (40.0, 3.6), (36.2, 4.0), (0, 4.0)],
        closed=True, facecolor="#E2E8F0", edgecolor="#0F172A", linewidth=2.0,
    )
    cargo_poly = patches.Polygon(
        [(0.0, 4.0), (35.0, 4.0), (33.0, 6.5), (0.5, 6.5)],
        closed=True, facecolor="#FEF2F2", edgecolor="#B91C1C", linewidth=2.0,
    )
    ax1.add_patch(hull_poly)
    ax1.add_patch(cargo_poly)

    # Палубы Z=2.5 (ПП) и Z=4.0 (Грузовая)
    ax1.plot([0, 38.9], [2.5, 2.5], color="#1E293B", lw=1.8)
    ax1.plot([0, 36.2], [4.0, 4.0], color="#0F172A", lw=2.2)
    ax1.plot([0, 35.0], [3.88, 3.88], color="#64748B", lw=0.9, ls="--")  # линия набора потолка ПП

    # 7 главных водонепроницаемых переборок
    for bx in BULKHEADS_X:
        ax1.plot([bx, bx], [0.0, 4.0], color="#DC2626", lw=2.0)
    ax1.plot([25.5, 25.5], [4.0, 6.5], color="#DC2626", lw=2.0)

    # Подводные крылья (выпущены на Z=-2.00 м; пунктиром показано убранное положение в шторм/шлюзе!)
    for fx, ch, lbl in [(9.0, 1.28, "Кормовое СПК\n(10,0×1,28 м; S=12,8 м²)"), (28.5, 1.10, "Носовое СПК\n(9,6×1,10 м; S=10,56 м²)")]:
        ax1.add_patch(patches.Rectangle((fx - 0.30, -1.92), 0.60, 3.25, facecolor="#93C5FD", edgecolor="#1D4ED8", lw=1.6))
        ax1.add_patch(patches.Polygon(
            [(fx - ch*0.6, -1.95), (fx, -1.87), (fx + ch*0.6, -1.96), (fx, -2.00)],
            closed=True, facecolor="#1D4ED8", edgecolor="#1E3A8A", lw=1.5
        ))
        ax1.text(fx, -2.18, lbl, ha="center", va="top", fontsize=7.8, fontweight="bold", color="#1E3A8A")

    # Внутреннее оборудование
    # Водомёты ВД-710
    ax1.add_patch(patches.Polygon([(2.9, 0.0), (1.4, 0.85), (-0.4, 1.0), (-0.4, 1.45), (1.7, 1.45), (3.6, 0.0)],
                                  closed=True, facecolor="#38BDF8", edgecolor="#0369A1", lw=1.3))
    ax1.text(1.8, 1.65, "3×Водомёт\nВД-710", ha="center", fontsize=7.5, fontweight="bold", color="#0369A1")

    # Главные дизели 3 х Baudouin 16M33.3 (Z=1.45..3.37 -> зазор 51 см!)
    ax1.add_patch(patches.Rectangle((5.6, 1.45), 2.85, 1.92, facecolor="#86EFAC", edgecolor="#166534", lw=1.6))
    ax1.plot([3.2, 5.6], [1.2, 1.75], color="#166534", lw=2.0)
    ax1.text(7.02, 2.41, "3×ДД Baudouin\n16M33.3 (5295 кВт)\nзазор 51 см ≥ 10 см", ha="center", va="center", fontsize=7.3, fontweight="bold", color="#14532D")

    # ДГ и ГРЩ в отсеке III
    ax1.add_patch(patches.Rectangle((11.8, 2.55), 1.9, 1.15, facecolor="#FDE047", edgecolor="#854D0E", lw=1.3))
    ax1.text(12.75, 3.12, "2×ДГ 75кВт\nГРЩ / Щиты", ha="center", va="center", fontsize=6.8, fontweight="bold", color="#713F12")

    # Топливные баки 2х10 т (проекция из С1б/С3б, Z=1.80..3.60 -> зазор 28 см!)
    ax1.add_patch(patches.Rectangle((14.3, 1.80), 5.0, 1.80, facecolor="#FDBA74", edgecolor="#C2410C", lw=1.6, alpha=0.92))
    ax1.text(16.8, 2.70, "2×Топливных бака ТР-1, ТР-2\n(по 10 т СМТ = 20 т; Ø1,8×5,0 м)\nзазор до потолка ПП: 28 см ≥ 10 см", ha="center", va="center", fontsize=7.5, fontweight="bold", color="#7C2D12")

    # Технический трюм + кабельная трасса ПП (отсек V)
    ax1.plot([11.5, 35.5], [3.75, 3.75], color="#9333EA", lw=2.0, ls="-.")
    ax1.text(24.5, 3.52, "Кабельный коридор и коммутация ПП", ha="center", fontsize=7.2, color="#6B21A8", fontweight="bold",
             bbox=dict(boxstyle="round,pad=0.12", facecolor="#FAF5FF", edgecolor="none", alpha=0.88))
    ax1.text(22.75, 0.95, "Сухой тех. трюм,\nЗИП и ОВКВ", ha="center", fontsize=7.5, color="#334155")

    # НПУ 90 кВт в отсеке VI
    ax1.add_patch(patches.Circle((29.8, 0.85), 0.35, facecolor="#38BDF8", edgecolor="#0369A1", lw=1.4))
    ax1.text(29.8, 1.45, "НПУ 90 кВт", ha="center", fontsize=7.0, color="#0369A1", fontweight="bold")

    # Носовая 5-метровая секция (отсек VIII: X=35..40): АКБ, платы, датчики в киле (эскизы №3 и №4!)
    ax1.add_patch(patches.Rectangle((35.25, 2.60), 2.55, 1.10, facecolor="#DDD6FE", edgecolor="#5B21B6", lw=1.5))
    ax1.text(36.52, 3.15, "АКБ LiFePO4\n180 кВт·ч", ha="center", va="center", fontsize=7.0, fontweight="bold", color="#4C1D95")
    ax1.add_patch(patches.Rectangle((35.25, 1.25), 2.05, 1.10, facecolor="#F5D0FE", edgecolor="#86198F", lw=1.4))
    ax1.text(36.27, 1.80, "Платы БЭС\nи САУ СПК", ha="center", va="center", fontsize=6.8, fontweight="bold", color="#701A75")
    ax1.add_patch(patches.Circle((35.9, 0.65), 0.25, facecolor="#F43F5E", edgecolor="#881337", lw=1.2))
    ax1.text(36.9, 0.65, "дат. (сонар)", va="center", fontsize=6.8, fontweight="bold", color="#881337")

    # Килевые датчики по всем корпусам
    for sx in [7.0, 16.8, 27.5]:
        ax1.add_patch(patches.Circle((sx, 0.22), 0.16, facecolor="#F43F5E", edgecolor="#881337"))

    # Грузовой ангар Ro-Ro (35 т груза, без крана!) и кормовая рампа
    for cx in [1.8, 7.6, 13.4, 19.2]:
        ax1.add_patch(patches.Rectangle((cx, 4.08), 4.8, 1.92, facecolor="#FEF08A", edgecolor="#A16207", lw=1.3))
        ax1.text(cx + 2.4, 5.04, "Груз Ro-Ro\n(паллеты/конт.)", ha="center", va="center", fontsize=7.0, color="#713F12")
    ax1.plot([0.0, -2.5], [4.05, 2.55], color="#D97706", lw=2.4, ls="--")
    ax1.text(-1.5, 4.85, "Аппарель\nRo-Ro", ha="center", fontsize=7.2, fontweight="bold", color="#B45309",
             bbox=dict(boxstyle="round,pad=0.15", facecolor="#FFFBEB", edgecolor="#F59E0B"))

    # Модуль экипажа 3 чел. и пост БЭС (X=25.5..34.5) + мачта МАНС
    ax1.add_patch(patches.Rectangle((26.0, 4.15), 7.2, 2.05, facecolor="#DBEAFE", edgecolor="#1E40AF", lw=1.4))
    ax1.text(29.6, 5.18, "Жилой модуль и рубка\nЭкипаж: 3 чел. + Пост БЭС", ha="center", va="center", fontsize=7.6, fontweight="bold", color="#1E3A8A")
    ax1.plot([30.5, 30.5], [6.5, 8.2], color="#1E293B", lw=2.5)
    ax1.add_patch(patches.Rectangle((29.7, 8.2), 1.6, 0.30, facecolor="#38BDF8", edgecolor="#0F172A", lw=1.2))
    ax1.text(30.5, 8.62, "Складная мачта МАНС (РЛС X-диап., 2×LiDAR, EO/IR, ГНСС RTK)", ha="center", fontsize=7.4, fontweight="bold", color="#0F172A")

    # Ватерлинии и ЦТ
    ax1.axhline(1.28, color="#0284C7", lw=1.5, ls="--")
    ax1.text(40.3, 1.28, "КВЛ водоизм. (T=1,28 м / 3,28 м с СПК)", va="center", fontsize=7.5, color="#0369A1", fontweight="bold")
    ax1.axhline(-0.85, color="#2563EB", lw=1.5, ls=":")
    ax1.text(40.3, -0.85, "ВЛ хода на крыльях 35–40 уз (клиренс киля 0,85 м)", va="center", fontsize=7.5, color="#1D4ED8", fontweight="bold")
    ax1.plot(17.41, 3.14, marker="o", markersize=9, color="#DC2626", markeredgecolor="#000000", zorder=6)
    ax1.annotate("ЦТ судна\n(Xg=17,41 м; Zg=3,14 м)", xy=(17.41, 3.14), xytext=(20.2, 2.05),
                 arrowprops=dict(arrowstyle="->", color="#DC2626", lw=1.6), fontsize=7.5, fontweight="bold", color="#B91C1C",
                 bbox=dict(boxstyle="round,pad=0.16", facecolor="#FEF2F2", edgecolor="#F87171"))

    # Нумерация отсеков I..VIII по низу
    for rom, x1, x2, _ in COMPARTMENTS:
        ax1.text((x1 + x2)/2.0, -0.42, f"Отс. {rom}\n({x2-x1:.1f} м)", ha="center", va="center", fontsize=7.2,
                 bbox=dict(boxstyle="round,pad=0.18", facecolor="#F1F5F9", edgecolor="#94A3B8"))

    # Вертикальная размерная цепочка слева
    for z_a, z_b, txt in [(-2.0, 0.0, "СПК\n2,0 м"), (0.0, 2.5, "Трюм\n2,5 м"), (2.5, 4.0, "ПП\n1,5 м"), (4.0, 6.5, "Ангар\n2,5 м")]:
        ax1.annotate("", xy=(-2.9, z_a), xytext=(-2.9, z_b), arrowprops=dict(arrowstyle="<->", color="#0F172A", lw=1.3))
        ax1.text(-3.1, (z_a + z_b)/2.0, txt, ha="right", va="center", fontsize=7.4, fontweight="bold")
    ax1.annotate("", xy=(-4.5, -2.0), xytext=(-4.5, 6.5), arrowprops=dict(arrowstyle="<->", color="#B91C1C", lw=1.8))
    ax1.text(-4.7, 2.25, "Hобщ = 8,50 м\n(корпус 6,50 м)", ha="right", va="center", fontsize=8.0, fontweight="bold", color="#B91C1C", rotation=90)

    ax1.set_xlim(-6.2, 50.5)
    ax1.set_ylim(-3.0, 9.3)
    ax1.set_xlabel("Продольная координата X от транца, м (Длина ПП 35,0 м + Носовая секция 5,0 м = 40,0 м)", fontsize=9.5, fontweight="bold")
    ax1.set_ylabel("Высота Z от ОЛ килей, м", fontsize=9.5, fontweight="bold")
    ax1.grid(True, linestyle=":", alpha=0.45)

    # --- 2. План промежуточной палубы ПП и Трюмов (сверху) ---
    ax2 = fig.add_subplot(gs[1])
    ax2.set_facecolor("#FFFFFF")
    ax2.set_title("ПЛАН ПРОМЕЖУТОЧНОЙ ПАЛУБЫ (ПП, Z = 3,20 м) И ТРЁХ КОРПУСОВ ТРЮМА (24 ВОДОНЕПРОНИЦАЕМЫХ ПОДСЕКЦИИ)", fontsize=11, fontweight="bold")
    for yc_h, bh, nm, col in [(+4.0, 3.0, "Корпус С1б (левый, B=3,0 м)", "#EFF6FF"),
                              (0.0,  5.0, "Центральный корпус С2ц (B=5,0 м)", "#F8FAFC"),
                              (-4.0, 3.0, "Корпус С3б (правый, B=3,0 м)", "#EFF6FF")]:
        L_h = 40.0 if yc_h == 0.0 else 38.0
        ax2.add_patch(patches.Polygon(
            [(0, yc_h - bh/2), (34.5, yc_h - bh/2), (L_h, yc_h), (34.5, yc_h + bh/2), (0, yc_h + bh/2)],
            closed=True, facecolor=col, edgecolor="#0F172A", lw=1.6
        ))
        ax2.text(22.5, yc_h, nm, ha="center", va="center", fontsize=8.0, color="#334155", fontweight="bold")

    for bx in BULKHEADS_X:
        ylim = 5.5 if bx <= 34.5 else 2.5
        ax2.plot([bx, bx], [-ylim, ylim], color="#DC2626", lw=1.7)

    # 3 водомёта и 3 главных двигателя в плане
    for ye in [-4.0, 0.0, +4.0]:
        ax2.add_patch(patches.Rectangle((0.2, ye - 0.55), 3.2, 1.10, facecolor="#38BDF8", edgecolor="#0369A1"))
        ax2.text(1.8, ye, "ВД-710", ha="center", va="center", fontsize=6.8, fontweight="bold")
        ax2.add_patch(patches.Rectangle((5.6, ye - 0.76), 2.85, 1.52, facecolor="#86EFAC", edgecolor="#166534"))
        ax2.text(7.0, ye, "ДД 16M33", ha="center", va="center", fontsize=6.8, fontweight="bold")

    # 2 Топливных резервуара ТР-1 (+4.0) и ТР-2 (-4.0) по 10 т
    for yt, tn in [(+4.0, "ТР-1 (10 т СМТ)"), (-4.0, "ТР-2 (10 т СМТ)")]:
        ax2.add_patch(patches.Rectangle((14.3, yt - 0.90), 5.0, 1.80, facecolor="#FDBA74", edgecolor="#C2410C", lw=1.5))
        ax2.text(16.8, yt, tn, ha="center", va="center", fontsize=7.5, fontweight="bold", color="#7C2D12")

    # ДГ + ГРЩ, НПУ, АКБ и платы в носу
    ax2.add_patch(patches.Rectangle((11.8, -1.5), 1.9, 3.0, facecolor="#FDE047", edgecolor="#854D0E"))
    ax2.text(12.75, 0.0, "2×ДГ\nГРЩ", ha="center", va="center", fontsize=7.0, fontweight="bold")
    ax2.add_patch(patches.Rectangle((35.2, -1.5), 2.6, 3.0, facecolor="#DDD6FE", edgecolor="#5B21B6"))
    ax2.text(36.5, 0.0, "АКБ +\nПлаты БЭС", ha="center", va="center", fontsize=7.0, fontweight="bold", color="#4C1D95")
    ax2.plot([11.5, 35.2], [0.0, 0.0], color="#9333EA", lw=1.8, ls="-.")

    ax2.set_xlim(-4.5, 49.5)
    ax2.set_ylim(-6.5, 6.5)
    ax2.set_ylabel("Ширина Y, м (±5,5 м)", fontsize=9, fontweight="bold")
    ax2.grid(True, linestyle=":", alpha=0.45)

    # --- 3. План верхней грузовой палубы Ro-Ro и жилого отсека 3 чел. ---
    ax3 = fig.add_subplot(gs[2])
    ax3.set_facecolor("#FFFFFF")
    ax3.set_title("ПЛАН ВЕРХНЕЙ ГРУЗОВОЙ ПАЛУБЫ Ro-Ro (35 т ГРУЗА БЕЗ КРАНА) И ВАХТЕННО-ЖИЛОГО МОДУЛЯ ЭКИПАЖА (3 ЧЕЛ.)", fontsize=11, fontweight="bold")
    ax3.add_patch(patches.Polygon(
        [(0, -5.5), (33.0, -5.5), (35.0, -3.5), (35.0, 3.5), (33.0, 5.5), (0, 5.5)],
        closed=True, facecolor="#FFFBEB", edgecolor="#B91C1C", lw=1.8
    ))
    ax3.plot([25.5, 25.5], [-5.5, 5.5], color="#DC2626", lw=2.0)
    ax3.add_patch(patches.Rectangle((-4.2, -2.1), 4.2, 4.2, facecolor="#FED7AA", edgecolor="#C2410C", lw=1.5))
    ax3.text(-2.1, 0.0, "Кормовая\nаппарель\nRo-Ro", ha="center", va="center", fontsize=7.5, fontweight="bold", color="#9A3412")

    for ry in [-2.6, +2.6]:
        for idx_c, cx in enumerate([1.8, 7.6, 13.4, 19.2], start=1):
            ax3.add_patch(patches.Rectangle((cx, ry - 1.25), 4.8, 2.50, facecolor="#FEF08A", edgecolor="#A16207", lw=1.3))
            ax3.text(cx + 2.4, ry, f"Грузовой модуль #{idx_c if ry>0 else idx_c+4}\n(до 4,4 т)", ha="center", va="center", fontsize=7.0, color="#713F12")
    ax3.text(13.0, 0.0, "Центральный проезд погрузчика и роликовые дорожки крепления паллет/контейнеров", ha="center", va="center", fontsize=8.0, color="#92400E", fontweight="bold")

    # Жилой блок на 3 чел. экипажа
    for ky, kn in [(+3.3, "Каюта №1 + Каюта №2\n(виброизолир.)"), (0.0, "Ходовая рубка /\nПост контроля БЭС"), (-3.3, "Каюта №3 + Камбуз\nи санузел")]:
        ax3.add_patch(patches.Rectangle((26.0, ky - 1.35), 6.8, 2.70, facecolor="#DBEAFE", edgecolor="#1E40AF", lw=1.3))
        ax3.text(29.4, ky, kn, ha="center", va="center", fontsize=7.3, fontweight="bold", color="#1E3A8A")

    ax3.set_xlim(-4.5, 49.5)
    ax3.set_ylim(-6.5, 6.5)
    ax3.set_xlabel("Продольная координата X от транца, м", fontsize=9.5, fontweight="bold")
    ax3.set_ylabel("Ширина Y, м (±5,5 м)", fontsize=9, fontweight="bold")
    ax3.grid(True, linestyle=":", alpha=0.45)

    fig.savefig(OUT_DIR / "Sheet1_Internal_Compartments_and_Decks.png", bbox_inches="tight")
    fig.savefig(OUT_DIR / "Sheet1_Internal_Compartments_and_Decks.svg", bbox_inches="tight")
    plt.close(fig)

    # ================= ЛИСТ 2: ПОПЕРЕЧНЫЙ РАЗРЕЗ (ПО ЭСКИЗАМ С ДОСКИ + МЕТАЦЕНТР И ЗАЗОРЫ) =================
    fig2, ax = plt.subplots(figsize=(14, 12), dpi=240, facecolor="#F8FAFC")
    ax.set_facecolor("#FFFFFF")
    ax.set_title(
        "ЛИСТ 2. ПОПЕРЕЧНЫЙ РАЗРЕЗ ПО МИДЕЛЮ (С1б + С2ц + С3б), ПРОМЕЖУТОЧНОЙ ПАЛУБЕ (ПП), СПК И ЦЕНТРАМ ОСТОЙЧИВОСТИ",
        fontsize=11.5, fontweight="bold", color="#0F172A", pad=12,
    )

    # 3 корпуса трюма (С1б, С2ц, С3б)
    for nm, y1, y2, yc, col in [
        ("Секция 1б\n(B = 3,0 м)", -5.5, -2.5, -4.0, "#E2E8F0"),
        ("Центральный трюм С2ц\n(B = 5,0 м)", -2.5, +2.5, 0.0, "#CBD5E1"),
        ("Секция 3б\n(B = 3,0 м)", +2.5, +5.5, +4.0, "#E2E8F0"),
    ]:
        ax.add_patch(patches.Polygon(
            [(y1, 2.5), (y1, 1.6), (yc, 0.0), (y2, 1.6), (y2, 2.5)],
            closed=True, facecolor=col, edgecolor="#0F172A", lw=2.2
        ))
        ax.add_patch(patches.Circle((yc, 0.42), 0.16, facecolor="#F43F5E", edgecolor="#881337", lw=1.3))
        ax.text(yc, 0.66, "дат. (киль)", ha="center", fontsize=7.8, fontweight="bold", color="#881337")
        ax.text(yc, 1.12, nm, ha="center", fontsize=8.5, fontweight="bold", color="#1E293B")

    # ПП (Z=2.5..4.0) и Грузовая палуба (Z=4.0..6.5)
    ax.add_patch(patches.Rectangle((-5.5, 2.5), 11.0, 1.5, facecolor="#F1F5F9", edgecolor="#0F172A", lw=2.2))
    ax.add_patch(patches.FancyBboxPatch((-5.4, 4.0), 10.8, 2.4, boxstyle="round,pad=0.1,rounding_size=0.45",
                                        facecolor="#FEF2F2", edgecolor="#B91C1C", lw=2.2))
    ax.plot([-5.5, 5.5], [3.88, 3.88], color="#64748B", lw=1.2, ls="--")
    ax.text(0.0, 3.92, "Нижняя кромка бимсов грузовой палубы Z = 3,88 м", ha="center", fontsize=7.5, color="#475569")

    # 2 Топливных резервуара ТР-1 и ТР-2 (Ø1.80 м, Z=1.80..3.60 м -> зазор 28 см >= 10 см!)
    for yc, tlbl in [(-4.0, "ТР-1\n10,0 т СМТ\n(Ø1,80 м)"), (+4.0, "ТР-2\n10,0 т СМТ\n(Ø1,80 м)")]:
        ax.add_patch(patches.Circle((yc, 2.70), 0.90, facecolor="#FDBA74", edgecolor="#C2410C", lw=2.0))
        ax.text(yc, 2.70, tlbl, ha="center", va="center", fontsize=8.5, fontweight="bold", color="#7C2D12")
        ax.annotate("", xy=(yc, 3.60), xytext=(yc, 3.88), arrowprops=dict(arrowstyle="<->", color="#C2410C", lw=1.6))
        ax.text(yc, 3.72, "Зазор 28 см\n(норма ≥10 см)", ha="center", va="bottom", fontsize=7.5, fontweight="bold", color="#9A3412",
                bbox=dict(boxstyle="round,pad=0.12", facecolor="#FFF7ED", edgecolor="#FB923C"))

    # Центральный ДД Baudouin 16M33.3 + АКБ/коммутация ПП
    ax.add_patch(patches.Rectangle((-0.76, 1.45), 1.52, 1.92, facecolor="#86EFAC", edgecolor="#166534", lw=1.8))
    ax.text(0.0, 2.35, "Главный дизель\nBaudouin 16M33.3\n(H = 1,92 м)", ha="center", va="center", fontsize=8.2, fontweight="bold", color="#14532D")
    ax.annotate("", xy=(0.0, 3.37), xytext=(0.0, 3.88), arrowprops=dict(arrowstyle="<->", color="#166534", lw=1.6))
    ax.text(0.0, 3.63, "Зазор ДД: 51 см ≥ 10 см", ha="center", va="center", fontsize=7.4, fontweight="bold", color="#14532D",
            bbox=dict(boxstyle="round,pad=0.12", facecolor="#F0FDF4", edgecolor="#4ADE80"))

    # Кабельные лотки ПП
    for y_cab in [-2.15, +2.15]:
        ax.add_patch(patches.Rectangle((y_cab - 0.35, 3.50), 0.70, 0.30, facecolor="#DDD6FE", edgecolor="#5B21B6"))
        ax.text(y_cab, 3.12, "Проводка и\nкоммутация ПП", ha="center", fontsize=7.0, color="#5B21B6", fontweight="bold")

    # Грузовые модули на верхней палубе Ro-Ro
    for yc_c in [-2.6, +2.6]:
        ax.add_patch(patches.Rectangle((yc_c - 1.25, 4.08), 2.50, 1.95, facecolor="#FEF08A", edgecolor="#A16207", lw=1.5))
        ax.text(yc_c, 5.05, "Грузовой контейнер /\nпаллета Ro-Ro", ha="center", va="center", fontsize=8.2, fontweight="bold", color="#713F12")
    ax.text(0.0, 6.18, "Защищённая грузовая палуба (H = 2,50 м; полезная нагрузка 35,0 т; кран исключён)", ha="center", fontsize=8.8, fontweight="bold", color="#991B1B")

    # Подводное крыло и 3 стойки (размах 10.0 м < 11.0 м, вылет до Z=-2.00 м)
    for ys in [-4.0, 0.0, +4.0]:
        ax.add_patch(patches.Rectangle((ys - 0.14, -1.90), 0.28, 2.05, facecolor="#93C5FD", edgecolor="#1D4ED8", lw=1.6))
    ax.add_patch(patches.Rectangle((-5.0, -2.00), 10.0, 0.11, facecolor="#1D4ED8", edgecolor="#1E3A8A", lw=1.6))
    ax.text(0.0, -2.28, "Подводное крыло NACA 16-309 (размах 10,0 м — строго внутри габарита 11,0 м для прохода шлюзов ВДСК 18 м!)",
            ha="center", fontsize=8.5, fontweight="bold", color="#1E3A8A")

    # Указание направлений уборки крыльев в межкорпусные туннели на мелководье/в шторм
    for ytun in [-2.0, +2.0]:
        ax.annotate("Ниша уборки\nСПК (мелководье\nи шторм)", xy=(ytun, 1.1), xytext=(ytun, -0.55),
                    arrowprops=dict(arrowstyle="->", color="#2563EB", lw=1.5, ls="--"),
                    ha="center", fontsize=7.3, color="#1D4ED8", fontweight="bold")

    # Точки остойчивости: ЦВ, ЦТ, направление к поперечному метацентру M_T (KM_T = 15.47 м, h0 = 12.31 м)
    ax.axhline(1.28, color="#0284C7", lw=1.5, ls="--")
    ax.text(5.65, 1.28, "КВЛ\nT=1,28 м", va="center", fontsize=8.0, color="#0369A1", fontweight="bold")
    ax.axhline(-0.85, color="#2563EB", lw=1.5, ls=":")
    ax.text(5.65, -0.85, "ВЛ СПК\n(-0,85 м)", va="center", fontsize=8.0, color="#1D4ED8", fontweight="bold")

    ax.plot(0.0, 0.84, "s", markersize=8, color="#0284C7")
    ax.text(0.25, 0.84, "ЦВ (Zc = 0,84 м)", va="center", fontsize=8.2, fontweight="bold", color="#0369A1")
    ax.plot(0.0, 3.14, "o", markersize=10, color="#DC2626", markeredgecolor="#000")
    ax.text(0.25, 3.14, "ЦТ (Zg = 3,14 м)", va="center", fontsize=8.5, fontweight="bold", color="#B91C1C")
    ax.annotate("К поперечному метацентру M_T:\nKM_T = 15,47 м от ОЛ килей\nМетацентрическая высота h₀ = GM_T = 12,31 м!",
                xy=(0.0, 8.2), xytext=(0.0, 7.05),
                arrowprops=dict(arrowstyle="->", color="#DC2626", lw=2.0),
                ha="center", fontsize=8.8, fontweight="bold", color="#991B1B",
                bbox=dict(boxstyle="round,pad=0.25", facecolor="#FEF2F2", edgecolor="#DC2626"))

    # Размерные цепочки по ширине (3 + 5 + 3 = 11 м) и высоте (2 + 2.5 + 1.5 + 2.5 = 8.5 м)
    for ya, yb, lbl in [(-5.5, -2.5, "3,00 м"), (-2.5, 2.5, "5,00 м"), (2.5, 5.5, "3,00 м")]:
        ax.annotate("", xy=(ya, 6.72), xytext=(yb, 6.72), arrowprops=dict(arrowstyle="<->", color="#0F172A", lw=1.4))
        ax.text((ya + yb)/2.0, 6.78, lbl, ha="center", fontsize=8.5, fontweight="bold")
    ax.annotate("", xy=(-5.5, -2.65), xytext=(5.5, -2.65), arrowprops=dict(arrowstyle="<->", color="#0F172A", lw=1.8))
    ax.text(0.0, -2.92, "Ширина габаритная BOA = 11,00 м (зазор в шлюзе ВДСК 18,0 м — по 3,50 м с каждого борта)", ha="center", fontsize=9.0, fontweight="bold")

    for za, zb, ztxt in [(-2.0, 0.0, "СПК: 2,00 м"), (0.0, 2.5, "Трюм: 2,50 м"), (2.5, 4.0, "ПП: 1,50 м"), (4.0, 6.5, "Грузовая: 2,50 м")]:
        ax.annotate("", xy=(-6.05, za), xytext=(-6.05, zb), arrowprops=dict(arrowstyle="<->", color="#0F172A", lw=1.4))
        ax.text(-6.20, (za + zb)/2.0, ztxt, ha="right", va="center", fontsize=8.3, fontweight="bold")
    ax.annotate("", xy=(-7.45, 0.0), xytext=(-7.45, 6.5), arrowprops=dict(arrowstyle="<->", color="#334155", lw=1.6))
    ax.text(-7.60, 3.25, "Без СПК: 6,50 м*", ha="right", va="center", fontsize=8.5, fontweight="bold", rotation=90)
    ax.annotate("", xy=(-8.25, -2.0), xytext=(-8.25, 6.5), arrowprops=dict(arrowstyle="<->", color="#B91C1C", lw=2.0))
    ax.text(-8.40, 2.25, "Габарит с СПК: 8,50 м (8,4–8,6 м)", ha="right", va="center", fontsize=9.0, fontweight="bold", color="#B91C1C", rotation=90)

    ax.set_xlim(-9.1, 7.2)
    ax.set_ylim(-3.3, 8.6)
    ax.set_aspect("equal")
    ax.set_xlabel("Поперечная координата Y от диаметральной плоскости (ДП), м", fontsize=9.5, fontweight="bold")
    ax.set_ylabel("Высота Z от основной линии килей, м", fontsize=9.5, fontweight="bold")
    ax.grid(True, linestyle=":", alpha=0.45)

    fig2.savefig(OUT_DIR / "Sheet2_Transverse_Section_and_Metacenter.png", bbox_inches="tight")
    fig2.savefig(OUT_DIR / "Sheet2_Transverse_Section_and_Metacenter.svg", bbox_inches="tight")
    plt.close(fig2)
    print("DRAWINGS_2D_OK")


if __name__ == "__main__":
    generate_all_dxf()
    generate_engineering_png_sheets()
