# -*- coding: utf-8 -*-
"""
Генератор параметрических твердотельных 3D-моделей (OpenCASCADE / Build123d)
скоростного беспилотного грузового тримарана на подводных крыльях
пр. ЮЦСС-40СПК «Тритан-Карго» (40,0 х 11,0 х 8,50 м).

Создаёт:
1. Полную цветную 3D-сборку в формате STEP AP214 (адаптирована под КОМПАС-3D, единицы: мм)
2. 3D-сборку с демонстрационным вырезом корпуса (Cutaway STEP) для обзора внутренних отсеков в КОМПАС-3D
3. 18 отдельных 3D-моделей ВСЕХ комплектующих деталей в формате STEP AP214 (и STL)
4. Проверку валидности B-Rep геометрии каждого тела через OpenCASCADE BRepCheck_Analyzer
5. Многоракурсные 3D-рендеры и 3D-разрез для визуальной верификации.
"""

import json
import math
from pathlib import Path
import numpy as np

import build123d as bd
from nanocct.BRepCheck import BRepCheck_Analyzer

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

PROJECT_ROOT = Path(__file__).resolve().parent.parent
STEP_DIR = PROJECT_ROOT / "models_3d_step"
COMP_DIR = STEP_DIR / "components"
STL_DIR = PROJECT_ROOT / "models_3d_stl"
RENDER_DIR = PROJECT_ROOT / "renders_3d"

for d in (STEP_DIR, COMP_DIR, STL_DIR, RENDER_DIR):
    d.mkdir(parents=True, exist_ok=True)


def check_brep_valid(shape) -> bool:
    analyzer = BRepCheck_Analyzer(shape.wrapped)
    return bool(analyzer.IsValid())


def make_pentagon_face_yz(x_mm: float, y_center_mm: float, half_w_mm: float,
                          z_keel_mm: float, z_chine_mm: float, z_deck_mm: float) -> bd.Face:
    """Строит замкнутое пятиугольное поперечное V-сечение корпуса в плоскости X = x_mm."""
    pts = [
        (x_mm, y_center_mm - half_w_mm, z_deck_mm),
        (x_mm, y_center_mm - half_w_mm, z_chine_mm),
        (x_mm, y_center_mm,             z_keel_mm),
        (x_mm, y_center_mm + half_w_mm, z_chine_mm),
        (x_mm, y_center_mm + half_w_mm, z_deck_mm),
    ]
    wire = bd.Wire.make_polygon([bd.Vector(*p) for p in pts], close=True)
    return bd.Face(wire)


def build_central_hull_s2c() -> bd.Part:
    """01. Центральный волнопронзающий корпус С2ц (L=40 000 мм, B=5 000 мм, H=2 500 мм, толщина стенок в модели 120 мм для чёткого чтения оболочки в КОМПАС-3D)."""
    stations_outer = [
        # (x_mm, half_w, z_keel, z_chine, z_deck)
        (0.0,     2450.0,   50.0, 1550.0, 2500.0),
        (8000.0,  2500.0,    0.0, 1600.0, 2500.0),
        (24000.0, 2500.0,    0.0, 1600.0, 2500.0),
        (34000.0, 2350.0,    0.0, 1650.0, 2500.0),
        (37500.0, 1250.0,  550.0, 1900.0, 2500.0),
        (40000.0,  180.0, 1650.0, 2200.0, 2500.0),
    ]
    faces_out = [make_pentagon_face_yz(x, 0.0, hw, zk, zc, zd) for x, hw, zk, zc, zd in stations_outer]
    outer_solid = bd.loft(faces_out, ruled=True)

    t = 140.0  # конструктивная толщина борта+набора для полости трюма
    stations_inner = [
        (300.0,   2450.0 - t,  350.0, 1620.0, 2550.0),
        (8000.0,  2500.0 - t,  320.0, 1650.0, 2550.0),
        (24000.0, 2500.0 - t,  320.0, 1650.0, 2550.0),
        (34000.0, 2350.0 - t,  320.0, 1700.0, 2550.0),
        (37200.0, 1100.0,      750.0, 1950.0, 2550.0),
        (39200.0,  140.0,     1750.0, 2250.0, 2550.0),
    ]
    faces_in = [make_pentagon_face_yz(x, 0.0, hw, zk, zc, zd) for x, hw, zk, zc, zd in stations_inner]
    inner_cavity = bd.loft(faces_in, ruled=True)

    # Туннель носового подруливающего устройства НПУ (X=29 800 мм, Z=850 мм, Ø680 мм)
    bt_tunnel = bd.Pos(29800.0, 0.0, 850.0) * bd.Rot(90, 0, 0) * bd.Cylinder(radius=340.0, height=5200.0)
    # Кормовая ниша водомёта
    wj_recess = bd.Pos(1600.0, 0.0, 950.0) * bd.Box(3200.0, 1300.0, 1200.0)

    hull = outer_solid - inner_cavity - bt_tunnel - wj_recess
    hull.label = "01_Central_Hull_S2c"
    hull.color = bd.Color(0.84, 0.14, 0.16)  # Фирменный красный цвет «Тритан Шельф»
    return hull


def build_side_hull(y_center_mm: float, label: str) -> bd.Part:
    """02 / 03. Боковой волнопронзающий корпус-аутригер С1б (+4000 мм) / С3б (-4000 мм), L=38 000 мм, B=3 000 мм, H=2 500 мм."""
    stations_outer = [
        (0.0,     1460.0,   60.0, 1550.0, 2500.0),
        (7000.0,  1500.0,    0.0, 1600.0, 2500.0),
        (24000.0, 1500.0,    0.0, 1600.0, 2500.0),
        (33000.0, 1380.0,    0.0, 1650.0, 2500.0),
        (36200.0,  720.0,  600.0, 1900.0, 2500.0),
        (38200.0,  130.0, 1650.0, 2200.0, 2500.0),
    ]
    faces_out = [make_pentagon_face_yz(x, y_center_mm, hw, zk, zc, zd) for x, hw, zk, zc, zd in stations_outer]
    outer_solid = bd.loft(faces_out, ruled=True)

    t = 125.0
    stations_inner = [
        (300.0,   1460.0 - t,  340.0, 1620.0, 2550.0),
        (7000.0,  1500.0 - t,  300.0, 1650.0, 2550.0),
        (24000.0, 1500.0 - t,  300.0, 1650.0, 2550.0),
        (33000.0, 1380.0 - t,  300.0, 1700.0, 2550.0),
        (35900.0,  580.0,      800.0, 1950.0, 2550.0),
        (37500.0,  110.0,     1750.0, 2250.0, 2550.0),
    ]
    faces_in = [make_pentagon_face_yz(x, y_center_mm, hw, zk, zc, zd) for x, hw, zk, zc, zd in stations_inner]
    inner_cavity = bd.loft(faces_in, ruled=True)

    wj_recess = bd.Pos(1600.0, y_center_mm, 950.0) * bd.Box(3200.0, 1150.0, 1150.0)
    hull = outer_solid - inner_cavity - wj_recess
    hull.label = label
    hull.color = bd.Color(0.84, 0.14, 0.16)
    return hull


def build_intermediate_deck_pp() -> bd.Part:
    """04. Промежуточная палуба ПП (L=35 000 мм + носовой переход до 39 500 мм, B=11 000 мм, Z=2 500..4 000 мм)."""
    pts_plan_out = [
        (0.0, -5500.0), (34500.0, -5500.0), (38200.0, -3900.0),
        (39800.0, 0.0), (38200.0, +3900.0), (34500.0, +5500.0), (0.0, +5500.0)
    ]
    wire_out = bd.Wire.make_polygon([bd.Vector(x, y, 2500.0) for x, y in pts_plan_out], close=True)
    box_out = bd.extrude(bd.Face(wire_out), amount=1500.0)

    pts_plan_in = [
        (220.0, -5320.0), (34300.0, -5320.0), (37800.0, -3700.0),
        (39200.0, 0.0), (37800.0, +3700.0), (34300.0, +5320.0), (220.0, +5320.0)
    ]
    wire_in = bd.Wire.make_polygon([bd.Vector(x, y, 2620.0) for x, y in pts_plan_in], close=True)
    cavity_in = bd.extrude(bd.Face(wire_in), amount=1260.0)  # потолок ПП на Z = 3880 мм!

    # Проёмы в палубе Z=2500 мм для прохода вверх 3 главных дизелей, 2 топливных баков по 10 т и носового отсека БЭС:
    cutouts = (
        bd.Pos(7000.0, 0.0, 2560.0) * bd.Box(3400.0, 1900.0, 260.0)
        + bd.Pos(7000.0, 4000.0, 2560.0) * bd.Box(3400.0, 1800.0, 260.0)
        + bd.Pos(7000.0, -4000.0, 2560.0) * bd.Box(3400.0, 1800.0, 260.0)
        + bd.Pos(16800.0, 4000.0, 2560.0) * bd.Box(5400.0, 2000.0, 260.0)
        + bd.Pos(16800.0, -4000.0, 2560.0) * bd.Box(5400.0, 2000.0, 260.0)
        + bd.Pos(36500.0, 0.0, 2560.0) * bd.Box(3000.0, 3400.0, 260.0)
    )

    pp = box_out - cavity_in - cutouts
    pp.label = "04_Intermediate_Deck_PP"
    pp.color = bd.Color(0.93, 0.94, 0.96)  # Белый корпус ПП по ливрее «Тритан Шельф»
    return pp


def build_watertight_bulkheads() -> bd.Compound:
    """05. Комплект из 7 поперечных водонепроницаемых переборок трюмов и ПП."""
    bhs_x = [4000.0, 11500.0, 14000.0, 19500.0, 26000.0, 31000.0, 35000.0]
    solids = []
    for idx, bx in enumerate(bhs_x, start=1):
        # Переборка в ПП
        w_pp = 10700.0 if bx <= 34500.0 else 8600.0
        plate_pp = bd.Pos(bx, 0.0, 3250.0) * bd.Box(80.0, w_pp, 1280.0)
        # Лазы водонепроницаемых дверей в центральном коридоре ПП
        door = bd.Pos(bx, 0.0, 3150.0) * bd.Box(160.0, 800.0, 1050.0)
        bh_part = plate_pp - door

        # Переборки в центральном трюме С2ц и боковых трюмах С1б/С3б
        f_c = make_pentagon_face_yz(bx - 40.0, 0.0, 2320.0 if bx < 34500 else 1900.0, 330.0, 1650.0, 2520.0)
        bh_c = bd.extrude(f_c, amount=80.0, dir=(1, 0, 0))
        bh_part = bh_part + bh_c

        if bx <= 34500.0:
            for yc in (-4000.0, +4000.0):
                f_s = make_pentagon_face_yz(bx - 40.0, yc, 1340.0, 320.0, 1650.0, 2520.0)
                bh_s = bd.extrude(f_s, amount=80.0, dir=(1, 0, 0))
                bh_part = bh_part + bh_s

        solids.append(bh_part)

    comp = bd.Compound(label="05_Watertight_Bulkheads_Set", children=solids)
    comp.color = bd.Color(0.72, 0.76, 0.80)
    return comp


def build_cargo_superstructure_and_bridge() -> bd.Part:
    """06. Защищённый грузовой ангар Ro-Ro и носовая ходовая рубка на 3 чел. (Z=4 000..6 500 мм, L=35 000 мм, B=11 000 мм)."""
    # Аэродинамический силуэт по референсу ОСК ЮЦСС «Тритан Шельф»
    pts_base = [
        (0.0, -5450.0), (31500.0, -5450.0), (34600.0, -3200.0),
        (35600.0, 0.0), (34600.0, +3200.0), (31500.0, +5450.0), (0.0, +5450.0)
    ]
    pts_roof = [
        (600.0, -4950.0), (29500.0, -4950.0), (32600.0, -2600.0),
        (33600.0, 0.0), (32600.0, +2600.0), (29500.0, +4950.0), (600.0, +4950.0)
    ]
    f_base = bd.Face(bd.Wire.make_polygon([bd.Vector(x, y, 4000.0) for x, y in pts_base], close=True))
    f_roof = bd.Face(bd.Wire.make_polygon([bd.Vector(x, y, 6500.0) for x, y in pts_roof], close=True))
    outer = bd.loft([f_base, f_roof], ruled=True)

    # Внутренний объём грузового ангара (X=0..25 400 мм) и рубки экипажа (X=25 600..33 200 мм)
    cargo_void = bd.Pos(12700.0, 0.0, 5180.0) * bd.Box(25400.0, 9900.0, 2180.0)
    stern_portal = bd.Pos(0.0, 0.0, 5120.0) * bd.Box(900.0, 4400.0, 2060.0)
    cabin_void = bd.Pos(29200.0, 0.0, 5180.0) * bd.Box(7000.0, 8200.0, 2100.0)

    # Боковые обзорные и вентиляционные окна в стиле «Тритан Шельф»
    win_cuts = bd.Pos(14500.0, 0.0, 5450.0) * bd.Box(19000.0, 11400.0, 620.0)
    # Оставляем межоконные стойки
    pillars = [bd.Pos(px, 0.0, 5450.0) * bd.Box(650.0, 11300.0, 700.0) for px in (8000.0, 12500.0, 17000.0, 21500.0)]
    # Носовое панорамное остекление рубки
    bridge_visor = bd.Pos(33800.0, 0.0, 5650.0) * bd.Box(3200.0, 6200.0, 580.0)

    sup = outer - cargo_void - stern_portal - cabin_void - win_cuts - bridge_visor
    for pil in pillars:
        sup = sup + (pil & outer)
    # Восстановим внутреннюю пустоту после пиллерсов
    sup = sup - cargo_void - stern_portal

    sup.label = "06_Cargo_Superstructure_and_Bridge"
    sup.color = bd.Color(0.88, 0.16, 0.18)
    return sup


def build_stern_roro_ramp() -> bd.Part:
    """07. Двухсекционная складная кормовая гидравлическая аппарель Ro-Ro (в разложенном виде 4 400 х 4 200 мм;
    в походном сложенном положении полностью вписана в кормовой портал X=0..420 мм, Z=4 020..6 380 мм!)."""
    sec1 = bd.Pos(120.0, 0.0, 5200.0) * bd.Box(160.0, 4200.0, 2320.0)
    sec2 = bd.Pos(310.0, 0.0, 5150.0) * bd.Box(140.0, 4100.0, 2180.0)
    ribs = [bd.Pos(40.0, ry, 5200.0) * bd.Box(80.0, 120.0, 2280.0) for ry in (-1750.0, -875.0, 0.0, 875.0, 1750.0)]
    hinges = (
        bd.Pos(140.0, -1600.0, 4080.0) * bd.Box(280.0, 240.0, 160.0)
        + bd.Pos(140.0, +1600.0, 4080.0) * bd.Box(280.0, 240.0, 160.0)
    )
    ramp = sec1 + sec2 + hinges
    for r in ribs:
        ramp = ramp + r
    ramp.label = "07_Stern_Hydraulic_RoRo_Ramp"
    ramp.color = bd.Color(0.32, 0.36, 0.42)
    return ramp


def make_hydrofoil_wing_and_struts(x_pos_mm: float, span_mm: float, chord_mm: float, label: str) -> bd.Part:
    """08 / 09. Крыльевой комплекс NACA 16-309 (вылет до Z = -2 000 мм => общая высота судна 6 500 + 2 000 = 8 500 мм!)."""
    thickness_mm = 0.09 * chord_mm  # 9% относительная толщина профиля
    z_bottom = -2000.0
    z_mid = z_bottom + 0.48 * thickness_mm
    z_top = z_bottom + thickness_mm

    # Обтекаемый гидродинамический профиль крыла в плоскости XZ, выдавленный вдоль размаха Y (-span/2 .. +span/2)
    x_le = x_pos_mm + 0.50 * chord_mm   # передняя кромка (в нос +X)
    x_max = x_pos_mm + 0.05 * chord_mm  # максимум толщины NACA 16-серии (~50% хорды)
    x_te = x_pos_mm - 0.50 * chord_mm   # задняя кромка с закрылком

    foil_pts = [
        (x_le,                  z_mid),
        (x_pos_mm + 0.36*chord_mm, z_top - 0.12*thickness_mm),
        (x_max,                 z_top),
        (x_pos_mm - 0.25*chord_mm, z_top - 0.18*thickness_mm),
        (x_te,                  z_mid - 6.0),
        (x_te,                  z_mid - 16.0),
        (x_pos_mm - 0.20*chord_mm, z_bottom + 0.10*thickness_mm),
        (x_max,                 z_bottom),
        (x_pos_mm + 0.34*chord_mm, z_bottom + 0.12*thickness_mm),
    ]
    wire_xz = bd.Wire.make_polygon([bd.Vector(px, -span_mm / 2.0, pz) for px, pz in foil_pts], close=True)
    wing = bd.extrude(bd.Face(wire_xz), amount=span_mm, dir=(0, 1, 0))

    # 3 силовые обтекаемые стойки (в килях С3б Y=-4000, С2ц Y=0, С1б Y=+4000) + шарнирные кронштейны гидроуборки
    strut_chord = 640.0
    strut_half_t = 48.0
    for ys in (-4000.0, 0.0, +4000.0):
        st_pts = [
            (x_pos_mm + 0.5*strut_chord, ys,              z_top - 15.0),
            (x_pos_mm + 0.1*strut_chord, ys + strut_half_t, z_top - 15.0),
            (x_pos_mm - 0.5*strut_chord, ys,              z_top - 15.0),
            (x_pos_mm + 0.1*strut_chord, ys - strut_half_t, z_top - 15.0),
        ]
        st_wire = bd.Wire.make_polygon([bd.Vector(*p) for p in st_pts], close=True)
        strut = bd.extrude(bd.Face(st_wire), amount=(420.0 - (z_top - 15.0)), dir=(0, 0, 1))
        # Верхний поворотный узел гидроподъёма крыла
        hinge = bd.Pos(x_pos_mm, ys, 360.0) * bd.Box(760.0, 320.0, 280.0)
        wing = wing + strut + hinge

    # Концевые гидродинамические шайбы-стабилизаторы на концах крыла (внутри габарита 11 м!)
    for y_end in (-span_mm / 2.0 + 30.0, +span_mm / 2.0 - 30.0):
        endplate = bd.Pos(x_pos_mm, y_end, z_bottom + 140.0) * bd.Box(chord_mm * 0.85, 55.0, 280.0)
        wing = wing + endplate

    wing.label = label
    wing.color = bd.Color(0.20, 0.45, 0.78)  # Сталь СПК 09Х17Н7Ю / 12Х18Н10Т
    return wing


def build_fuel_tank_10t_local() -> bd.Part:
    """10. Топливный резервуар 10 тонн СМТ в локальных координатах (Ø1 800 х 5 000 мм, объём 12.5 м3)."""
    cyl = bd.Rot(0, 90, 0) * bd.Cylinder(radius=900.0, height=4600.0)
    # Эллиптические/сферические днища по торцам (общая длина ровно 5 000 мм)
    cap_f = bd.Pos(+2300.0, 0.0, 0.0) * bd.Rot(0, 90, 0) * bd.Cone(bottom_radius=900.0, top_radius=520.0, height=200.0)
    cap_a = bd.Pos(-2300.0, 0.0, 0.0) * bd.Rot(0, -90, 0) * bd.Cone(bottom_radius=900.0, top_radius=520.0, height=200.0)
    # Смотровая горловина-люк и дыхательный патрубок сверху (в пределах воздушного зазора 280 мм!)
    manhole = bd.Pos(0.0, 0.0, 920.0) * bd.Cylinder(radius=260.0, height=110.0)
    nozzle1 = bd.Pos(1400.0, 0.0, 920.0) * bd.Cylinder(radius=75.0, height=130.0)
    nozzle2 = bd.Pos(-1400.0, 0.0, 920.0) * bd.Cylinder(radius=75.0, height=130.0)
    # Опорные сёдла-ложементы
    saddles = (
        bd.Pos(-1500.0, 0.0, -780.0) * bd.Box(260.0, 1500.0, 320.0)
        + bd.Pos(+1500.0, 0.0, -780.0) * bd.Box(260.0, 1500.0, 320.0)
    )
    tank = cyl + cap_f + cap_a + manhole + nozzle1 + nozzle2 + saddles
    tank.label = "10_Fuel_Tank_10t_SMT"
    tank.color = bd.Color(0.92, 0.56, 0.14)
    return tank


def build_diesel_engine_16m33_local() -> bd.Part:
    """11. Главный судовой дизель V16 Weichai-Baudouin 16M33.3 (1765 кВт, габарит 2760 х 1520 х 1920 мм) с редуктором."""
    # Картер и нижняя рама (Z_local = 0 .. 1920 мм)
    sump = bd.Pos(0.0, 0.0, 380.0) * bd.Box(2150.0, 1120.0, 760.0)
    rails = (
        bd.Pos(0.0, +640.0, 180.0) * bd.Box(2400.0, 160.0, 140.0)
        + bd.Pos(0.0, -640.0, 180.0) * bd.Box(2400.0, 160.0, 140.0)
    )
    # V-образные блоки 16 цилиндров (развал 50 град)
    bank_l = bd.Pos(80.0, +340.0, 1120.0) * bd.Rot(-25, 0, 0) * bd.Box(2050.0, 460.0, 780.0)
    bank_r = bd.Pos(80.0, -340.0, 1120.0) * bd.Rot(+25, 0, 0) * bd.Box(2050.0, 460.0, 780.0)
    # Интеркулер и сдвоенные морские турбокомпрессоры сверху (общая высота строго <= 1920 мм!)
    intercooler = bd.Pos(950.0, 0.0, 1560.0) * bd.Box(620.0, 920.0, 460.0)
    turbo_l = bd.Pos(-780.0, +380.0, 1700.0) * bd.Rot(0, 90, 0) * bd.Cylinder(radius=190.0, height=520.0)
    turbo_r = bd.Pos(-780.0, -380.0, 1700.0) * bd.Rot(0, 90, 0) * bd.Cylinder(radius=190.0, height=520.0)
    # Картер маховика и судовой реверс-редуктор на кормовом фланце (-X)
    flywheel = bd.Pos(-1160.0, 0.0, 680.0) * bd.Rot(0, 90, 0) * bd.Cylinder(radius=480.0, height=220.0)
    gearbox = bd.Pos(-1520.0, 0.0, 520.0) * bd.Box(580.0, 860.0, 880.0)

    eng = sump + rails + bank_l + bank_r + intercooler + turbo_l + turbo_r + flywheel + gearbox
    eng.label = "11_Main_Diesel_Baudouin_16M33"
    eng.color = bd.Color(0.18, 0.58, 0.34)
    return eng


def build_waterjet_vd710_local() -> bd.Part:
    """12. Управляемый реверсивно-рулевой водомётный движитель ВД-710 (НПО «Винт» / ЦС «Звёздочка»)."""
    # Наклонный водозаборный водовод + насосная камера + поворотное сопло + реверсивный ковш
    duct = bd.Pos(1350.0, 0.0, 480.0) * bd.Rot(0, 22, 0) * bd.Box(2400.0, 860.0, 680.0)
    stator = bd.Pos(150.0, 0.0, 920.0) * bd.Rot(0, 90, 0) * bd.Cylinder(radius=440.0, height=780.0)
    nozzle = bd.Pos(-450.0, 0.0, 920.0) * bd.Rot(0, -90, 0) * bd.Cone(bottom_radius=410.0, top_radius=290.0, height=520.0)
    bucket = bd.Pos(-820.0, 0.0, 1180.0) * bd.Box(420.0, 760.0, 340.0)
    shaft = bd.Pos(1800.0, 0.0, 980.0) * bd.Rot(0, 84, 0) * bd.Cylinder(radius=85.0, height=2600.0)

    wj = duct + stator + nozzle + bucket + shaft
    wj.label = "12_Waterjet_Propulsor_VD710"
    wj.color = bd.Color(0.16, 0.52, 0.76)
    return wj


def build_dg_and_msb_local() -> bd.Part:
    """13. Судовой дизель-генератор 75 кВт (2 шт.) и Главный распределительный щит ГРЩ в ПП."""
    dg1 = bd.Pos(0.0, +1050.0, 480.0) * bd.Box(1650.0, 780.0, 960.0)
    dg2 = bd.Pos(0.0, -1050.0, 480.0) * bd.Box(1650.0, 780.0, 960.0)
    msb = bd.Pos(0.0, 0.0, 580.0) * bd.Box(1400.0, 900.0, 1160.0)
    unit = dg1 + dg2 + msb
    unit.label = "13_Diesel_Generators_75kW_and_MSB"
    unit.color = bd.Color(0.86, 0.72, 0.16)
    return unit


def build_battery_and_automation_local() -> bd.Part:
    """14. Носовой энергоблок АКБ LiFePO4 (180 кВт·ч) и стойки плат автоматики БЭС/САУ СПК (эскизы №3 и №4)."""
    batt_l = bd.Pos(0.0, +780.0, 1950.0) * bd.Box(2350.0, 960.0, 1020.0)
    batt_r = bd.Pos(0.0, -780.0, 1950.0) * bd.Box(2350.0, 960.0, 1020.0)
    plc_rack = bd.Pos(-150.0, 0.0, 620.0) * bd.Box(1850.0, 1300.0, 1050.0)
    frame = bd.Pos(0.0, 0.0, 1350.0) * bd.Box(2450.0, 2700.0, 180.0)
    mod = batt_l + batt_r + plc_rack + frame
    mod.label = "14_Bow_Battery_LiFePO4_and_Automation_Racks"
    mod.color = bd.Color(0.54, 0.30, 0.82)
    return mod


def build_autonomous_mast_local() -> bd.Part:
    """15. Складная сенсорная мачта комплекса беспилотного судовождения МАНС (устанавливается на крыше рубки; складывается до Z=6500 мм)."""
    pylon = bd.Pos(0.0, 0.0, 800.0) * bd.Cone(bottom_radius=240.0, top_radius=130.0, height=1600.0)
    crossbar = bd.Pos(0.0, 0.0, 1450.0) * bd.Box(320.0, 2200.0, 120.0)
    radar_scanner = bd.Pos(120.0, 0.0, 1720.0) * bd.Box(320.0, 1650.0, 180.0)
    lidar_port = bd.Pos(120.0, +980.0, 1580.0) * bd.Cylinder(radius=110.0, height=180.0)
    lidar_stbd = bd.Pos(120.0, -980.0, 1580.0) * bd.Cylinder(radius=110.0, height=180.0)
    eoir_turret = bd.Pos(360.0, 0.0, 1320.0) * bd.Sphere(radius=170.0)
    gnss_port = bd.Pos(-120.0, +750.0, 1580.0) * bd.Sphere(radius=105.0)
    gnss_stbd = bd.Pos(-120.0, -750.0, 1580.0) * bd.Sphere(radius=105.0)
    mast = pylon + crossbar + radar_scanner + lidar_port + lidar_stbd + eoir_turret + gnss_port + gnss_stbd
    mast.label = "15_Autonomous_Navigation_Mast_MANS"
    mast.color = bd.Color(0.22, 0.26, 0.32)
    return mast


def build_keel_sensor_pod_local() -> bd.Part:
    """16. Килевой гидролокационный обтекатель датчиков («дат» на эскизе №4: сонар, эхолот, лаг)."""
    body = bd.Rot(0, 90, 0) * bd.Cylinder(radius=150.0, height=750.0)
    nose = bd.Pos(+375.0, 0.0, 0.0) * bd.Sphere(radius=150.0)
    tail = bd.Pos(-375.0, 0.0, 0.0) * bd.Sphere(radius=150.0)
    pod = body + nose + tail
    pod.label = "16_Keel_Sonar_and_Wave_Sensor_Pod"
    pod.color = bd.Color(0.88, 0.20, 0.38)
    return pod


def build_bow_thruster_90kw_local() -> bd.Part:
    """17. Электрическое туннельное носовое подруливающее устройство НПУ 90 кВт."""
    tube = bd.Rot(90, 0, 0) * bd.Cylinder(radius=330.0, height=1900.0)
    motor = bd.Pos(0.0, 0.0, 560.0) * bd.Cylinder(radius=240.0, height=680.0)
    hub = bd.Rot(90, 0, 0) * bd.Cylinder(radius=120.0, height=420.0)
    bt = tube + motor + hub
    bt.label = "17_Bow_Thruster_90kW"
    bt.color = bd.Color(0.16, 0.62, 0.68)
    return bt


def build_cargo_container_module_local() -> bd.Part:
    """18. Облегчённый паллетно-контейнерный грузовой модуль Ro-Ro (4 800 х 2 400 х 1 900 мм, до 4.4 т)."""
    box = bd.Pos(0.0, 0.0, 950.0) * bd.Box(4800.0, 2400.0, 1900.0)
    skids = (
        bd.Pos(0.0, +900.0, 60.0) * bd.Box(4800.0, 220.0, 120.0)
        + bd.Pos(0.0, -900.0, 60.0) * bd.Box(4800.0, 220.0, 120.0)
    )
    mod = box + skids
    mod.label = "18_RoRo_Cargo_Container_Module"
    mod.color = bd.Color(0.92, 0.78, 0.24)
    return mod


def render_mesh_collection(ax, shape_and_colors, alpha_map=None, scale=0.001):
    light_dir = np.array([0.45, -0.55, 0.70])
    light_dir = light_dir / np.linalg.norm(light_dir)
    for name, shp, rgb in shape_and_colors:
        verts, tris = shp.tessellate(tolerance=22.0, angular_tolerance=0.22)
        if not tris:
            continue
        v_arr = np.array([[v.X, v.Y, v.Z] for v in verts], dtype=float) * scale
        polys = []
        fcolors = []
        a_val = 1.0 if (alpha_map is None or name not in alpha_map) else alpha_map[name]
        base_rgb = np.array(rgb, dtype=float)
        for tri in tris:
            p0, p1, p2 = v_arr[tri[0]], v_arr[tri[1]], v_arr[tri[2]]
            polys.append([p0, p1, p2])
            nrm = np.cross(p1 - p0, p2 - p0)
            nn = np.linalg.norm(nrm)
            if nn > 1e-12:
                nrm = nrm / nn
            shade = 0.58 + 0.42 * abs(float(np.dot(nrm, light_dir)))
            c_shaded = np.clip(base_rgb * shade, 0.0, 1.0)
            fcolors.append((c_shaded[0], c_shaded[1], c_shaded[2], a_val))
        coll = Poly3DCollection(polys, facecolor=fcolors, edgecolor=(0.10, 0.12, 0.16, 0.09), linewidths=0.15)
        ax.add_collection3d(coll)


def set_equal_3d_axes(ax, xlim, ylim, zlim):
    ax.set_xlim(*xlim)
    ax.set_ylim(*ylim)
    ax.set_zlim(*zlim)
    ax.set_box_aspect((xlim[1] - xlim[0], ylim[1] - ylim[0], zlim[1] - zlim[0]))


def main():
    print("Building 18 parametric 3D components with OpenCASCADE / Build123d...")

    # Строим все индивидуальные детали
    p01_center_hull = build_central_hull_s2c()
    p02_port_hull = build_side_hull(+4000.0, "02_Port_Outrigger_Hull_Section_1b")
    p03_stbd_hull = build_side_hull(-4000.0, "03_Starboard_Outrigger_Hull_Section_3b")
    p04_pp_deck = build_intermediate_deck_pp()
    p05_bulkheads = build_watertight_bulkheads()
    p06_superstructure = build_cargo_superstructure_and_bridge()
    p07_ramp = build_stern_roro_ramp()
    p08_fore_foil = make_hydrofoil_wing_and_struts(28500.0, 9600.0, 1100.0, "08_Fore_Hydrofoil_Wing_and_Struts")
    p09_aft_foil = make_hydrofoil_wing_and_struts(9000.0, 10000.0, 1280.0, "09_Aft_Hydrofoil_Wing_and_Struts")

    p10_tank_local = build_fuel_tank_10t_local()
    p11_engine_local = build_diesel_engine_16m33_local()
    p12_waterjet_local = build_waterjet_vd710_local()
    p13_dg_msb_local = build_dg_and_msb_local()
    p14_batt_auto_local = build_battery_and_automation_local()
    p15_mast_local = build_autonomous_mast_local()
    p16_sonar_local = build_keel_sensor_pod_local()
    p17_bt_local = build_bow_thruster_90kw_local()
    p18_cargo_local = build_cargo_container_module_local()

    individual_parts = [
        ("01_Central_Hull_Section_2c", p01_center_hull),
        ("02_Port_Outrigger_Hull_Section_1b", p02_port_hull),
        ("03_Starboard_Outrigger_Hull_Section_3b", p03_stbd_hull),
        ("04_Intermediate_Deck_PP_Platform", p04_pp_deck),
        ("05_Watertight_Bulkheads_Set", p05_bulkheads),
        ("06_Cargo_Superstructure_and_Bridge", p06_superstructure),
        ("07_Stern_Hydraulic_RoRo_Ramp", p07_ramp),
        ("08_Fore_Hydrofoil_Wing_and_Struts", p08_fore_foil),
        ("09_Aft_Hydrofoil_Wing_and_Struts", p09_aft_foil),
        ("10_Fuel_Tank_10t_SMT", p10_tank_local),
        ("11_Main_Diesel_Engine_Baudouin_16M33", p11_engine_local),
        ("12_Waterjet_Propulsor_VD710", p12_waterjet_local),
        ("13_Diesel_Generators_75kW_and_MSB", p13_dg_msb_local),
        ("14_Bow_Battery_LiFePO4_and_Automation_Racks", p14_batt_auto_local),
        ("15_Autonomous_Navigation_Mast_MANS", p15_mast_local),
        ("16_Keel_Sonar_and_Wave_Sensor_Pod", p16_sonar_local),
        ("17_Bow_Thruster_90kW", p17_bt_local),
        ("18_RoRo_Cargo_Container_Module", p18_cargo_local),
    ]

    manifest = []
    for fname, part in individual_parts:
        valid = check_brep_valid(part)
        bb = part.bounding_box()
        step_path = COMP_DIR / f"{fname}.step"
        stl_path = STL_DIR / f"{fname}.stl"
        bd.export_step(part, str(step_path))
        bd.export_stl(part, str(stl_path), tolerance=15.0, angular_tolerance=0.2)
        manifest.append({
            "file_step": str(step_path),
            "file_stl": str(stl_path),
            "name": fname,
            "brep_valid": valid,
            "bbox_mm": [round(bb.size.X, 1), round(bb.size.Y, 1), round(bb.size.Z, 1)],
        })
        assert valid, f"B-Rep check failed on {fname}!"

    # Размещаем все комплектующие в полной 3D-сборке тримарана в точных проектных координатах:
    # 2 Топливных бака по 10 т: X=16 800 мм, Y=+-4 000 мм, Z_center=2 700 мм (верх 3 600 мм, зазор 280 мм до потолка ПП 3 880 мм!)
    tank_port = bd.Pos(16800.0, +4000.0, 2700.0) * p10_tank_local
    tank_port.label = "Fuel_Tank_TR1_Port_10t"
    tank_port.color = bd.Color(0.92, 0.56, 0.14)

    tank_stbd = bd.Pos(16800.0, -4000.0, 2700.0) * p10_tank_local
    tank_stbd.label = "Fuel_Tank_TR2_Stbd_10t"
    tank_stbd.color = bd.Color(0.92, 0.56, 0.14)

    # 3 Главных дизеля Baudouin 16M33.3: X=7 200 мм, Y=-4000, 0, +4000, Z_bed=1 450 мм (верх 3 370 мм, зазор 510 мм!)
    engines_placed = []
    for ye, ename in [(+4000.0, "Diesel_16M33_Port"), (0.0, "Diesel_16M33_Center"), (-4000.0, "Diesel_16M33_Stbd")]:
        e_inst = bd.Pos(7200.0, ye, 1450.0) * p11_engine_local
        e_inst.label = ename
        e_inst.color = bd.Color(0.18, 0.58, 0.34)
        engines_placed.append(e_inst)

    # 3 Водомёта ВД-710: вписаны в кормовые водоводные ниши X=1 050 мм (не выступают за габарит транца X=0!), Y=-4000, 0, +4000, Z=150 мм
    wjs_placed = []
    for yw, wname in [(+4000.0, "Waterjet_VD710_Port"), (0.0, "Waterjet_VD710_Center"), (-4000.0, "Waterjet_VD710_Stbd")]:
        w_inst = bd.Pos(1050.0, yw, 150.0) * p12_waterjet_local
        w_inst.label = wname
        w_inst.color = bd.Color(0.16, 0.52, 0.76)
        wjs_placed.append(w_inst)

    # ДГ и ГРЩ в отсеке III (X=12 750 мм, Z=2 620 мм)
    dg_placed = bd.Pos(12750.0, 0.0, 2620.0) * p13_dg_msb_local
    dg_placed.label = "Diesel_Generators_and_MSB"
    dg_placed.color = bd.Color(0.86, 0.72, 0.16)

    # Носовой энергоблок АКБ LiFePO4 и стойки плат БЭС в 5-м носовой секции (X=36 400 мм, Z=1 150 мм)
    batt_placed = bd.Pos(36400.0, 0.0, 1150.0) * p14_batt_auto_local
    batt_placed.label = "Bow_Battery_and_Automation_BES"
    batt_placed.color = bd.Color(0.54, 0.30, 0.82)

    # Сенсорная мачта МАНС: в штатном габаритном положении 8.50 м уложена в нишу крыши рубки (Z_max = 6 500 мм => H_общ ровно 8 500 мм!)
    mast_folded = bd.Pos(28800.0, 0.0, 5970.0) * bd.Rot(0, -90, 0) * p15_mast_local
    mast_folded.label = "Autonomous_Mast_MANS_Folded_8500mm"
    mast_folded.color = bd.Color(0.22, 0.26, 0.32)

    # Килевые датчики «дат» в 3 корпусах
    sonars_placed = []
    for xs, ys, sname in [(35600.0, 0.0, "Keel_Sonar_Bow_Center"), (33500.0, +4000.0, "Keel_Sensor_Port"), (33500.0, -4000.0, "Keel_Sensor_Stbd")]:
        s_inst = bd.Pos(xs, ys, 420.0) * p16_sonar_local
        s_inst.label = sname
        s_inst.color = bd.Color(0.88, 0.20, 0.38)
        sonars_placed.append(s_inst)

    # НПУ 90 кВт (X=29 800, Z=850)
    bt_placed = bd.Pos(29800.0, 0.0, 850.0) * p17_bt_local
    bt_placed.label = "Bow_Thruster_90kW"
    bt_placed.color = bd.Color(0.16, 0.62, 0.68)

    # 8 грузовых паллетно-контейнерных модулей Ro-Ro на грузовой палубе (суммарно 35 т)
    cargos_placed = []
    c_idx = 1
    for ry in (-2500.0, +2500.0):
        for cx in (4200.0, 10000.0, 15800.0, 21600.0):
            c_inst = bd.Pos(cx, ry, 4000.0) * p18_cargo_local
            c_inst.label = f"RoRo_Cargo_Module_{c_idx:02d}"
            c_inst.color = bd.Color(0.92, 0.78, 0.24)
            cargos_placed.append(c_inst)
            c_idx += 1

    all_children = (
        [p01_center_hull, p02_port_hull, p03_stbd_hull, p04_pp_deck, p05_bulkheads,
         p06_superstructure, p07_ramp, p08_fore_foil, p09_aft_foil,
         tank_port, tank_stbd, dg_placed, batt_placed, mast_folded, bt_placed]
        + engines_placed
        + wjs_placed
        + sonars_placed
        + cargos_placed
    )

    full_assembly = bd.Compound(label="Tritan_Cargo_40_Hydrofoil_Trimaran", children=all_children)
    bb_assy = full_assembly.bounding_box()
    print(f"Full Assembly BBox (mm): X=[{bb_assy.min.X:.1f}, {bb_assy.max.X:.1f}] (L={bb_assy.size.X:.1f}), "
          f"Y=[{bb_assy.min.Y:.1f}, {bb_assy.max.Y:.1f}] (B={bb_assy.size.Y:.1f}), "
          f"Z=[{bb_assy.min.Z:.1f}, {bb_assy.max.Z:.1f}] (H={bb_assy.size.Z:.1f})")

    full_step_path = STEP_DIR / "00_Tritan_Cargo_40_FULL_ASSEMBLY.step"
    full_glb_path = STEP_DIR / "00_Tritan_Cargo_40_FULL_ASSEMBLY.glb"
    full_stl_path = STL_DIR / "00_Tritan_Cargo_40_FULL_ASSEMBLY.stl"
    bd.export_step(full_assembly, str(full_step_path))
    bd.export_gltf(full_assembly, str(full_glb_path), binary=True)
    bd.export_stl(full_assembly, str(full_stl_path), tolerance=20.0, angular_tolerance=0.25)

    # Демонстрационная 3D-сборка с полным продольным вырезом правого борта (Cutaway STEP для КОМПАС-3D!)
    cutter_stbd = bd.Pos(19800.0, -3000.0, 3650.0) * bd.Box(38200.0, 5600.0, 5900.0)
    cut_s_hull = p03_stbd_hull - cutter_stbd
    cut_s_hull.label = "03_Starboard_Hull_Cutaway"
    cut_s_hull.color = bd.Color(0.84, 0.14, 0.16)
    cut_pp = p04_pp_deck - cutter_stbd
    cut_pp.label = "04_Intermediate_Deck_PP_Cutaway"
    cut_pp.color = bd.Color(0.93, 0.94, 0.96)
    cut_sup = p06_superstructure - cutter_stbd
    cut_sup.label = "06_Cargo_Superstructure_Cutaway"
    cut_sup.color = bd.Color(0.88, 0.16, 0.18)

    cutaway_children = (
        [p01_center_hull, p02_port_hull, cut_s_hull, cut_pp, p05_bulkheads,
         cut_sup, p07_ramp, p08_fore_foil, p09_aft_foil,
         tank_port, tank_stbd, dg_placed, batt_placed, mast_folded, bt_placed]
        + engines_placed
        + wjs_placed
        + sonars_placed
        + cargos_placed[:4]  # убираем правый ряд контейнеров на разрезе, чтобы открыть обзор палубы и ПП!
    )
    cutaway_assy = bd.Compound(label="Tritan_Cargo_40_CUTAWAY_ASSEMBLY", children=cutaway_children)
    cutaway_step_path = STEP_DIR / "00_Tritan_Cargo_40_CUTAWAY_ASSEMBLY.step"
    bd.export_step(cutaway_assy, str(cutaway_step_path))

    # Сохраняем манифест всех 3D-моделей
    manifest_summary = {
        "full_assembly_step": str(full_step_path),
        "cutaway_assembly_step": str(cutaway_step_path),
        "full_assembly_glb": str(full_glb_path),
        "full_assembly_bbox_m": {
            "length_X_m": round(bb_assy.size.X / 1000.0, 3),
            "width_Y_m": round(bb_assy.size.Y / 1000.0, 3),
            "height_Z_m": round(bb_assy.size.Z / 1000.0, 3),
            "min_Z_m": round(bb_assy.min.Z / 1000.0, 3),
            "max_Z_m": round(bb_assy.max.Z / 1000.0, 3),
        },
        "components_count": len(manifest),
        "components": manifest,
    }
    (STEP_DIR / "models_3d_manifest.json").write_text(
        json.dumps(manifest_summary, ensure_ascii=False, indent=2), encoding="utf-8"
    )

    # ================= РЕНДЕР 4 ВИДОВ И ВНУТРЕННЕГО 3D-РАЗРЕЗА =================
    print("Rendering 4-view and 3D cutaway verification sheets...")
    plt.rcParams["font.sans-serif"] = ["Segoe UI", "Arial", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False

    ext_scene = [
        ("c_hull", p01_center_hull, (0.84, 0.14, 0.16)),
        ("p_hull", p02_port_hull,   (0.84, 0.14, 0.16)),
        ("s_hull", p03_stbd_hull,   (0.84, 0.14, 0.16)),
        ("pp",     p04_pp_deck,     (0.92, 0.94, 0.97)),
        ("sup",    p06_superstructure, (0.88, 0.16, 0.18)),
        ("ramp",   p07_ramp,        (0.32, 0.36, 0.42)),
        ("ffoil",  p08_fore_foil,   (0.18, 0.44, 0.80)),
        ("afoil",  p09_aft_foil,    (0.18, 0.44, 0.80)),
        ("mast",   mast_folded,     (0.22, 0.26, 0.32)),
    ] + [(f"wj{i}", w, (0.16, 0.52, 0.76)) for i, w in enumerate(wjs_placed)]

    fig = plt.figure(figsize=(18, 12), dpi=200, facecolor="#F8FAFC")
    fig.suptitle(
        "3D-МОДЕЛЬ ТРИМАРАНА НА ПОДВОДНЫХ КРЫЛЬЯХ ПР. ЮЦСС-40СПК «ТРИТАН-КАРГО» (STEP AP214 ДЛЯ КОМПАС-3D: 40,0 × 11,0 × 8,50 м)",
        fontsize=13, fontweight="bold", color="#0F172A", y=0.97
    )

    views = [
        (221, "Изометрия (носовой ракурс 3/4 — стиль «Тритан Шельф»)", 22, -42),
        (222, "Изометрия снизу-сзади (система СПК и 3 водомёта ВД-710)", -16, -135),
        (223, "Вид сбоку (правый борт: Hкорп = 6,50 м + СПК 2,00 м = 8,50 м)", 3, -90),
        (224, "Вид спереди (3 корпуса: 3,0 + 5,0 + 3,0 = 11,0 м; размах СПК 10,0 м)", 4, 0),
    ]
    for sub, title, elev, azim in views:
        ax = fig.add_subplot(sub, projection="3d", facecolor="#FFFFFF")
        render_mesh_collection(ax, ext_scene)
        set_equal_3d_axes(ax, (-2.0, 41.0), (-7.0, 7.0), (-2.5, 7.2))
        ax.view_init(elev=elev, azim=azim)
        ax.set_title(title, fontsize=10.5, fontweight="bold", pad=6)
        ax.set_xlabel("X, м", fontsize=8)
        ax.set_ylabel("Y, м", fontsize=8)
        ax.set_zlabel("Z, м", fontsize=8)

    fig.tight_layout(rect=[0, 0, 1, 0.94])
    fig.savefig(RENDER_DIR / "Tritan_Cargo_40_3D_4Views.png", bbox_inches="tight")
    plt.close(fig)

    # 3D-разрез (Cutaway) для проверки размещения ВСЕХ внутренних узлов (AGENTS.md cross-section rule!)
    cut_scene = [
        ("c_hull", p01_center_hull, (0.84, 0.14, 0.16)),
        ("p_hull", p02_port_hull,   (0.84, 0.14, 0.16)),
        ("s_hull", cut_s_hull,      (0.84, 0.14, 0.16)),
        ("pp",     cut_pp,          (0.92, 0.94, 0.97)),
        ("bhs",    p05_bulkheads,   (0.60, 0.66, 0.74)),
        ("sup",    cut_sup,         (0.88, 0.16, 0.18)),
        ("ramp",   p07_ramp,        (0.32, 0.36, 0.42)),
        ("ffoil",  p08_fore_foil,   (0.18, 0.44, 0.80)),
        ("afoil",  p09_aft_foil,    (0.18, 0.44, 0.80)),
        ("tr1",    tank_port,       (0.95, 0.52, 0.10)),
        ("tr2",    tank_stbd,       (0.95, 0.52, 0.10)),
        ("dg",     dg_placed,       (0.90, 0.76, 0.12)),
        ("batt",   batt_placed,     (0.56, 0.26, 0.86)),
        ("bt",     bt_placed,       (0.14, 0.66, 0.72)),
    ]
    cut_scene += [(f"eng{i}", e, (0.14, 0.66, 0.30)) for i, e in enumerate(engines_placed)]
    cut_scene += [(f"wj{i}", w, (0.16, 0.52, 0.76)) for i, w in enumerate(wjs_placed)]
    cut_scene += [(f"crg{i}", c, (0.94, 0.80, 0.22)) for i, c in enumerate(cargos_placed[:4])]

    fig_cut = plt.figure(figsize=(16, 9), dpi=200, facecolor="#F8FAFC")
    ax_c = fig_cut.add_subplot(111, projection="3d", facecolor="#FFFFFF")
    render_mesh_collection(ax_c, cut_scene)
    set_equal_3d_axes(ax_c, (-1.0, 41.0), (-6.5, 6.5), (-2.3, 6.8))
    ax_c.view_init(elev=25, azim=-56)
    ax_c.set_title(
        "3D-РАЗРЕЗ ВНУТРЕННЕЙ КОМПОНОВКИ (CUTAWAY STEP): ОТСЕКИ, ПЕРЕБОРКИ, БАКИ 2×10 т, 3×ДД 16M33, ВОДОМЁТЫ, АКБ БЭС И ГРУЗ Ro-Ro",
        fontsize=11.5, fontweight="bold", pad=10
    )
    ax_c.set_xlabel("Длина X, м (0..40 м)", fontsize=9)
    ax_c.set_ylabel("Ширина Y, м (-5,5..+5,5 м)", fontsize=9)
    ax_c.set_zlabel("Высота Z, м (-2,0..+6,5 м)", fontsize=9)
    fig_cut.tight_layout()
    fig_cut.savefig(RENDER_DIR / "Tritan_Cargo_40_3D_Cutaway_Internals.png", bbox_inches="tight")
    plt.close(fig_cut)

    # Витрина 9 ключевых отдельных 3D-деталей (STEP-компонентов)
    showcase = [
        ("01. Центральный корпус С2ц\n(40,0×5,0×2,5 м, сплав 1561)", p01_center_hull, (0.84, 0.14, 0.16)),
        ("02. Боковой аутригер С1б/С3б\n(38,0×3,0×2,5 м, сплав 1561)", p02_port_hull, (0.84, 0.14, 0.16)),
        ("08/09. Крыльевой комплекс СПК\n(NACA 16-309, сталь 09Х17Н7Ю)", p09_aft_foil, (0.18, 0.44, 0.80)),
        ("10. Топливный бак 10 т СМТ\n(Ø1,80×5,00 м, 12,5 м³, 2 шт.)", p10_tank_local, (0.94, 0.54, 0.12)),
        ("11. Главный дизель 16M33.3\n(V16, 1765 кВт, 3 шт. = 5295 кВт)", p11_engine_local, (0.16, 0.62, 0.32)),
        ("12. Водомёт ВД-710 (ОСК)\n(реверсивно-рулевой, 3 шт.)", p12_waterjet_local, (0.16, 0.52, 0.76)),
        ("14. Носовой блок АКБ LiFePO4\n(180 кВт·ч) и стойки плат БЭС", p14_batt_auto_local, (0.54, 0.28, 0.84)),
        ("15. Складная мачта МАНС\n(РЛС X-диап., 2×LiDAR, EO/IR)", p15_mast_local, (0.26, 0.30, 0.38)),
        ("07. Двухсекционная рампа Ro-Ro\n(4,4×4,2 м, погрузка без крана)", p07_ramp, (0.36, 0.40, 0.46)),
    ]
    fig_cat = plt.figure(figsize=(17, 13), dpi=190, facecolor="#F8FAFC")
    fig_cat.suptitle("КАТАЛОГ ОТДЕЛЬНЫХ 3D-ДЕТАЛЕЙ И УЗЛОВ ТРИМАРАНА (ИНДИВИДУАЛЬНЫЕ ФАЙЛЫ .STEP ДЛЯ КОМПАС-3D)",
                     fontsize=13, fontweight="bold", y=0.97)
    for idx_s, (stitle, sp, srgb) in enumerate(showcase, start=1):
        ax_s = fig_cat.add_subplot(3, 3, idx_s, projection="3d", facecolor="#FFFFFF")
        render_mesh_collection(ax_s, [("p", sp, srgb)], scale=0.001)
        bb = sp.bounding_box()
        cx, cy, cz = (bb.min.X + bb.max.X)/2000.0, (bb.min.Y + bb.max.Y)/2000.0, (bb.min.Z + bb.max.Z)/2000.0
        span = max(bb.size.X, bb.size.Y, bb.size.Z) / 2000.0 * 1.12
        ax_s.set_xlim(cx - span, cx + span)
        ax_s.set_ylim(cy - span, cy + span)
        ax_s.set_zlim(cz - span, cz + span)
        ax_s.set_box_aspect((1, 1, 1))
        ax_s.view_init(elev=23, azim=-45)
        ax_s.set_title(stitle, fontsize=9.5, fontweight="bold", pad=4)
        ax_s.tick_params(labelsize=7)
    fig_cat.tight_layout(rect=[0, 0, 1, 0.94])
    fig_cat.savefig(RENDER_DIR / "Tritan_Cargo_40_Components_Catalog_3D.png", bbox_inches="tight")
    plt.close(fig_cat)

    print("MODELS_3D_OK")


if __name__ == "__main__":
    main()
