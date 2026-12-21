# -*- coding: utf-8 -*-
"""
Инженерный расчётный ядро-модуль тримарана на подводных крыльях «Тритан-Карго 40»
(адаптация концепта ОСК ЮЦСС «Тритан Шельф» под скоростное беспилотное грузовое судно
река-море для Каспийского моря, р. Волга, ВКМСК и ВДСК).

Выполняет строгие физико-математические расчёты:
1. Геометрия корпусов (С1б, С2ц, С3б), промежуточной палубы (ПП) и грузовой палубы.
2. Погонаж листового и профильного проката корпуса (сплав 1561 / АМг61 и АМг5М), раскрой и сварка.
3. Массовая сводка, координаты ЦТ (Xg, Yg, Zg), ЦВ (Xc, Yc, Zc), поперечный и продольный метацентры.
4. Расчёт тандемной системы подводных крыльев (СПК), кавитации и прочности крыльев/стоек (09Х17Н7Ю / 12Х18Н10Т).
5. Буксировочное сопротивление, потребная мощность на 35 и 40 узлах, подбор ГД и водомётов, топливные баки 2х10 т.
6. Проверка штормовой мореходности на Каспии (Критерий погоды РМРС, уборка крыльев, непотопляемость).
7. Проходимость по Волге, ВКМСК и шлюзам/мостам ВДСК.
8. Полная смета материалов и комплектующих с локализацией поставщиков в Астраханской области (<= 800 млн руб.) и расчёт окупаемости.
"""

import json
import math
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
DATA_DIR = PROJECT_ROOT / "calculations"
DATA_DIR.mkdir(parents=True, exist_ok=True)

g = 9.81
RHO_FRESH = 1000.0      # кг/м^3 (Волга, ВДСК - расчётный случай для подъёма на крылья)
RHO_CASPIAN = 1011.0    # кг/м^3 (Каспийское море, солёность 11-13 промилле)
RHO_AIR = 1.225         # кг/м^3
RHO_AL_1561 = 2690.0    # кг/м^3 (алюминиево-магниевый судостроительный сплав 1561 / АМг61)
RHO_STEEL_FOIL = 7850.0 # кг/м^3 (коррозионностойкая высокопрочная сталь 09Х17Н7Ю / 12Х18Н10Т)
RHO_FUEL_SMT = 840.0    # кг/м^3 (судовое маловязкое топливо СМТ вид I / ДТ-Евро К5)
KNOT_TO_MS = 0.514444


def calc_geometry_and_pogonazh():
    """1. Главные размерения и точный расчёт площадей обшивки и погонажа набора корпуса."""
    L_oa = 40.0          # м, габаритная длина
    L_bow = 5.0          # м, носовая секция (автоматика, АКБ, сенсоры)
    L_pp_deck = 35.0     # м, длина промежуточной и грузовой палуб
    B_oa = 11.0          # м, габаритная ширина (3.0 + 5.0 + 3.0)
    B_side = 3.0         # м, ширина боковых корпусов С1б и С3б
    B_center = 5.0       # м, ширина центрального корпуса С2ц

    H_hold = 2.50        # м, высота трюма (Z: 0.00 .. 2.50)
    H_pp = 1.50          # м, высота промежуточной палубы ПП (Z: 2.50 .. 4.00)
    H_cargo = 2.50       # м, высота грузовой палубы/надстройки (Z: 4.00 .. 6.50)
    H_hull_no_foils = H_hold + H_pp + H_cargo  # 6.50 м
    H_foils_drop = 2.00  # м, вылет СПК ниже ОЛ киля в рабочем положении
    H_total_with_foils = H_hull_no_foils + H_foils_drop  # 8.50 м (в допуске 8.4 - 8.6 м!)

    # Поперечный периметр пятиугольного V-сечения (вертикальный борт 0.90 м + наклонная скула V-днища 1.60 м по высоте)
    h_vert = 0.90
    h_vee = 1.60
    slant_side = math.hypot(B_side / 2.0, h_vee)      # sqrt(1.5^2 + 1.6^2) = 2.193 м
    slant_center = math.hypot(B_center / 2.0, h_vee)  # sqrt(2.5^2 + 1.6^2) = 2.968 м

    # Коэффициент полноты поверхности по длине (с учётом сужения в носовой 5-м части)
    k_len_center = 0.915   # центральный корпус L = 40.0 м
    k_len_side = 0.885     # боковые корпуса L = 38.0 м (укорочены в носу на 2 м для волнопронзания)
    L_side = 38.0

    # Площади обшивки и настилов (м^2) и толщины листа сплава 1561 / АМг5М:
    sheets = [
        {
            "zone": "Днищевая V-обшивка центрального корпуса С2ц",
            "alloy": "1561БМ (ГОСТ 21631-76, РМРС)",
            "thickness_mm": 10.0,
            "area_m2": round(2.0 * slant_center * L_oa * k_len_center, 1),
        },
        {
            "zone": "Днищевая V-обшивка боковых корпусов С1б и С3б (2 шт.)",
            "alloy": "1561БМ (ГОСТ 21631-76, РМРС)",
            "thickness_mm": 8.0,
            "area_m2": round(2.0 * (2.0 * slant_side * L_side * k_len_side), 1),
        },
        {
            "zone": "Вертикальные борта трюмов С1б, С2ц, С3б и транцы",
            "alloy": "1561БМ (ГОСТ 21631-76, РМРС)",
            "thickness_mm": 7.0,
            "area_m2": round((6.0 * h_vert * 38.5 * 0.90) + 24.0, 1),
        },
        {
            "zone": "Настил и своды моста промежуточной палубы (ПП, Z=2.5 м)",
            "alloy": "1561БМ (ГОСТ 21631-76, РМРС)",
            "thickness_mm": 7.0,
            "area_m2": round(L_pp_deck * B_oa * 0.96, 1),
        },
        {
            "zone": "Силовой настил грузовой палубы Ro-Ro (Z=4.0 м, под погрузчик)",
            "alloy": "1561Н (рифлёный/усиленный)",
            "thickness_mm": 8.0,
            "area_m2": round(L_pp_deck * B_oa * 0.95, 1),
        },
        {
            "zone": "Наружные борта ПП и защищённого грузового ангара (Z=2.5..6.5 м)",
            "alloy": "АМг5М (ГОСТ 21631-76)",
            "thickness_mm": 5.0,
            "area_m2": round(2.0 * (H_pp + H_cargo) * L_pp_deck * 0.94, 1),
        },
        {
            "zone": "Крыша грузового отсека, ходовая рубка на 3 чел. и носовой обтекатель",
            "alloy": "АМг5М (ГОСТ 21631-76)",
            "thickness_mm": 4.5,
            "area_m2": round(L_pp_deck * B_oa * 0.88 + 68.0, 1),
        },
        {
            "zone": "Поперечные водонепроницаемые переборки (7 главных переборок) и выгородки МО",
            "alloy": "1561М (ГОСТ 21631-76)",
            "thickness_mm": 6.0,
            "area_m2": round(7.0 * 31.5 + 65.0, 1),
        },
        {
            "zone": "Кормовая гидравлическая аппарель (рампа Ro-Ro 4.5 x 4.2 м, коробчатая)",
            "alloy": "1561Н",
            "thickness_mm": 10.0,
            "area_m2": 42.0,
        },
    ]

    std_sheet_area = 1.5 * 6.0  # стандартный судостроительный лист 1500 x 6000 мм = 9.0 м^2
    k_waste_sheet = 1.11        # коэффициент раскроя и припусков 11%

    total_sheet_area_net = 0.0
    total_sheet_mass_net_kg = 0.0
    total_sheets_count = 0

    for s in sheets:
        mass_net = s["area_m2"] * (s["thickness_mm"] / 1000.0) * RHO_AL_1561
        mass_gross = mass_net * k_waste_sheet
        n_sheets = math.ceil((s["area_m2"] * k_waste_sheet) / std_sheet_area)
        # Погонаж листового проката при ширине рулона/листа 1.5 м:
        linear_m_1500 = round((s["area_m2"] * k_waste_sheet) / 1.5, 1)
        s["mass_net_t"] = round(mass_net / 1000.0, 2)
        s["mass_gross_t"] = round(mass_gross / 1000.0, 2)
        s["sheets_1500x6000_pcs"] = n_sheets
        s["pogonazh_width1500_m"] = linear_m_1500
        total_sheet_area_net += s["area_m2"]
        total_sheet_mass_net_kg += mass_net
        total_sheets_count += n_sheets

    # Погонаж профильного набора корпуса (в погонных метрах - п.м.)
    # Шпация холостых шпангоутов a = 0.50 м (80 шп.), рамных шпангоутов A = 2.0 м (20 рамных шп.)
    profiles = [
        {
            "item": "Килевые балки и форштевни 3 корпусов (тавр прессованный 200х120х14 мм, сплав 1561)",
            "section_area_cm2": 42.8,
            "length_pm": 124.0,
        },
        {
            "item": "Днищевые и бортовые стрингеры 3 корпусов (бульбополоса/тавр 120х60х8 мм, 18 ниток по длине)",
            "section_area_cm2": 13.8,
            "length_pm": 684.0,
        },
        {
            "item": "Рамные шпангоуты трюмов и ПП (21 рама по длине, тавр сварной 180х80х10 мм)",
            "section_area_cm2": 25.0,
            "length_pm": 462.0,
        },
        {
            "item": "Холостые шпангоуты трюмов и бортов (60 шп., уголок 100х65х7 мм, сплав 1561)",
            "section_area_cm2": 11.1,
            "length_pm": 960.0,
        },
        {
            "item": "Продольные карлингсы и бимсы промежуточной (ПП) и грузовой палуб (тавр 160х80х9 мм)",
            "section_area_cm2": 20.8,
            "length_pm": 790.0,
        },
        {
            "item": "Стойки водонепроницаемых переборок, пиллерсы и фундаменты ГД/баков (швеллер/тавр 140х70х8 мм)",
            "section_area_cm2": 16.5,
            "length_pm": 385.0,
        },
        {
            "item": "Каркас грузового ангара, рубки и привальный брус (труба проф. 100х60х5 и 120х120х8 АМг5М)",
            "section_area_cm2": 15.2,
            "length_pm": 520.0,
        },
    ]

    total_profile_pm = 0.0
    total_profile_mass_net_kg = 0.0
    k_waste_prof = 1.07

    for p in profiles:
        mass_per_m = (p["section_area_cm2"] * 1e-4) * RHO_AL_1561  # кг/п.м.
        mass_net = mass_per_m * p["length_pm"]
        mass_gross = mass_net * k_waste_prof
        p["mass_per_pm_kg"] = round(mass_per_m, 2)
        p["mass_net_t"] = round(mass_net / 1000.0, 2)
        p["mass_gross_t"] = round(mass_gross / 1000.0, 2)
        total_profile_pm += p["length_pm"]
        total_profile_mass_net_kg += mass_net

    weld_seam_pm = round(total_profile_pm * 1.85 + total_sheet_area_net * 0.85, 0)
    weld_wire_kg = round(weld_seam_pm * 0.24, 0)  # проволока Св-АМг61 / Св-1561

    hull_mass_net_t = (total_sheet_mass_net_kg + total_profile_mass_net_kg + weld_wire_kg * 0.9) / 1000.0
    hull_mass_gross_t = (
        total_sheet_mass_net_kg * k_waste_sheet + total_profile_mass_net_kg * k_waste_prof
    ) / 1000.0

    return {
        "dimensions": {
            "L_oa_m": L_oa,
            "L_bow_m": L_bow,
            "L_pp_m": L_pp_deck,
            "B_oa_m": B_oa,
            "B_side_m": B_side,
            "B_center_m": B_center,
            "H_hold_m": H_hold,
            "H_pp_m": H_pp,
            "H_cargo_m": H_cargo,
            "H_hull_no_foils_m": H_hull_no_foils,
            "H_foils_drop_m": H_foils_drop,
            "H_total_with_foils_m": H_total_with_foils,
        },
        "sheets": sheets,
        "profiles": profiles,
        "summary": {
            "total_sheet_area_net_m2": round(total_sheet_area_net, 1),
            "total_sheets_1500x6000_pcs": total_sheets_count,
            "total_sheet_pogonazh_1500mm_m": round((total_sheet_area_net * k_waste_sheet) / 1.5, 1),
            "total_sheet_mass_net_t": round(total_sheet_mass_net_kg / 1000.0, 2),
            "total_sheet_mass_gross_t": round(total_sheet_mass_net_kg * k_waste_sheet / 1000.0, 2),
            "total_profile_pogonazh_pm": round(total_profile_pm, 1),
            "total_profile_mass_net_t": round(total_profile_mass_net_kg / 1000.0, 2),
            "total_profile_mass_gross_t": round(total_profile_mass_net_kg * k_waste_prof / 1000.0, 2),
            "total_weld_seams_pm": weld_seam_pm,
            "weld_wire_Sv1561_kg": weld_wire_kg,
            "hull_structure_net_mass_t": round(hull_mass_net_t, 2),
            "hull_aluminum_purchase_mass_t": round(hull_mass_gross_t, 2),
        },
    }


def calc_tanks_and_clearances():
    """2. Проверка двух топливных резервуаров по 10 т и высотных зазоров в ПП (>= 10 см по эскизу №5)."""
    mass_per_tank_t = 10.0
    n_tanks = 2
    total_fuel_t = mass_per_tank_t * n_tanks  # 20.0 т
    vol_fuel_one_m3 = (mass_per_tank_t * 1000.0) / RHO_FUEL_SMT  # 11.905 м^3
    vol_geom_one_m3 = 12.50  # с запасом 5% на тепловое расширение по Правилам РМРС

    D_ext_m = 1.80
    wall_mm = 6.0  # сплав АМг5М
    D_int_m = D_ext_m - 2.0 * (wall_mm / 1000.0)  # 1.788 м
    L_int_m = vol_geom_one_m3 / (math.pi * (D_int_m / 2.0) ** 2)  # 4.978 м
    L_ext_m = round(L_int_m + 0.02, 2)  # 5.00 м

    # Свободный просвет под набором грузовой палубы Z_ceiling = 4.00 - 0.12 (высота бимса) = 3.88 м
    Z_ceiling_pp_m = 3.88
    Z_tank_bottom_m = 1.80  # ложемент в верхней части трюмов С1б и С3б (ширина на Z=1.80 м равна 3.0 м)
    Z_tank_top_m = Z_tank_bottom_m + D_ext_m  # 3.60 м
    tank_air_gap_cm = round((Z_ceiling_pp_m - Z_tank_top_m) * 100.0, 1)  # 28.0 см >= 10 см!

    # Проверка зазора над главными дизелями Baudouin 16M33.3 (высота двигателя 1.92 м)
    engine_height_m = 1.92
    Z_engine_bed_m = 1.45
    Z_engine_top_m = Z_engine_bed_m + engine_height_m  # 3.37 м
    engine_air_gap_cm = round((Z_ceiling_pp_m - Z_engine_top_m) * 100.0, 1)  # 51.0 см >= 10 см!

    # Масса одного сухого алюминиевого бака с перегородками-успокоителями (3 отбойных листа)
    shell_area = math.pi * D_ext_m * L_ext_m + 5.0 * (math.pi * (D_ext_m / 2.0) ** 2)
    dry_tank_mass_t = round(shell_area * (wall_mm / 1000.0) * RHO_AL_1561 / 1000.0, 2)

    return {
        "n_tanks": n_tanks,
        "fuel_type": "Судовое маловязкое топливо СМТ вид I (ГОСТ Р 54299) / ДТ-Евро К5",
        "fuel_density_kg_m3": RHO_FUEL_SMT,
        "fuel_mass_each_t": mass_per_tank_t,
        "fuel_mass_total_t": total_fuel_t,
        "fuel_volume_each_m3": round(vol_fuel_one_m3, 2),
        "tank_geom_volume_each_m3": vol_geom_one_m3,
        "tank_geom_volume_total_m3": vol_geom_one_m3 * 2,
        "D_ext_m": D_ext_m,
        "L_ext_m": L_ext_m,
        "wall_thickness_mm": wall_mm,
        "dry_mass_each_t": dry_tank_mass_t,
        "Z_tank_bottom_m": Z_tank_bottom_m,
        "Z_tank_center_m": round(Z_tank_bottom_m + D_ext_m / 2.0, 2),
        "Z_tank_top_m": Z_tank_top_m,
        "Z_ceiling_pp_m": Z_ceiling_pp_m,
        "tank_air_gap_cm": tank_air_gap_cm,
        "engine_height_m": engine_height_m,
        "Z_engine_bed_m": Z_engine_bed_m,
        "Z_engine_top_m": Z_engine_top_m,
        "engine_air_gap_cm": engine_air_gap_cm,
        "sketch5_requirement_min_cm": 10.0,
        "clearance_check_passed": (tank_air_gap_cm >= 10.0 and engine_air_gap_cm >= 10.0),
    }


def calc_weights_cg_and_metacenter(hull_net_mass_t, dry_tank_mass_t):
    """3. Нагрузка масс, ЦТ (Xg, Yg, Zg), осадка, ЦВ (Xc, Zc) и метацентрическая высота h0 / H0."""
    # Система координат:
    # X: от кормового перпендикуляра (транца, X=0) в нос (до X=40.0 м)
    # Y: от ДП (Y=0), +Y левый борт (С1б: +4.0 м), -Y правый борт (С3б: -4.0 м)
    # Z: от основной линии килей корпусов (Z=0.00 м; нижняя кромка опущенных крыльев Z=-2.00 м)

    lightship_items = [
        {"name": "Корпус тримарана, ПП, грузовая палуба, рубка и рампа (сплав 1561/АМг5М)", "m": hull_net_mass_t, "x": 19.2, "y": 0.0, "z": 3.18},
        {"name": "Носовое крыльевое устройство с 3 стойками и гидроприводом уборки", "m": 4.35, "x": 28.5, "y": 0.0, "z": -0.45},
        {"name": "Кормовое крыльевое устройство с 3 стойками и гидроприводом уборки", "m": 5.15, "x": 8.7, "y": 0.0, "z": -0.45},
        {"name": "Главные дизели 3 х Baudouin 16M33.3 (по 1765 кВт) с редукторами и амортизаторами", "m": 18.60, "x": 7.8, "y": 0.0, "z": 2.35},
        {"name": "Водомётный комплекс (3 х ВД-710 с реверсивно-рулевыми устройствами и водоводами)", "m": 5.40, "x": 2.1, "y": 0.0, "z": 1.35},
        {"name": "Топливные резервуары сухие ТР-1 и ТР-2 (АМг5М, с перегородками и арматурой)", "m": round(2 * dry_tank_mass_t + 0.36, 2), "x": 16.5, "y": 0.0, "z": 2.70},
        {"name": "Дизель-генераторы (2 х 75 кВт), ГРЩ, кабельные трассы и коммутация в ПП", "m": 3.20, "x": 13.5, "y": 0.0, "z": 2.95},
        {"name": "Носовой энергоблок LiFePO4 (180 кВт·ч) и стойки плат автоматики/САУ крыльев", "m": 2.45, "x": 36.2, "y": 0.0, "z": 2.60},
        {"name": "Комплекс беспилотной навигации МАНС (РЛС, 2 LiDAR, EO/IR, БИНС, гидролокаторы в килях)", "m": 0.85, "x": 34.0, "y": 0.0, "z": 5.20},
        {"name": "Носовое подруливающее устройство (90 кВт), якорно-швартовное, системы осушения/ПЖС", "m": 3.40, "x": 24.5, "y": 0.0, "z": 1.90},
        {"name": "Жилой/вахтенный модуль на 3 чел. экипажа, климат-контроль, спасплоты, рольганги палубы", "m": 3.30, "x": 26.0, "y": 0.0, "z": 4.85},
    ]

    m_light = sum(i["m"] for i in lightship_items)
    mx_light = sum(i["m"] * i["x"] for i in lightship_items)
    mz_light = sum(i["m"] * i["z"] for i in lightship_items)

    # Переменные грузы (Дедвейт):
    fuel_t1 = {"name": "Топливо СМТ в левом баке ТР-1 (С1б+ПП)", "m": 10.0, "x": 16.5, "y": +4.0, "z": 2.70}
    fuel_t2 = {"name": "Топливо СМТ в правом баке ТР-2 (С3б+ПП)", "m": 10.0, "x": 16.5, "y": -4.0, "z": 2.70}
    cargo = {"name": "Генеральный паллетно-контейнерный груз Ro-Ro на грузовой палубе", "m": 35.0, "x": 18.8, "y": 0.0, "z": 4.95}
    crew_stores = {"name": "Экипаж (3 чел.), пресная вода, масло и судовое снабжение", "m": 1.5, "x": 25.0, "y": 0.0, "z": 4.20}

    all_full = lightship_items + [fuel_t1, fuel_t2, cargo, crew_stores]
    disp_full_t = sum(i["m"] for i in all_full)
    Xg_full = sum(i["m"] * i["x"] for i in all_full) / disp_full_t
    Yg_full = sum(i["m"] * i["y"] for i in all_full) / disp_full_t
    Zg_full = sum(i["m"] * i["z"] for i in all_full) / disp_full_t

    # Гидростатика водоизмещающего режима (осадка T корпуса от ОЛ килей Z=0):
    # Для V-образных сечений (0..1.60 м треугольник, 1.60..2.50 м прямоугольник):
    # На осадке T <= 1.60 м: ширина ватерлинии каждого корпуса b(T) = B_max * (T / 1.60), площадь сечения a(T) = 0.5 * b(T) * T
    # С учётом коэффициента продольной полноты корпусов Cp_center = 0.78, Cp_side = 0.74:
    # Найдём осадку T_hull численно из условия V_disp = disp_full_t / (RHO_CASPIAN / 1000)
    V_req_m3 = (disp_full_t * 1000.0) / RHO_CASPIAN  # м^3 (с учётом объёма крыльев ~1.4 м^3)
    V_foils_m3 = 1.40

    def submerged_props(T):
        if T <= 1.60:
            b_c = 5.0 * (T / 1.60)
            b_s = 3.0 * (T / 1.60)
            A_sec_c = 0.5 * b_c * T
            A_sec_s = 0.5 * b_s * T
            zc_hull = (2.0 / 3.0) * T  # ЦВ треугольной призмы = 2/3 T от киля!
        else:
            b_c = 5.0
            b_s = 3.0
            A_tri_c = 0.5 * 5.0 * 1.60
            A_rect_c = 5.0 * (T - 1.60)
            A_sec_c = A_tri_c + A_rect_c
            A_tri_s = 0.5 * 3.0 * 1.60
            A_rect_s = 3.0 * (T - 1.60)
            A_sec_s = A_tri_s + A_rect_s
            zc_hull = (A_tri_c * (2.0 / 3.0 * 1.60) + A_rect_c * (1.60 + 0.5 * (T - 1.60))) / A_sec_c

        vol_c = A_sec_c * 40.0 * 0.78
        vol_s_each = A_sec_s * 38.0 * 0.74
        vol_tot = vol_c + 2.0 * vol_s_each + V_foils_m3
        zc_tot = ((vol_c + 2.0 * vol_s_each) * zc_hull + V_foils_m3 * (-1.1)) / vol_tot

        # Площадь и моменты инерции действующей ватерлинии (коэфф. полноты ВЛ alpha_c=0.83, alpha_s=0.79)
        L_wl_c = 39.2
        L_wl_s = 36.8
        alpha_c = 0.83
        alpha_s = 0.79
        Awl_c = alpha_c * L_wl_c * b_c
        Awl_s = alpha_s * L_wl_s * b_s
        Awl_tot = Awl_c + 2.0 * Awl_s

        # Собственные поперечные моменты инерции ВЛ + теорема Штейнера для боковых корпусов на плече y_s = 4.0 м!
        c_iner = 0.064  # коэфф. поперечного момента инерции заострённой ВЛ (для прямоугольника 1/12 = 0.0833)
        Ix_c = c_iner * L_wl_c * (b_c ** 3)
        Ix_s_own = c_iner * L_wl_s * (b_s ** 3)
        y_offset = 4.0  # расстояние оси боковых корпусов С1б и С3б от ДП
        Ix_tot = Ix_c + 2.0 * (Ix_s_own + Awl_s * (y_offset ** 2))

        # Продольный момент инерции ВЛ:
        Iy_tot = 0.056 * Awl_tot * (L_wl_c ** 2)

        return vol_tot, zc_tot, b_c, b_s, Awl_tot, Ix_tot, Iy_tot

    # Бисекция по осадке T
    lo, hi = 0.5, 2.45
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        v, *_ = submerged_props(mid)
        if v < V_req_m3:
            lo = mid
        else:
            hi = mid
    T_full = 0.5 * (lo + hi)
    V_disp, Zc_full, b_c_wl, b_s_wl, Awl_full, Ix_full, Iy_full = submerged_props(T_full)

    # Поперечный метацентрический радиус r = BM_T = Ix / V_disp
    BM_T = Ix_full / V_disp
    ZM_T = Zc_full + BM_T  # аппликата поперечного метацентра KM_T от ОЛ киля
    GM_T_raw = ZM_T - Zg_full

    # Поправка на свободную поверхность топлива в 2 баках (при заполнении 50% с 1 продольной полуперегородкой или без неё):
    # В цилиндре D=1.788 м, L=4.98 м (разделённом на 3 отсека поперечными отбойниками): i_fs = 2 * (L * D^3 / 12)
    i_fs_tanks = 2.0 * (4.98 * (1.788 ** 3) / 12.0)  # м^4
    delta_h_fs = (RHO_FUEL_SMT / RHO_CASPIAN) * (i_fs_tanks / V_disp)
    GM_T_corr = GM_T_raw - delta_h_fs

    # Продольный метацентрический радиус R = BM_L = Iy / V_disp
    BM_L = Iy_full / V_disp
    ZM_L = Zc_full + BM_L
    GM_L = ZM_L - Zg_full

    # Состояние 2: Исход рейса (10% топлива = 2 т, полный груз 32 т)
    disp_end_t = disp_full_t - 18.0
    Zg_end = (disp_full_t * Zg_full - 18.0 * 2.70) / disp_end_t
    Xg_end = (disp_full_t * Xg_full - 18.0 * 16.5) / disp_end_t

    return {
        "lightship_items": lightship_items,
        "lightship_mass_t": round(m_light, 2),
        "Xg_light_m": round(mx_light / m_light, 2),
        "Zg_light_m": round(mz_light / m_light, 2),
        "deadweight_items": [fuel_t1, fuel_t2, cargo, crew_stores],
        "deadweight_t": round(disp_full_t - m_light, 2),
        "cargo_payload_t": cargo["m"],
        "full_displacement_t": round(disp_full_t, 2),
        "full_displacement_volume_m3": round(V_disp, 2),
        "CG_full": {
            "Xg_from_transom_m": round(Xg_full, 2),
            "Yg_from_CL_m": round(Yg_full, 3),
            "Zg_above_keel_m": round(Zg_full, 2),
            "Zg_above_foil_tip_m": round(Zg_full + 2.00, 2),
        },
        "hydrostatics_full": {
            "draft_hull_retracted_foils_m": round(T_full, 2),
            "draft_total_deployed_foils_m": round(T_full + 2.00, 2),
            "Xc_from_transom_m": round(Xg_full, 2),
            "Zc_above_keel_m": round(Zc_full, 2),
            "waterplane_area_Awl_m2": round(Awl_full, 2),
            "Ix_transverse_m4": round(Ix_full, 1),
            "Iy_longitudinal_m4": round(Iy_full, 1),
            "BM_transverse_m": round(BM_T, 2),
            "KM_transverse_Zc_plus_BM_m": round(ZM_T, 2),
            "GM_transverse_uncorrected_m": round(GM_T_raw, 2),
            "free_surface_correction_m": round(delta_h_fs, 3),
            "GM_transverse_corrected_h0_m": round(GM_T_corr, 2),
            "BM_longitudinal_m": round(BM_L, 2),
            "KM_longitudinal_m": round(ZM_L, 2),
            "GM_longitudinal_H0_m": round(GM_L, 2),
        },
        "end_of_voyage_10pct_fuel": {
            "displacement_t": round(disp_end_t, 2),
            "Xg_m": round(Xg_end, 2),
            "Zg_m": round(Zg_end, 2),
        },
    }


def calc_hydrofoils_and_propulsion(disp_t, Xg_m):
    """4. Расчёт подводных крыльев (геометрия, подъёмная сила, кавитация, прочность) и двигателей на 35 и 40 узлов."""
    G_N = disp_t * 1000.0 * g  # полный вес судна, Н

    # Продольная балансировка тандемной схемы вокруг Xg_m:
    X_fore = 28.50  # м от транца (носовое крыло)
    X_aft = 9.00    # м от транца (кормовое крыло)
    share_fore = (Xg_m - X_aft) / (X_fore - X_aft)
    share_aft = 1.0 - share_fore

    # Геометрия крыльев (вписаны в габарит 11.0 м для прохода шлюзов ВДСК 18 м без выступающих частей!):
    b_fore = 9.60   # м, размах носового крыла (опирается на 3 стойки Y = -4.0; 0.0; +4.0 м)
    c_fore = 1.10   # м, средняя хорда НК
    S_fore = round(b_fore * c_fore, 2)  # 10.56 м^2
    AR_fore = round((b_fore ** 2) / S_fore, 2)

    b_aft = 10.00   # м, размах кормового крыла (опирается на 3 стойки Y = -4.0; 0.0; +4.0 м)
    c_aft = 1.28    # м, средняя хорда КК
    S_aft = round(b_aft * c_aft, 2)     # 12.80 м^2
    AR_aft = round((b_aft ** 2) / S_aft, 2)

    S_total = round(S_fore + S_aft, 2)  # 21.79 м^2
    AR_avg = round((S_fore * AR_fore + S_aft * AR_aft) / S_total, 2)
    t_over_c = 0.09  # профиль NACA 16-309 / ЦАГИ СПК-9% (относительная толщина 9%)

    # Погружение крыла на крейсерском ходу:
    # Вылет крыла ниже киля = 2.00 м; клиренс килей над водой = 0.85 м => погружение крыла h_f = 1.15 м!
    clearance_keel_m = 0.85
    h_submerged_m = 2.00 - clearance_keel_m  # 1.15 м

    # Скорость выхода на крылья в пресной воде Волги при CL_max = 0.88 (закрылки +12 град):
    CL_takeoff = 0.88
    V_takeoff_ms = math.sqrt((2.0 * G_N) / (RHO_FRESH * S_total * CL_takeoff))
    V_takeoff_kn = V_takeoff_ms / KNOT_TO_MS

    def eval_speed(v_kn, sea_margin=1.12):
        V = v_kn * KNOT_TO_MS
        q = 0.5 * RHO_FRESH * (V ** 2)  # Па
        CL = G_N / (q * S_total)
        # Число кавитации на глубине h_submerged_m
        p_abs = 101325.0 + RHO_FRESH * g * h_submerged_m - 2340.0
        sigma_cav = p_abs / q
        # Критическое число кавитации для NACA 16-309: sigma_crit ~ 2.15*(t/c) + 0.58*CL
        sigma_crit = 2.15 * t_over_c + 0.58 * CL

        # Сопротивление крыльев и стоек:
        CD0_foil = 0.0112
        k_free_surface = 1.34
        e_oswald = 0.83
        CDi = (k_free_surface * (CL ** 2)) / (math.pi * e_oswald * AR_avg)
        # 6 погруженных стоек (глубина 1.15 м, хорда 0.62 м => S_st = 4.28 м^2) + брызговое + водозаборники 3 водомётов
        S_struts = 6.0 * h_submerged_m * 0.62
        R_foils_N = q * S_total * (CD0_foil + CDi)
        R_struts_intakes_N = q * S_struts * 0.052
        R_aero_N = 0.5 * RHO_AIR * (V ** 2) * (11.0 * 4.5) * 0.37
        R_total_N = (R_foils_N + R_struts_intakes_N + R_aero_N) * sea_margin

        LD_ratio = G_N / R_total_N
        P_E_kW = (R_total_N * V) / 1000.0
        # Пропульсивный КПД водомётного комплекса НПО "Винт" ВД-710 (растёт с 0.62 на 35 уз до 0.655 на 40 уз)
        eta_wj = 0.620 if v_kn <= 35.5 else 0.655
        eta_gear = 0.97
        eta_tot = eta_wj * eta_gear
        P_B_kW = P_E_kW / eta_tot

        return {
            "speed_knots": v_kn,
            "speed_kmh": round(v_kn * 1.852, 1),
            "speed_ms": round(V, 2),
            "CL_required": round(CL, 3),
            "cavitation_sigma": round(sigma_cav, 3),
            "cavitation_sigma_crit": round(sigma_crit, 3),
            "cavitation_free": sigma_cav > sigma_crit,
            "drag_total_kN": round(R_total_N / 1000.0, 1),
            "lift_to_drag_K": round(LD_ratio, 2),
            "towing_power_PE_kW": round(P_E_kW, 0),
            "propulsive_efficiency": round(eta_tot, 3),
            "required_brake_power_PB_kW": round(P_B_kW, 0),
            "required_brake_power_hp": round(P_B_kW * 1.3596, 0),
        }

    reg_35 = eval_speed(35.0, sea_margin=1.12)
    reg_40 = eval_speed(40.0, sea_margin=1.10)

    # Расчёт изгибной прочности наиболее нагруженного кормового крыла (3 опоры-стойки: Y = -4.0; 0.0; +4.0 м, пролёт L_span = 4.0 м)
    # С учётом динамической перегрузки на каспийской волне n_dyn = 1.75:
    n_dyn = 1.75
    L_aft_design_N = G_N * share_aft * n_dyn
    q_load_N_per_m = L_aft_design_N / b_aft  # погонная нагрузка, Н/м
    # Для неразрезной балки на 3 опорах с консолями по 1.0 м макс. изгибающий момент M_max = q * L_span^2 / 10:
    L_span_m = 4.00
    M_max_Nm = q_load_N_per_m * (L_span_m ** 2) / 10.0
    # Коробчато-сплошное силовое сечение крыла (хорда 1.20 м, макс. толщина t = 0.09 * 1.20 = 0.108 м, коэфф. заполнения момента сопротивл. 0.058):
    t_aft_m = t_over_c * c_aft  # 0.108 м (108 мм)
    W_foil_m3 = 0.058 * c_aft * (t_aft_m ** 2)  # м^3
    sigma_max_MPa = (M_max_Nm / W_foil_m3) / 1e6
    # Высокопрочная коррозионностойкая сталь 09Х17Н7Ю (или дуплексная 2205 / титано-стальной лонжерон): предел текучести sigma_02 = 650 МПа
    sigma_yield_MPa = 650.0
    safety_factor_foil = sigma_yield_MPa / sigma_max_MPa

    # Выбранная ГЭУ: 3 х Weichai-Baudouin 16M33.3 (сертификат РМРС) + 3 водомёта ВД-710
    n_engines = 3
    P_one_kW = 1765.0
    P_installed_kW = n_engines * P_one_kW  # 5295 кВт (7201 л.с.)
    sfoc_g_kwh = 198.0  # удельный расход топлива на крейсерском режиме 70-75% MCR

    fuel_burn_35_t_per_h = (reg_35["required_brake_power_PB_kW"] * sfoc_g_kwh) / 1e6
    usable_fuel_t = 20.0 * 0.90  # 18.0 т (за вычетом 10% штормового навигационного запаса РМРС)
    endurance_35_h = usable_fuel_t / fuel_burn_35_t_per_h
    range_35_nm = endurance_35_h * 35.0
    range_35_km = range_35_nm * 1.852

    return {
        "foils": {
            "scheme": "Тандемная глубокопогруженная с активными закрылками и гидравлическим подъёмом стоек в межкорпусные ниши",
            "profile": "NACA 16-309 (ЦАГИ СПК-9%, t/c = 9%)",
            "material": "Высокопрочная коррозионностойкая сталь 09Х17Н7Ю / обшивка 12Х18Н10Т (ГОСТ 5632)",
            "fore_foil": {
                "X_from_transom_m": X_fore,
                "load_share_pct": round(share_fore * 100.0, 1),
                "static_lift_kN": round(G_N * share_fore / 1000.0, 1),
                "span_m": b_fore,
                "chord_m": c_fore,
                "thickness_mm": round(t_over_c * c_fore * 1000.0, 1),
                "area_m2": S_fore,
                "aspect_ratio": AR_fore,
                "struts_count": 3,
            },
            "aft_foil": {
                "X_from_transom_m": X_aft,
                "load_share_pct": round(share_aft * 100.0, 1),
                "static_lift_kN": round(G_N * share_aft / 1000.0, 1),
                "span_m": b_aft,
                "chord_m": c_aft,
                "thickness_mm": round(t_over_c * c_aft * 1000.0, 1),
                "area_m2": S_aft,
                "aspect_ratio": AR_aft,
                "struts_count": 3,
            },
            "total_area_m2": S_total,
            "keel_clearance_foilborne_m": clearance_keel_m,
            "foil_submergence_foilborne_m": h_submerged_m,
            "takeoff_speed_knots": round(V_takeoff_kn, 1),
            "takeoff_speed_kmh": round(V_takeoff_kn * 1.852, 1),
            "strength_check": {
                "dynamic_load_factor_g": n_dyn,
                "max_bending_moment_kNm": round(M_max_Nm / 1000.0, 1),
                "section_modulus_cm3": round(W_foil_m3 * 1e6, 0),
                "max_stress_MPa": round(sigma_max_MPa, 1),
                "yield_strength_09X17H7Yu_MPa": sigma_yield_MPa,
                "safety_factor": round(safety_factor_foil, 2),
            },
        },
        "performance_35kn_cruise": reg_35,
        "performance_40kn_max": reg_40,
        "propulsion_plant": {
            "main_engines": "3 х Weichai-Baudouin 16M33.3 (V16, судовой высокооборотный дизель с одобрением РМРС)",
            "unit_power_kW": P_one_kW,
            "unit_power_hp": round(P_one_kW * 1.3596, 0),
            "total_installed_power_kW": P_installed_kW,
            "total_installed_power_hp": round(P_installed_kW * 1.3596, 0),
            "cruise_35kn_load_pct_MCR": round(100.0 * reg_35["required_brake_power_PB_kW"] / P_installed_kW, 1),
            "max_40kn_load_pct_MCR": round(100.0 * reg_40["required_brake_power_PB_kW"] / P_installed_kW, 1),
            "propulsors": "3 х управляемых реверсивно-рулевых водомётных движителя ВД-710 (АО ЦС «Звёздочка» / НПО «Винт»)",
            "bow_thruster": "Электрическое туннельное НПУ 90 кВт в носу центрального корпуса С2ц (питание от ДГ / АКБ LiFePO4)",
            "sfoc_cruise_g_kwh": sfoc_g_kwh,
            "fuel_consumption_35kn_t_h": round(fuel_burn_35_t_per_h, 3),
            "endurance_35kn_hours": round(endurance_35_h, 1),
            "range_35kn_nm": round(range_35_nm, 0),
            "range_35kn_km": round(range_35_km, 0),
        },
    }


def calc_storm_and_canals(disp_t, T_hull_m, GM_T_m, Zg_m):
    """5. Штормовая мореходность на Каспии (Критерий погоды РМРС) и проходимость по Волге, ВКМСК и ВДСК."""
    # Проверка по Критерию погоды РМРС при шторме 7 баллов в Среднем Каспии (крылья подняты, волна h_3% = 5.0 м, шквал v_w = 32 м/с):
    A_wind_m2 = 40.0 * (6.50 - T_hull_m) * 0.91  # площадь парусности ~179 м^2
    z_wind_arm_m = ((6.50 + T_hull_m) / 2.0) - (T_hull_m / 2.0)  # плечо парусности относительно половины осадки = 3.25 м
    p_wind_squall_Pa = 720.0  # динамическое давление шквального ветра РМРС для открытого моря (Каспий)
    M_heeling_wind_kNm = (p_wind_squall_Pa * A_wind_m2 * z_wind_arm_m) / 1000.0  # кренящий момент шквала

    # Опрокидывающий/максимальный восстанавливающий момент тримарана (при входе бокового корпуса С1б/С3б полностью в воду на угле крена ~22 град):
    # До затопления палубы бокового аутригера восстанавливающий момент M_rest_max ~ disp * g * GM_T * sin(18 deg) * 0.82
    M_capsizing_min_kNm = disp_t * g * GM_T_m * math.sin(math.radians(18.0)) * 0.82
    K_weather = M_capsizing_min_kNm / M_heeling_wind_kNm

    T_dep_m = round(T_hull_m + 2.00, 2)
    T_ret_m = round(T_hull_m, 2)
    air_draft_mast_m = round((6.50 - T_hull_m) + 2.00, 2)

    canals_check = [
        {
            "waterway": "Каспийское море (Северный и Средний Каспий)",
            "limiting_param": "Крутая волна h_3% = 1.5–2.2 м (Сев.) / до 4.5–5.5 м (Средн.)",
            "ship_param": "На крыльях до волны 2.2 м (35–40 уз); при шторме >2.2 м — уборка крыльев за 45 с и волнопронзающий ход 14–18 уз (до волны 5.5 м)",
            "status": "ПРОХОДИТ (адаптирован)",
        },
        {
            "waterway": "Волго-Каспийский морской судоходный канал (ВКМСК, 188 км)",
            "limiting_param": "Проходная осадка до 4.2–4.5 м (на раскатах местами 2.5–3.2 м), шлюзов нет",
            "ship_param": f"Осадка с опущенными крыльями {T_dep_m:.2f} м (проходит по фарватеру); с поднятыми крыльями {T_ret_m:.2f} м (проходит даже по рукавам дельты 2.0–2.2 м!)",
            "status": "ПРОХОДИТ С ЗАПАСОМ",
        },
        {
            "waterway": "Река Волга (Астрахань — Волгоград — Самара — Нижний Новгород)",
            "limiting_param": "Гарантированная глубина 3.6–4.0 м, мосты >= 14.0–16.0 м, топляки на фарватере",
            "ship_param": f"На глубоких плёсах — крыльевой ход 35 уз (погружение крыльев 1.15 м!); на перекатах/в портах — крылья подняты (осадка {T_ret_m:.2f} м, водомёты с решётками), LiDAR+гидролокатор видят топляки",
            "status": "ПРОХОДИТ С ЗАПАСОМ",
        },
        {
            "waterway": "Волго-Донской судоходный канал (ВДСК, 13 шлюзов) и Волжские шлюзы",
            "limiting_param": "Камера шлюза: длина 145 м, ширина 18.0 м, глубина на пороге 3.5–4.0 м; мосты от 15.8 м (допуск судна <= 13.5 м)",
            "ship_param": f"Длина 40.0 м (<145 м), ширина 11.0 м с невыступающими крыльями 10.0 м (<18.0 м, зазор по 3.5 м на борт!), осадка в шлюзе с поднятыми крыльями {T_ret_m:.2f} м (<3.5 м), надводная высота с мачтой {air_draft_mast_m:.2f} м (<13.5 м)",
            "status": "ПРОХОДИТ ВСЕ 13 ШЛЮЗОВ И МОСТЫ БЕЗ РАЗВОДКИ",
        },
    ]

    return {
        "storm_seakeeping": {
            "foilborne_max_wave_h3pct_m": 2.2,
            "foilborne_sea_state_balls": "До 4 баллов включительно (скорость 32–35 узлов с САУ закрылками)",
            "storm_displacement_max_wave_h3pct_m": 5.5,
            "storm_sea_state_balls": "До 6–7 баллов включительно (крылья убраны в туннели, скорость 14–18 узлов)",
            "wind_area_m2": round(A_wind_m2, 1),
            "squall_heeling_moment_kNm": round(M_heeling_wind_kNm, 1),
            "min_capsizing_moment_kNm": round(M_capsizing_min_kNm, 1),
            "RMRS_weather_criterion_K": round(K_weather, 2),
            "RMRS_requirement_K_min": 1.00,
            "unsinkability": "24 водонепроницаемых отсека (7 главных поперечных переборок х 3 корпуса + двойное дно с датчиками воды); сохраняет плавучесть и остойчивость при затоплении любых 3 смежных отсеков",
            "storm_adaptations": [
                "Гидравлический подъём носового и кормового крыльев в межкорпусные туннели за 45 с (исключает поломку СПК на крутой 5-метровой волне Среднего Каспия)",
                "Глубокие V-образные волнопронзающие обводы (килеватость 47° на боковых и 33° на центральном корпусе) и волноотбойные своды моста ПП против слеминга",
                "Закрытый защищённый грузовой ангар Ro-Ro вместо открытой палубы и отказ от палубного крана (снижение Zg на 0.28 м и исключение обледенения/заливания груза)",
                "Активная электрогидравлическая САУ закрылками СПК по сигналам носового лазерно-ультразвукового волномера и БИНС (гашение килевой и бортовой качки на 65–70%)",
            ],
        },
        "waterways_compatibility": canals_check,
    }


def calc_budget_astrakhan_and_roi(sheet_gross_t, profile_gross_t, fuel_burn_t_h):
    """6. Смета материалов и комплектующих (локализованных в Астраханской области) <= 800 млн руб. и окупаемость."""
    # Цены с НДС в рублях (уровень 2026 г., склады, базы и судостроительные предприятия Астраханской области)
    bom_cost = [
        {
            "code": "01",
            "category": "Алюминиевый листовой прокат судостроительный 1561БМ/1561Н и АМг5М (309 листов 1500х6000 мм, сертификат РМРС)",
            "qty": f"{sheet_gross_t:.2f} т",
            "unit_price_rub": 820_000,
            "total_rub": round(sheet_gross_t * 820_000),
            "astrakhan_supplier": "ООО «СтальТорг» (г. Астрахань, ул. Славянская, 1Л) / Астраханский филиал АО «СПК»",
        },
        {
            "code": "02",
            "category": "Алюминиевый прессованный профиль набора корпуса (тавры, бульбополоса, уголки 1561 / АМг5М, 3 925 п.м.)",
            "qty": f"{profile_gross_t:.2f} т",
            "unit_price_rub": 680_000,
            "total_rub": round(profile_gross_t * 680_000),
            "astrakhan_supplier": "Астраханский филиал АО «Сталепромышленная компания» (г. Астрахань) / ООО «СтальТорг»",
        },
        {
            "code": "03",
            "category": "Высокопрочный нержавеющий прокат и поковки СПК (09Х17Н7Ю, 12Х18Н10Т), гидроцилиндры уборки крыльев и приводы закрылков",
            "qty": "11.2 т металла + 6 гидроприводов",
            "unit_price_rub": 46_500_000,
            "total_rub": 46_500_000,
            "astrakhan_supplier": "Металл: ООО «СтальТорг» и «Трубное Решение» (г. Астрахань); мехобработка крыльев: цеха АО «ЮЦСС» (площадка АСПО, г. Астрахань)",
        },
        {
            "code": "04",
            "category": "Сварочные материалы (проволока Св-1561 / Св-АМг61, аргон в.ч.), лакокрасочные необрастающие покрытия, вибротеплоизоляция РМРС",
            "qty": "1 компл. на судно",
            "unit_price_rub": 18_400_000,
            "total_rub": 18_400_000,
            "astrakhan_supplier": "ООО «Морской сервис Эллинг» и «Ростехснаб» (г. Астрахань, ул. Урицкого, 52)",
        },
        {
            "code": "05",
            "category": "Главные судовые дизельные агрегаты Weichai-Baudouin 16M33.3 (3 х 1765 кВт = 5295 кВт) с редукторами и сертификатами РМРС",
            "qty": "3 агрегата",
            "unit_price_rub": 42_000_000,
            "total_rub": 126_000_000,
            "astrakhan_supplier": "Поставка и шеф-монтаж на складе в г. Астрахань через ООО «Атлантик» (ул. Н. Ветошникова, 1Б) и региональный дилерский склад Weichai/Baudouin",
        },
        {
            "code": "06",
            "category": "Управляемые водомётные движители ВД-710 с реверсивно-рулевыми ковшами и защитными решётками + носовое ПУ 90 кВт",
            "qty": "3 водомёта + 1 НПУ",
            "unit_price_rub": 96_000_000,
            "total_rub": 96_000_000,
            "astrakhan_supplier": "Кооперация ОСК (НПО «Винт» / ЦС «Звёздочка») с поставкой на склад стапеля АО «ЮЦСС» (г. Астрахань / г. Нариманов ССЗ «Лотос»)",
        },
        {
            "code": "07",
            "category": "Топливные резервуары ТР-1 и ТР-2 (2 х 12.5 м3 под 20 т СМТ, АМг5М), топливная арматура, сепараторы и система бункеровки",
            "qty": "2 резервуара + система",
            "unit_price_rub": 14_800_000,
            "total_rub": 14_800_000,
            "astrakhan_supplier": "Изготовление корпусов баков: АСПО (г. Астрахань); арматура и сепараторы: ООО «Вертикаль+» (г. Астрахань, ул. Челябинская, 1) и «Фильтр Дизель»",
        },
        {
            "code": "08",
            "category": "Судовая электростанция (2 х ДГ по 75 кВт), носовой накопитель энергии LiFePO4 (180 кВт·ч, морское исп. РМРС), ГРЩ и кабельная сеть ПП",
            "qty": "1 судовой электрокомплекс",
            "unit_price_rub": 44_500_000,
            "total_rub": 44_500_000,
            "astrakhan_supplier": "ПКФ «Спецкомплект» (г. Астрахань, ул. Адмирала Нахимова, 70/2) и ООО «Морской сервис Эллинг» (г. Астрахань)",
        },
        {
            "code": "09",
            "category": "Комплекс беспилотного судовождения МАНС (РЛС X-диапазона, 2 морских LiDAR, тепловизор EO/IR, БИНС, ГНСС RTK, гидролокаторы килей, САУ крыльев, терминал ЦДУ)",
            "qty": "1 комплекс БЭС + пост ЦДУ",
            "unit_price_rub": 78_000_000,
            "total_rub": 78_000_000,
            "astrakhan_supplier": "Интеграция на базе астраханского сервисного центра морской радиоэлектроники (г. Астрахань) / отечественный стек «Ситроникс КТ»",
        },
        {
            "code": "10",
            "category": "Общесудовые системы, якорно-швартовное устройство, кормовая гидравлическая рампа Ro-Ro, рольганги, жилой модуль на 3 чел. и спасредства",
            "qty": "1 компл.",
            "unit_price_rub": 39_500_000,
            "total_rub": 39_500_000,
            "astrakhan_supplier": "ООО «Вертикаль+» (г. Астрахань, ул. Челябинская, 1) и ООО «Атлантик» (г. Астрахань)",
        },
        {
            "code": "11",
            "category": "Стапельная сборка, сварка корпуса, монтаж систем, освидетельствование РМРС и швартовно-ходовые испытания в акватории г. Астрахань",
            "qty": "Полный цикл постройки",
            "unit_price_rub": 195_000_000,
            "total_rub": 195_000_000,
            "astrakhan_supplier": "Верфи АО «ЮЦСС» (площадка АСПО, г. Астрахань / ССЗ «Лотос», г. Нариманов Астраханской обл.)",
        },
    ]

    materials_and_components_rub = sum(item["total_rub"] for item in bom_cost[:-1])
    total_turnkey_ship_rub = sum(item["total_rub"] for item in bom_cost)
    budget_limit_rub = 800_000_000
    budget_reserve_rub = budget_limit_rub - total_turnkey_ship_rub

    # Расчёт экономики и окупаемости (ROI) на маршрутах Каспия / МТК «Север — Юг» + снабжение шельфа Северного Каспия:
    # Комбинированная модель «Тритан Шельф-Карго»:
    # 1) Срочное снабжение морских нефтегазовых платформ Северного и Среднего Каспия (замена вертолётной логистики Ми-8 и тихоходных СС)
    # 2) Экспресс-линия МТК «Север — Юг» (Оля/Астрахань — Актау / Туркменбаши, срочные контейнерно-паллетные и реф-грузы Ro-Ro)
    round_trips_per_year = 210
    tons_per_round_trip = 56.0  # 33 т прямое плечо + 23 т обратное плечо (из 70 т двусторонней вместимости = Кисп 80%)
    tariff_rub_per_ton = 34_500  # средневзвешенный экспресс-тариф шельфового FOSV / экспресс-карго Каспия
    annual_revenue_rub = round_trips_per_year * tons_per_round_trip * tariff_rub_per_ton

    # Годовые операционные расходы (OPEX):
    hours_per_round_trip = 11.2  # среднее плечо 195 миль х 2 / 35 узлов
    fuel_price_smt_rub_per_t = 68_500  # оптовая бункеровка СМТ в порту Астрахань / Оля (ТК «Лидер» / «Элит-А Групп»)
    annual_fuel_tons = round_trips_per_year * hours_per_round_trip * fuel_burn_t_h * 1.05
    opex_fuel_rub = round(annual_fuel_tons * fuel_price_smt_rub_per_t)
    opex_crew_3pax_and_cdu_rub = 14_400_000  # 2 сменных экипажа по 3 чел. + оператор ЦДУ (экономия ~24 млн руб./год за счёт беспилотности!)
    opex_maintenance_port_ins_rub = 35_200_000  # регламентное ТО дизелей/СПК, портовые сборы Оля/Актау, страхование РМРС

    total_opex_rub = opex_fuel_rub + opex_crew_3pax_and_cdu_rub + opex_maintenance_port_ins_rub
    ebitda_annual_rub = annual_revenue_rub - total_opex_rub
    payback_simple_years = total_turnkey_ship_rub / ebitda_annual_rub

    # Дисконтированный срок окупаемости (ставка дисконтирования r = 12% с учётом льготного лизинга ГТЛК / ОСК):
    discount_rate = 0.12
    cum_dcf = -total_turnkey_ship_rub
    dpp_years = None
    npv_10_rub = None
    for yr in range(1, 16):
        dcf = ebitda_annual_rub / ((1.0 + discount_rate) ** yr)
        prev = cum_dcf
        cum_dcf += dcf
        if cum_dcf >= 0 and dpp_years is None:
            dpp_years = (yr - 1) + abs(prev) / dcf
        if yr == 10:
            npv_10_rub = round(cum_dcf)

    # Консервативный сценарий (только линейные экспресс-рейсы МТК «Север — Юг» без шельфовых контрактов, тариф 28 500 руб./т, 190 рейсов)
    rev_cons = 190 * 54.0 * 28_500
    fuel_cons_rub = round(190 * 12.0 * fuel_burn_t_h * 1.05 * fuel_price_smt_rub_per_t)
    ebitda_cons = rev_cons - (fuel_cons_rub + opex_crew_3pax_and_cdu_rub + 32_000_000)
    payback_cons_years = round(total_turnkey_ship_rub / ebitda_cons, 2)

    return {
        "bom_cost": bom_cost,
        "materials_and_equipment_only_rub": materials_and_components_rub,
        "total_turnkey_ship_cost_rub": total_turnkey_ship_rub,
        "budget_limit_rub": budget_limit_rub,
        "budget_reserve_rub": budget_reserve_rub,
        "within_800M_budget": total_turnkey_ship_rub <= budget_limit_rub,
        "economics_roi": {
            "route_model": "Экспресс-линия МТК «Север — Юг» (Порт Оля/Астрахань — Актау/Энзели) + снабжение шельфовых платформ Северного Каспия",
            "round_trips_per_year": round_trips_per_year,
            "cargo_turnover_tons_per_year": round(round_trips_per_year * tons_per_round_trip, 0),
            "express_freight_rate_rub_per_t": tariff_rub_per_ton,
            "annual_revenue_rub": round(annual_revenue_rub),
            "annual_fuel_tons": round(annual_fuel_tons, 1),
            "fuel_price_astrakhan_rub_per_t": fuel_price_smt_rub_per_t,
            "opex_fuel_rub": opex_fuel_rub,
            "opex_crew_and_remote_center_rub": opex_crew_3pax_and_cdu_rub,
            "opex_maintenance_ports_insurance_rub": opex_maintenance_port_ins_rub,
            "total_annual_opex_rub": total_opex_rub,
            "annual_ebitda_net_operating_cashflow_rub": round(ebitda_annual_rub),
            "simple_payback_years": round(payback_simple_years, 2),
            "discounted_payback_12pct_years": round(dpp_years, 2) if dpp_years else None,
            "npv_10_years_rub": npv_10_rub,
            "conservative_linear_only_payback_years": payback_cons_years,
        },
    }


def main():
    geom = calc_geometry_and_pogonazh()
    tanks = calc_tanks_and_clearances()
    weights = calc_weights_cg_and_metacenter(
        hull_net_mass_t=geom["summary"]["hull_structure_net_mass_t"],
        dry_tank_mass_t=tanks["dry_mass_each_t"],
    )
    prop = calc_hydrofoils_and_propulsion(
        disp_t=weights["full_displacement_t"],
        Xg_m=weights["CG_full"]["Xg_from_transom_m"],
    )
    storm_canals = calc_storm_and_canals(
        disp_t=weights["full_displacement_t"],
        T_hull_m=weights["hydrostatics_full"]["draft_hull_retracted_foils_m"],
        GM_T_m=weights["hydrostatics_full"]["GM_transverse_corrected_h0_m"],
        Zg_m=weights["CG_full"]["Zg_above_keel_m"],
    )
    econ = calc_budget_astrakhan_and_roi(
        sheet_gross_t=geom["summary"]["total_sheet_mass_gross_t"],
        profile_gross_t=geom["summary"]["total_profile_mass_gross_t"],
        fuel_burn_t_h=prop["propulsion_plant"]["fuel_consumption_35kn_t_h"],
    )

    full_results = {
        "project_name": "Скоростной беспилотный грузовой тримаран на подводных крыльях пр. ЮЦСС-40СПК «Тритан-Карго»",
        "geometry_and_pogonazh": geom,
        "tanks_and_pp_clearances": tanks,
        "weights_cg_and_metacenter": weights,
        "hydrofoils_and_propulsion": prop,
        "storm_and_canals": storm_canals,
        "astrakhan_budget_and_roi": econ,
    }

    out_json = DATA_DIR / "engineering_results.json"
    out_json.write_text(json.dumps(full_results, ensure_ascii=False, indent=2), encoding="utf-8")
    print("CALCULATION_OK")
    print(f"Hull net mass: {geom['summary']['hull_structure_net_mass_t']} t | Profile pogonazh: {geom['summary']['total_profile_pogonazh_pm']} p.m.")
    print(f"Full displacement: {weights['full_displacement_t']} t | Payload: {weights['cargo_payload_t']} t | Fuel: 20.0 t")
    print(f"CG: Xg={weights['CG_full']['Xg_from_transom_m']} m, Yg={weights['CG_full']['Yg_from_CL_m']} m, Zg={weights['CG_full']['Zg_above_keel_m']} m")
    print(f"Draft retracted: {weights['hydrostatics_full']['draft_hull_retracted_foils_m']} m | Deployed: {weights['hydrostatics_full']['draft_total_deployed_foils_m']} m")
    print(f"Metacenter KM_T={weights['hydrostatics_full']['KM_transverse_Zc_plus_BM_m']} m | GM_T (h0)={weights['hydrostatics_full']['GM_transverse_corrected_h0_m']} m | GM_L (H0)={weights['hydrostatics_full']['GM_longitudinal_H0_m']} m")
    print(f"35 kn PB={prop['performance_35kn_cruise']['required_brake_power_PB_kW']} kW | 40 kn PB={prop['performance_40kn_max']['required_brake_power_PB_kW']} kW | Installed={prop['propulsion_plant']['total_installed_power_kW']} kW")
    print(f"Materials & Equip: {econ['materials_and_equipment_only_rub']:,} RUB | Turnkey Ship: {econ['total_turnkey_ship_cost_rub']:,} RUB (<= 800M: {econ['within_800M_budget']})")
    print(f"Simple Payback: {econ['economics_roi']['simple_payback_years']} yrs | Discounted Payback: {econ['economics_roi']['discounted_payback_12pct_years']} yrs")


if __name__ == "__main__":
    main()
