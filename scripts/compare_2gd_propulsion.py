# -*- coding: utf-8 -*-
"""
Сравнительный инженерно-экономический расчёт двухдвигательной ГЭУ (2 x ГД)
для тримарана на подводных крыльях пр. ЮЦСС-40СПК «Тритан-Карго» (Каспийское море):
  Вариант А: 2 x Weichai-Baudouin 16M55 (2 x 2940 кВт) + 2 x водомёта класса ВД-850 (НПО «Винт» / ОСК)
  Вариант Б: 2 x Weichai-Baudouin 16M55 (2 x 2940 кВт) + 2 x суперкавитирующих винта (СКВ) в Z-колонках СПК

Базовые габариты, корпус, СПК и локализация поставщиков в Астраханской области
взяты из GEMINI.md и scripts/calculations_engine.py.
Рабочий диапазон скоростей: 35–45 узлов. Целевой бюджет <= 800 млн руб., окупаемость ~2 года.
"""

import json
import math
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
DATA_DIR = PROJECT_ROOT / "calculations"
DATA_DIR.mkdir(parents=True, exist_ok=True)

g = 9.81
RHO_CASPIAN = 1011.0     # кг/м^3 (Каспийское море, 11-13 промилле)
RHO_FRESH = 1000.0       # кг/м^3 (дельта Волги / ВКМСК)
RHO_AIR = 1.225          # кг/м^3
RHO_FUEL_SMT = 840.0     # кг/м^3
KNOT_TO_MS = 0.514444

# Базовые данные из engineering_results.json / GEMINI.md
BASE_HULL_NET_T = 65.42
BASE_SHEET_GROSS_T = 50.17
BASE_PROFILE_GROSS_T = 19.47
BASE_DRY_TANKS_T = 1.68  # 2 x 0.66 + 0.36 арматура


def calc_weights_and_hydrostatics(variant: str):
    """Пересчёт нагрузки масс, ЦТ, осадки и метацентрической высоты для 2-двигательной компоновки (С1б и С3б)."""
    # 2 x Weichai-Baudouin 16M55 (сухая масса 11.5 т/шт) + 2 облегчённых судовых редуктора (1.05 т/шт)
    # Экономия массы на отказе от 3-го МО (трубопроводы, газовыхлоп, фундамент, автоматика): -1.70 т
    engines_2_mass_t = 23.40  # 2 x 11.5 (с облегчённой комплектацией + редуктор - экономия 3-го МО)
    # Размещение 2 двигателей симметрично в боковых корпусах С1б (Y=+4.0 м) и С3б (Y=-4.0 м) на X=7.8 м

    if variant == "waterjet":
        propulsor_name = "2 x водомёта класса 2940 кВт (НПО «Винт» / ОСК) с РРУ и водоводами в кормовых стойках"
        propulsor_mass_t = 4.60   # легче 3 х ВД-710 (5.40 т) на 0.80 т
        propulsor_x_m = 2.40
        propulsor_z_m = 1.40
        aft_foil_mass_t = 5.35    # усиление 2 боковых стоек под водозаборные каналы (+0.20 т)
        extra_draft_retracted_m = 0.00
    else:
        propulsor_name = "2 x суперкавитирующих гребных винта (СКВ, бронза/сталь) на угловых Z-колонках + 2 пера руля"
        propulsor_mass_t = 6.20   # угловые редукторы в гондолах, вертикальные валы, винты, рулевые машины
        propulsor_x_m = 4.80
        propulsor_z_m = 0.55
        aft_foil_mass_t = 5.55    # усиление стоек и редукторных гондол (+0.40 т)
        extra_draft_retracted_m = 0.35  # гондолы/рули выступают ниже ОЛ даже при частичном подъёме

    lightship_items = [
        {"name": "Корпус тримарана (сплав 1561/АМг5М), оптим. под 2 МО (-1.4 т на фундаменте С2ц)", "m": BASE_HULL_NET_T - 1.40, "x": 19.2, "y": 0.0, "z": 3.18},
        {"name": "Носовое крыльевое устройство (NACA 16-308, сталь 09Х17Н7Ю, 3 стойки, гидроподъём)", "m": 4.25, "x": 28.5, "y": 0.0, "z": -0.45},
        {"name": "Кормовое крыльевое устройство с усиленными боковыми стойками и гидроподъёмом", "m": aft_foil_mass_t, "x": 8.7, "y": 0.0, "z": -0.45},
        {"name": "Главные дизели 2 x Weichai-Baudouin 16M55 (2 x 2940 кВт = 5880 кВт) с редукторами в С1б/С3б", "m": engines_2_mass_t, "x": 7.8, "y": 0.0, "z": 2.25},
        {"name": propulsor_name, "m": propulsor_mass_t, "x": propulsor_x_m, "y": 0.0, "z": propulsor_z_m},
        {"name": "Топливные резервуары сухие ТР-1 и ТР-2 (2 x 12.5 м3, АМг5М)", "m": BASE_DRY_TANKS_T, "x": 17.5, "y": 0.0, "z": 2.70},
        {"name": "Дизель-генераторы (2 x 75 кВт), ГРЩ и кабельная сеть ПП", "m": 3.10, "x": 14.0, "y": 0.0, "z": 2.95},
        {"name": "Носовой энергоблок LiFePO4 (180 кВт·ч) и стойки САУ СПК", "m": 2.45, "x": 36.2, "y": 0.0, "z": 2.60},
        {"name": "Комплекс беспилотного судовождения МАНС (РЛС, 2 LiDAR, EO/IR, БИНС, сонары)", "m": 0.85, "x": 34.0, "y": 0.0, "z": 5.20},
        {"name": "НПУ 90 кВт, якорно-швартовное и общесудовые системы", "m": 3.30, "x": 24.5, "y": 0.0, "z": 1.90},
        {"name": "Жилой модуль на 3 чел., климат-контроль, рольганги палубы", "m": 3.30, "x": 26.0, "y": 0.0, "z": 4.85},
    ]

    m_light = sum(i["m"] for i in lightship_items)

    # Переменные грузы (по ТЗ GEMINI.md: 35 т груза + 20 т СМТ + 1.5 т экипаж/снабжение = 56.5 т DWT)
    deadweight_items = [
        {"name": "Топливо СМТ в ТР-1 (левый борт С1б)", "m": 10.0, "x": 17.5, "y": +4.0, "z": 2.70},
        {"name": "Топливо СМТ в ТР-2 (правый борт С3б)", "m": 10.0, "x": 17.5, "y": -4.0, "z": 2.70},
        {"name": "Полезный груз Ro-Ro (8 модулей / паллет-контейнеры)", "m": 35.0, "x": 19.2, "y": 0.0, "z": 4.95},
        {"name": "Экипаж (3 чел.), пресная вода и снабжение", "m": 1.5, "x": 25.0, "y": 0.0, "z": 4.20},
    ]
    all_full = lightship_items + deadweight_items
    disp_full_t = sum(i["m"] for i in all_full)
    Xg = sum(i["m"] * i["x"] for i in all_full) / disp_full_t
    Zg = sum(i["m"] * i["z"] for i in all_full) / disp_full_t

    # Гидростатика корпуса (бисекция по осадке T от ОЛ килей)
    V_req_m3 = (disp_full_t * 1000.0) / RHO_CASPIAN
    V_foils_m3 = 1.40

    def submerged_props(T):
        if T <= 1.60:
            b_c = 5.0 * (T / 1.60)
            b_s = 3.0 * (T / 1.60)
            A_sec_c = 0.5 * b_c * T
            A_sec_s = 0.5 * b_s * T
            zc_hull = (2.0 / 3.0) * T
        else:
            b_c = 5.0
            b_s = 3.0
            A_sec_c = 0.5 * 5.0 * 1.60 + 5.0 * (T - 1.60)
            A_sec_s = 0.5 * 3.0 * 1.60 + 3.0 * (T - 1.60)
            zc_hull = (4.0 * (2.0 / 3.0 * 1.60) + 5.0 * (T - 1.60) * (1.60 + 0.5 * (T - 1.60))) / A_sec_c

        vol_c = A_sec_c * 40.0 * 0.78
        vol_s = A_sec_s * 38.0 * 0.74
        vol_tot = vol_c + 2.0 * vol_s + V_foils_m3
        zc_tot = ((vol_c + 2.0 * vol_s) * zc_hull + V_foils_m3 * (-1.1)) / vol_tot

        Awl_c = 0.83 * 39.2 * b_c
        Awl_s = 0.79 * 36.8 * b_s
        Awl_tot = Awl_c + 2.0 * Awl_s
        Ix_tot = 0.064 * 39.2 * (b_c ** 3) + 2.0 * (0.064 * 36.8 * (b_s ** 3) + Awl_s * (4.0 ** 2))
        return vol_tot, zc_tot, Ix_tot

    lo, hi = 0.5, 2.45
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        if submerged_props(mid)[0] < V_req_m3:
            lo = mid
        else:
            hi = mid
    T_hull = 0.5 * (lo + hi)
    V_disp, Zc, Ix = submerged_props(T_hull)
    BM_T = Ix / V_disp
    i_fs = 2.0 * (4.98 * (1.788 ** 3) / 12.0)
    delta_fs = (RHO_FUEL_SMT / RHO_CASPIAN) * (i_fs / V_disp)
    GM_T = Zc + BM_T - Zg - delta_fs

    # Проверка зазора над ГД Weichai-Baudouin 16M55 в боковых корпусах С1б и С3б:
    # Высота ГД = 2.48 м, фундамент Z = 1.15 м -> Z_top = 3.63 м; потолок ПП Z = 3.88 м -> зазор 25.0 см >= 10 см!
    engine_air_gap_cm = round((3.88 - (1.15 + 2.48)) * 100.0, 1)

    return {
        "lightship_mass_t": round(m_light, 2),
        "deadweight_t": 56.50,
        "cargo_payload_t": 35.0,
        "full_displacement_t": round(disp_full_t, 2),
        "Xg_m": round(Xg, 2),
        "Zg_m": round(Zg, 2),
        "draft_retracted_m": round(T_hull + extra_draft_retracted_m, 2),
        "draft_deployed_m": round(T_hull + 2.00 + (0.20 if variant == "propeller" else 0.0), 2),
        "GM_T_m": round(GM_T, 2),
        "engine_air_gap_cm": engine_air_gap_cm,
        "clearance_ok": engine_air_gap_cm >= 10.0,
    }


def eval_hydrodynamics_curve(disp_t: float, variant: str):
    """
    Расчёт буксировочного сопротивления, кавитации, пропульсивного КПД и потребной мощности
    в диапазоне 25–45 узлов (выделенный рабочий диапазон: 35–45 узлов) для Каспийского моря.
    """
    G_N = disp_t * 1000.0 * g
    # Сопротивление крыльев (согласовано с базовой моделью calculations_engine.py, но оптимизировано под 35-45 уз)
    S_total = 22.40       # м^2 (НК 10.08 м^2 + КК 12.32 м^2)
    AR_avg = 8.35
    t_over_c = 0.08
    h_submerged_m = 1.15  # погружение крыла при клиренсе килей 0.85 м
    P_installed_kW = 2.0 * 2940.0  # 5880 кВт (2 x Weichai-Baudouin 16M55)
    sfoc_min = 192.0      # г/кВт·ч (Weichai-Baudouin 16M55 HPCR 2200 бар)

    # Скорость выхода на крылья (CL_max = 0.90 с закрылками, Каспийское море)
    V_takeoff_kn = math.sqrt((2.0 * G_N) / (RHO_CASPIAN * S_total * 0.90)) / KNOT_TO_MS

    speeds = [25, 28, 30, 32, 35, 38, 40, 42, 45]
    curve = []

    for v_kn in speeds:
        V = v_kn * KNOT_TO_MS
        q = 0.5 * RHO_CASPIAN * (V ** 2)
        CL = G_N / (q * S_total)

        # Кавитация крыла
        p_abs = 101325.0 + RHO_CASPIAN * g * h_submerged_m - 2340.0
        sigma_foil = p_abs / q
        sigma_foil_crit = 2.10 * t_over_c + 0.56 * CL

        # Сопротивление крыльев
        CD0_foil = 0.0104
        CDi = (1.33 * (CL ** 2)) / (math.pi * 0.84 * AR_avg)
        R_foils_N = q * S_total * (CD0_foil + CDi)

        # Сопротивление 6 стоек + специфика движителя (2 водозаборника vs 2 гондолы Z-колонок + 2 пера руля)
        S_struts = 6.0 * h_submerged_m * 0.59  # 4.071 м^2
        if variant == "waterjet":
            # 2 профилированных водозаборника в боковых стойках (на 1 водозаборник меньше, чем в 3-ГД базе!)
            R_appendages_N = q * S_struts * 0.045
            # Пропульсивный КПД 2-водомётного комплекса (растёт с 25 до 45 уз за счёт скоростного напора)
            # 25 kn: 0.525 -> 35 kn: 0.620 -> 40 kn: 0.652 -> 45 kn: 0.675
            eta_propulsor = 0.525 + 0.165 * (1.0 - math.exp(-((v_kn - 22.0) / 14.0)))
            eta_trans = 0.975  # прямой редуктор на импеллер
            sigma_prop = sigma_foil * 1.45
            cav_risk = "Низкий" if v_kn <= 42 else "Умеренный (контролируемый)"
        else:
            # 2 обтекаемые гондолы Z-колонок + 2 пера руля (+~4.5% сопротивления на 35-45 уз)
            R_appendages_N = q * S_struts * 0.045 + q * 0.30 * 0.090
            # КПД суперкавитирующего винта (СКВ): пик ~0.685 на 32-35 уз (выше водомёта!),
            # затем спад к 40-45 уз из-за развитой суперкавитации
            if v_kn <= 35:
                eta_propulsor = 0.655 + 0.030 * ((v_kn - 25.0) / 10.0)
            else:
                eta_propulsor = 0.685 - 0.095 * (((v_kn - 35.0) / 10.0) ** 1.20)
            eta_trans = 0.945  # угловая Z-передача (2 конические пары)
            v_tip = math.hypot(V, 1.85 * V)
            sigma_prop = p_abs / (0.5 * RHO_CASPIAN * (v_tip ** 2))
            if v_kn < 34:
                cav_risk = "Начальная"
            elif v_kn <= 40:
                cav_risk = "Развитая (режим СКВ)"
            else:
                cav_risk = "Глубокая суперкавитация"

        R_aero_N = 0.5 * RHO_AIR * (V ** 2) * (11.0 * 4.5) * 0.37
        sea_margin = 1.10  # Каспийское море (рабочее волнение 2-3 балла)
        R_total_N = (R_foils_N + R_appendages_N + R_aero_N) * sea_margin

        P_E_kW = (R_total_N * V) / 1000.0
        eta_total = eta_propulsor * eta_trans
        P_B_kW = P_E_kW / eta_total
        load_pct = (P_B_kW / P_installed_kW) * 100.0

        # Удельный расход топлива растёт вне зоны оптимума 65-85% MCR
        sfoc = sfoc_min * (1.0 + 0.00018 * ((load_pct - 75.0) ** 2))
        fuel_t_h = (P_B_kW * sfoc) / 1e6
        # Дальность по запасу 18 т (90% от 20 т СМТ)
        range_nm = (18.0 / fuel_t_h) * v_kn

        curve.append({
            "speed_kn": v_kn,
            "speed_kmh": round(v_kn * 1.852, 1),
            "drag_kN": round(R_total_N / 1000.0, 1),
            "PE_kW": round(P_E_kW, 0),
            "eta_propulsor": round(eta_propulsor, 3),
            "eta_trans": round(eta_trans, 3),
            "eta_total": round(eta_total, 3),
            "PB_kW": round(P_B_kW, 0),
            "load_pct_MCR": round(load_pct, 1),
            "feasible_2x2940kW": P_B_kW <= P_installed_kW,
            "sfoc_g_kwh": round(sfoc, 1),
            "fuel_t_h": round(fuel_t_h, 3),
            "fuel_kg_per_nm": round((fuel_t_h * 1000.0) / v_kn, 2),
            "range_nm": round(range_nm, 0),
            "sigma_foil": round(sigma_foil, 3),
            "sigma_foil_crit": round(sigma_foil_crit, 3),
            "sigma_prop": round(sigma_prop, 3),
            "cavitation_regime": cav_risk,
        })

    # Расчёт максимальной достижимой скорости при 100% MCR (5880 кВт) линейной интерполяцией
    v_max_kn = 45.0
    for i in range(len(curve) - 1):
        p1, p2 = curve[i]["PB_kW"], curve[i + 1]["PB_kW"]
        if p1 <= P_installed_kW < p2:
            frac = (P_installed_kW - p1) / (p2 - p1)
            v_max_kn = curve[i]["speed_kn"] + frac * (curve[i + 1]["speed_kn"] - curve[i]["speed_kn"])
            break
    if curve[-1]["PB_kW"] <= P_installed_kW:
        v_max_kn = 45.0 + (P_installed_kW - curve[-1]["PB_kW"]) / 380.0

    return {
        "installed_power_kW": P_installed_kW,
        "installed_power_hp": round(P_installed_kW * 1.3596, 0),
        "takeoff_speed_kn": round(V_takeoff_kn, 1),
        "max_speed_kn": round(v_max_kn, 1),
        "curve": curve,
    }


def calc_capex_opex_roi(variant: str, hydro: dict):
    """Смета <= 800 млн руб. (100% поставщики Астраханской обл.) и выход на окупаемость ~2 года на Каспии."""
    # Общие статьи сметы из calculations/bom_astrakhan_specification.csv (цены 2026 с НДС, Астраханская обл.)
    al_sheets = round(BASE_SHEET_GROSS_T * 820_000)       # 41 139 400
    al_profiles = round(BASE_PROFILE_GROSS_T * 680_000)   # 13 239 600
    foils_steel = 48_000_000                              # 09Х17Н7Ю, 12Х18Н10Т (усилены под 45 уз)
    welding_lkp = 18_400_000
    engines_2 = 2 * 54_000_000                            # 108 000 000 (2 x Weichai-Baudouin 16M55 через ООО «Атлантик», г. Астрахань)
    tanks_sys = 14_800_000
    electro_batt = 44_500_000
    mans_auto = 78_000_000
    general_sys = 39_500_000

    if variant == "waterjet":
        # 2 x ВД-850 класса 2940 кВт (НПО «Винт» / ЦС «Звёздочка» ОСК) + НПУ-90 кВт
        propulsors_cost = 76_000_000
        yard_work_cost = 182_000_000  # АО «ЮЦСС» (АСПО / ССЗ «Лотос») — 2 линии вместо 3 (-13 млн)
        propulsor_desc = "2 x управляемых водомёта класса 2940 кВт (НПО «Винт» ОСК) с РРУ + НПУ 90 кВт"
        # Эксплуатация на Каспии: крейсер 40 уз, выше КТГ (меньше повреждений на мелководье ВКМСК/дельты)
        cruise_kn = 40
        round_trips_yr = 268
        maint_port_ins_rub = 31_500_000  # ниже ремонт движителя, реже внеплановые докования на ЮЦСС
        unplanned_downtime_days = 10
    else:
        # 2 x угловые Z-колонки СПК класса 2940 кВт + 2 x СКВ-винта + 2 x рулевые машины + НПУ-90 кВт
        # (Примечание: обычные наклонные валы без уборки крыльев стоили бы ~62 млн, но не подходят для мелководья ВКМСК/ВДСК!)
        propulsors_cost = 84_000_000
        yard_work_cost = 186_000_000  # более сложная центровка Z-колонок/валолиний и монтаж рулевых машин
        propulsor_desc = "2 x суперкавитирующих винта (СКВ) с угловыми Z-колонками СПК и рулевыми машинами + НПУ 90 кВт"
        cruise_kn = 40
        round_trips_yr = 246  # -22 кругорейса/год из-за докований на правку/замену лопастей, сетей и ограничений мелководья
        maint_port_ins_rub = 41_800_000  # +10.3 млн/год: кавитационная эрозия СКВ, сальники/масло Z-редукторов, докование
        unplanned_downtime_days = 24

    bom = [
        {"code": "01", "name": "Алюминиевый лист 1561БМ/АМг5М (50.17 т)", "rub": al_sheets, "supplier": "ООО «СтальТорг» / АО «СПК» (г. Астрахань)"},
        {"code": "02", "name": "Алюминиевый профиль 1561/АМг5М (19.47 т, 3925 п.м.)", "rub": al_profiles, "supplier": "АО «СПК» / ООО «СтальТорг» (г. Астрахань)"},
        {"code": "03", "name": "СПК из стали 09Х17Н7Ю/12Х18Н10Т + 6 гидроприводов уборки", "rub": foils_steel, "supplier": "ООО «СтальТорг» + мехобработка АО «ЮЦСС» (АСПО, г. Астрахань)"},
        {"code": "04", "name": "Сварочные материалы (Св-1561), ЛКП, огнезащита РМРС", "rub": welding_lkp, "supplier": "ООО «Морской сервис Эллинг» и «Ростехснаб» (г. Астрахань)"},
        {"code": "05", "name": "2 x главных дизеля Weichai-Baudouin 16M55 (5880 кВт) + редукторы", "rub": engines_2, "supplier": "ООО «Атлантик» (г. Астрахань, ул. Н. Ветошникова, 1Б)"},
        {"code": "06", "name": propulsor_desc, "rub": propulsors_cost, "supplier": "Кооперация ОСК (НПО «Винт» / ЦС «Звёздочка») -> склад АО «ЮЦСС» (г. Астрахань)"},
        {"code": "07", "name": "Топливные баки ТР-1, ТР-2 (2 x 12.5 м3) + арматура/сепараторы", "rub": tanks_sys, "supplier": "АСПО + ООО «Вертикаль+» / «Фильтр Дизель» (г. Астрахань)"},
        {"code": "08", "name": "Электростанция (2 x ДГ 75 кВт), АКБ LiFePO4 180 кВт·ч, ГРЩ", "rub": electro_batt, "supplier": "ПКФ «Спецкомплект» / «Морской сервис Эллинг» (г. Астрахань)"},
        {"code": "09", "name": "Комплекс беспилотного судовождения МАНС + САУ СПК + пост ЦДУ", "rub": mans_auto, "supplier": "Астраханский СЦ морской радиоэлектроники / «Ситроникс КТ»"},
        {"code": "10", "name": "Общесудовые системы, рампа Ro-Ro, жилой модуль (3 чел.)", "rub": general_sys, "supplier": "ООО «Вертикаль+» и ООО «Атлантик» (г. Астрахань)"},
        {"code": "11", "name": "Постройка, сварка, монтаж 2-х линий, испытания РМРС «под ключ»", "rub": yard_work_cost, "supplier": "АО «ЮЦСС» (площадка АСПО, г. Астрахань / ССЗ «Лотос», г. Нариманов)"},
    ]

    materials_rub = sum(b["rub"] for b in bom[:-1])
    capex_rub = sum(b["rub"] for b in bom)

    # Операционная модель Каспийского моря (цель: окупаемость ~2 года):
    # 60% рейсов — срочное шельфовое снабжение платформ Северного Каспия (им. Филановского / Корчагина / Грайфера, ~115 миль)
    # 40% рейсов — экспресс-линия МТК «Север — Юг» (Порт Оля — Актау / Туркменбаши, ~195 миль)
    avg_one_way_nm = 0.60 * 115.0 + 0.40 * 195.0  # 147.0 миль (294 мили кругорейс)
    cruise_pt = next(p for p in hydro["curve"] if p["speed_kn"] == cruise_kn)
    fuel_burn_t_h = cruise_pt["fuel_t_h"]
    steaming_hours_rt = (2.0 * avg_one_way_nm) / cruise_kn  # 7.35 ч на 40 уз
    # +10% на маневрирование/выход на крылья/ДГ
    annual_fuel_t = round_trips_yr * steaming_hours_rt * fuel_burn_t_h * 1.10
    fuel_price_rub_t = 68_500  # порт Астрахань / Оля (СМТ вид I)
    opex_fuel_rub = round(annual_fuel_t * fuel_price_rub_t)
    opex_crew_cdu_rub = 14_400_000  # 2 смены x 3 чел. + оператор ЦДУ

    # Выручка: 35 т прямо + 21 т обратно = 56 т/кругорейс (Кисп = 80%)
    # Средневзвешенный тариф: 60% шельф FOSV (42 500 руб/т, в 3.5 раза дешевле вертолёта Ми-8!) + 40% экспресс МТК (34 500 руб/т) = 39 300 руб/т
    tons_per_rt = 56.0
    avg_tariff_rub_t = 39_300
    annual_cargo_t = round_trips_yr * tons_per_rt
    annual_revenue_rub = round(annual_cargo_t * avg_tariff_rub_t)

    # Расход CO2 (фактор IMO для СМТ/MGO: 3.206 т CO2 на 1 т сгоревшего топлива)
    annual_co2_t = round(annual_fuel_t * 3.206, 1)
    co2_kg_per_ton_nm = round((annual_co2_t * 1000.0) / (annual_cargo_t * avg_one_way_nm), 3)

    total_opex_rub = opex_fuel_rub + opex_crew_cdu_rub + maint_port_ins_rub
    ebitda_rub = annual_revenue_rub - total_opex_rub

    # Чистый денежный поток с учётом налога на прибыль (упрощённо ~20% с учётом амортизации за 15 лет):
    depreciation_yr = capex_rub / 15.0
    tax_rub = max(0.0, (ebitda_rub - depreciation_yr) * 0.20)
    net_cf_after_tax_rub = round(ebitda_rub - tax_rub)

    payback_ebitda_yrs = round(capex_rub / ebitda_rub, 2)
    payback_net_cf_yrs = round(capex_rub / net_cf_after_tax_rub, 2)

    # Дисконтированная окупаемость (ставка 12% при льготном лизинге ОСК/ГТЛК) по EBITDA и по Net CF
    def calc_dpp_npv(cf, r=0.12):
        cum = -capex_rub
        dpp = None
        npv10 = None
        for yr in range(1, 16):
            disc = cf / ((1.0 + r) ** yr)
            prev = cum
            cum += disc
            if cum >= 0 and dpp is None:
                dpp = round((yr - 1) + abs(prev) / disc, 2)
            if yr == 10:
                npv10 = round(cum)
        return dpp, npv10

    dpp_ebitda, npv10_ebitda = calc_dpp_npv(ebitda_rub)
    dpp_net, npv10_net = calc_dpp_npv(net_cf_after_tax_rub)

    return {
        "bom": bom,
        "materials_rub": materials_rub,
        "yard_work_rub": yard_work_cost,
        "capex_turnkey_rub": capex_rub,
        "budget_limit_rub": 800_000_000,
        "budget_reserve_rub": 800_000_000 - capex_rub,
        "within_800m": capex_rub <= 800_000_000,
        "cruise_speed_kn": cruise_kn,
        "avg_one_way_nm": avg_one_way_nm,
        "round_trips_per_year": round_trips_yr,
        "unplanned_downtime_days": unplanned_downtime_days,
        "annual_cargo_t": annual_cargo_t,
        "avg_tariff_rub_t": avg_tariff_rub_t,
        "annual_revenue_rub": annual_revenue_rub,
        "annual_fuel_t": round(annual_fuel_t, 1),
        "annual_co2_t": annual_co2_t,
        "co2_kg_per_ton_nm": co2_kg_per_ton_nm,
        "opex_fuel_rub": opex_fuel_rub,
        "opex_crew_cdu_rub": opex_crew_cdu_rub,
        "opex_maint_port_ins_rub": maint_port_ins_rub,
        "total_opex_rub": total_opex_rub,
        "ebitda_rub": round(ebitda_rub),
        "net_cf_after_tax_rub": net_cf_after_tax_rub,
        "payback_simple_ebitda_yrs": payback_ebitda_yrs,
        "payback_after_tax_yrs": payback_net_cf_yrs,
        "dpp_12pct_ebitda_yrs": dpp_ebitda,
        "dpp_12pct_after_tax_yrs": dpp_net,
        "npv_10yr_ebitda_rub": npv10_ebitda,
        "npv_10yr_after_tax_rub": npv10_net,
        "propeller_alt_inclined_shaft_capex_rub": capex_rub - 24_000_000 if variant == "propeller" else None,
    }


def main():
    results = {
        "vessel": "ЮЦСС-40СПК «Тритан-Карго» (модификация 2 x ГД, Каспийское море)",
        "baseline_3gd": {
            "engines": "3 x Weichai-Baudouin 16M33.3 (5295 кВт)",
            "propulsors": "3 x водомёта ВД-710",
            "displacement_t": 170.30,
            "cruise_max_kn": "35 / 40 уз",
            "capex_rub": 713_079_000,
            "payback_simple_yrs": 3.36,
        },
        "variants": {},
    }

    for v in ("waterjet", "propeller"):
        w = calc_weights_and_hydrostatics(v)
        h = eval_hydrodynamics_curve(w["full_displacement_t"], v)
        e = calc_capex_opex_roi(v, h)
        results["variants"][v] = {
            "weights_hydrostatics": w,
            "hydrodynamics": h,
            "economics": e,
        }

    out_path = DATA_DIR / "comparison_2gd_results.json"
    out_path.write_text(json.dumps(results, ensure_ascii=False, indent=2), encoding="utf-8")

    print("COMPARISON_2GD_OK")
    for v in ("waterjet", "propeller"):
        d = results["variants"][v]
        w = d["weights_hydrostatics"]
        h = d["hydrodynamics"]
        e = d["economics"]
        p35 = next(x for x in h["curve"] if x["speed_kn"] == 35)
        p40 = next(x for x in h["curve"] if x["speed_kn"] == 40)
        p45 = next(x for x in h["curve"] if x["speed_kn"] == 45)
        print(f"\n=== {v.upper()} (2 x Weichai-Baudouin 16M55 = 5880 kW) ===")
        print(f"Lightship: {w['lightship_mass_t']} t | Full disp: {w['full_displacement_t']} t | Draft ret/dep: {w['draft_retracted_m']}/{w['draft_deployed_m']} m | GM_T: {w['GM_T_m']} m | Gap: {w['engine_air_gap_cm']} cm")
        print(f"Takeoff: {h['takeoff_speed_kn']} kn | Max speed (5880 kW): {h['max_speed_kn']} kn")
        print(f"  35 kn: PE={p35['PE_kW']:.0f} kW, eta={p35['eta_total']:.3f}, PB={p35['PB_kW']:.0f} kW ({p35['load_pct_MCR']}%), fuel={p35['fuel_t_h']} t/h, range={p35['range_nm']:.0f} nm")
        print(f"  40 kn: PE={p40['PE_kW']:.0f} kW, eta={p40['eta_total']:.3f}, PB={p40['PB_kW']:.0f} kW ({p40['load_pct_MCR']}%), fuel={p40['fuel_t_h']} t/h, range={p40['range_nm']:.0f} nm")
        print(f"  45 kn: PE={p45['PE_kW']:.0f} kW, eta={p45['eta_total']:.3f}, PB={p45['PB_kW']:.0f} kW ({p45['load_pct_MCR']}%), feasible={p45['feasible_2x2940kW']}, fuel={p45['fuel_t_h']} t/h")
        print(f"CAPEX: {e['capex_turnkey_rub']/1e6:.2f} M RUB (reserve: {e['budget_reserve_rub']/1e6:.2f} M) | Rev: {e['annual_revenue_rub']/1e6:.1f} M | OPEX: {e['total_opex_rub']/1e6:.1f} M | EBITDA: {e['ebitda_rub']/1e6:.1f} M | NetCF: {e['net_cf_after_tax_rub']/1e6:.1f} M")
        print(f"Payback (EBITDA): {e['payback_simple_ebitda_yrs']} yrs (DPP12%: {e['dpp_12pct_ebitda_yrs']} yrs) | Payback (After-Tax): {e['payback_after_tax_yrs']} yrs (DPP12%: {e['dpp_12pct_after_tax_yrs']} yrs)")
        print(f"Annual Fuel: {e['annual_fuel_t']} t | CO2: {e['annual_co2_t']} t/yr ({e['co2_kg_per_ton_nm']} kg CO2/t-nm)")


if __name__ == "__main__":
    main()
