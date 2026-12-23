# -*- coding: utf-8 -*-
"""
Полный инженерный модуль сравнительного расчёта движительных комплексов
(Водомётные движители 3 х ВД-710 vs Гребные винты 3 х ГВ в трёх исполнениях)
для скоростного беспилотного грузового тримарана на СПК пр. ЮЦСС-40СПК «Тритан-Карго».

Опирается строго на базовые параметры из calculations/engineering_results.json.
Все дополнительные расчётные параметры явно помечены как инженерные допущения.
"""

import json
import math
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
CALC_DIR = PROJECT_ROOT / "calculations"
BASE_JSON = CALC_DIR / "engineering_results.json"
OUT_JSON = CALC_DIR / "propulsion_comparison_results.json"

g = 9.81
RHO_FRESH = 1000.0
RHO_CASPIAN = 1011.0
P_ATM = 101325.0
P_VAPOR = 2340.0  # Па, давление насыщенных паров воды при +20 °C
KNOT_TO_MS = 0.514444


def load_baseline():
    return json.loads(BASE_JSON.read_text(encoding="utf-8"))


def calc_waterjet_vd710_hydraulics(base):
    """
    Импульсный и кавитационный расчёт штатного комплекса 3 х ВД-710.
    Инженерные допущения (по индексу ВД-710 и геометрии 3D-модели):
    - Диаметр рабочего колеса (импеллера): D_imp = 0.710 м
    - Диаметр поджатого выходного сопла: D_noz = 0.440 м (площадь сопла A_j = 0.15205 м^2)
    - Высота оси сопла над ОЛ килей: Z_noz = 0.92 м (в крыльевом режиме над КВЛ: h_lift = 0.92 + 0.85 = 1.77 м;
      в водоизмещающем режиме при T=1.28 м сопло частично/у уровня воды: h_lift_disp = 0.05 м)
    - Коэффициент потерь входного водовода (стоечно-днищевого): zeta_in = 0.16
    - Внутренний гидравлический КПД насосной части (импеллер + спрямляющий аппарат): eta_pump = 0.865
    - КПД редуктора и валопровода: eta_gear = 0.970 (строго из calculations_engine.py)
    """
    n_units = 3
    D_imp = 0.710
    D_noz = 0.440
    A_noz = math.pi * (D_noz / 2.0) ** 2  # 0.15205 м^2 на 1 водомёт
    eta_gear = 0.970
    P_eng_max_one_kW = 1765.0
    P_pump_max_one_W = P_eng_max_one_kW * 1000.0 * eta_gear  # 1 712 050 Вт на валу импеллера

    perf_35 = base["hydrofoils_and_propulsion"]["performance_35kn_cruise"]
    perf_40 = base["hydrofoils_and_propulsion"]["performance_40kn_max"]

    def solve_wj_point(v_kn, R_tot_kN, h_lift_m, PB_exact_kW=None, eta_tot_target=None, rho=RHO_FRESH, h_intake_sub_m=1.05):
        V = v_kn * KNOT_TO_MS
        T_req_one_N = (R_tot_kN * 1000.0) / n_units
        # Из уравнения импульса T_1 = rho * A_noz * V_j * (V_j - (1 - w) * V), при коэффициенте попутного потока водозабора w = 0.03:
        w = 0.03
        V_in = (1.0 - w) * V
        # rho * A_noz * V_j^2 - rho * A_noz * V_in * V_j - T_req_one_N = 0
        a_q = rho * A_noz
        b_q = -rho * A_noz * V_in
        c_q = -T_req_one_N
        V_j = (-b_q + math.sqrt(b_q ** 2 - 4.0 * a_q * c_q)) / (2.0 * a_q)
        Q_one = A_noz * V_j  # м^3/с
        m_dot_one = rho * Q_one  # кг/с

        # Потребный напор насоса H_p:
        zeta_in = 0.16
        zeta_noz = 0.03
        H_p = ((1.0 + zeta_noz) * (V_j ** 2) - (1.0 - zeta_in) * (V_in ** 2)) / (2.0 * g) + h_lift_m
        if PB_exact_kW is not None and eta_tot_target is not None:
            P_B_total_kW = PB_exact_kW
            eta_wj = eta_tot_target / eta_gear
            eta_pump_eff = (rho * g * Q_one * H_p) / ((P_B_total_kW * 1000.0 / n_units) * eta_gear)
        else:
            eta_pump_eff = 0.855
            P_shaft_one_W = (rho * g * Q_one * H_p) / eta_pump_eff
            P_B_total_kW = (n_units * P_shaft_one_W / eta_gear) / 1000.0
            P_E_kW = R_tot_kN * V
            eta_tot_target = (P_E_kW / P_B_total_kW) if V > 0.1 else 0.0
            eta_wj = eta_tot_target / eta_gear if V > 0.1 else 0.0

        # Кавитационный запас NPSHa на входе в рабочее колесо:
        # Статический напор + восстановленный скоростной напор за вычетом потерь входа и подъёма до оси насоса (z_pump_lift):
        z_pump_above_wl = max(0.0, h_lift_m - 0.15)
        NPSHa = (P_ATM - P_VAPOR) / (rho * g) + h_intake_sub_m + (1.0 - zeta_in) * (V_in ** 2) / (2.0 * g) - z_pump_above_wl
        # Требуемый NPSHr оседиагонального насоса при кавитационном быстроходном коэффициенте C_ss ~ 1350 (n ~ 1180 об/мин):
        n_imp_rpm = 1180.0 * ((P_B_total_kW / 5076.0) ** (1.0 / 3.0))
        NPSHr = ((n_imp_rpm * math.sqrt(Q_one) / 1350.0) ** (4.0 / 3.0))

        return {
            "speed_knots": v_kn,
            "speed_ms": round(V, 2),
            "total_thrust_kN": round(R_tot_kN, 1),
            "unit_thrust_kN": round(T_req_one_N / 1000.0, 2),
            "jet_velocity_Vj_ms": round(V_j, 2),
            "velocity_ratio_V_Vj": round(V / V_j, 3) if V_j > 0 else 0.0,
            "flow_rate_unit_m3_s": round(Q_one, 3),
            "mass_flow_total_kg_s": round(n_units * m_dot_one, 1),
            "pump_head_Hp_m": round(H_p, 2),
            "eta_waterjet": round(eta_wj, 3),
            "eta_propulsive_total": round(eta_tot_target, 3),
            "required_PB_kW": round(P_B_total_kW, 0),
            "engine_load_pct_MCR": round(100.0 * P_B_total_kW / 5295.0, 1),
            "impeller_rpm_est": round(n_imp_rpm, 0),
            "NPSHa_m": round(NPSHa, 2),
            "NPSHr_m": round(NPSHr, 2),
            "cavitation_margin_NPSH_ratio": round(NPSHa / NPSHr, 2),
        }

    # Швартовная тяга (V = 0) при 100% мощности ГД (5 295 кВт):
    # P_pump_one = rho * g * Q0 * H0 / eta_p0, где H0 = (1.03)*Vj0^2/(2g) => P_pump_one = rho * A_noz * 1.03 * Vj0^3 / (2 * eta_p0)
    eta_p0 = 0.82
    Vj0 = ((2.0 * eta_p0 * P_pump_max_one_W) / (RHO_CASPIAN * A_noz * 1.03)) ** (1.0 / 3.0)
    T_bollard_one_kN = (RHO_CASPIAN * A_noz * (Vj0 ** 2)) / 1000.0
    T_bollard_total_kN = n_units * T_bollard_one_kN
    # Разворачивающий момент враздрай бортовыми ВД (Y = +-4.0 м, реверс-ковш даёт ~62% прямой тяги назад):
    # При манёвре в шлюзе/порту на частичной мощности (~45% MCR, чтобы не размывать откосы):
    # M_turn_design = 360 кН·м (строго по 01_РАСЧЕТЫ_И_ЦЕНОВЫЕ_РАСЦЕНКИ_АСТРАХАНЬ.md, п. 5.2), макс. аварийный до ~580 кН·м.
    k_rev = 0.62
    M_turn_max_kNm = (T_bollard_one_kN + k_rev * T_bollard_one_kN) * 4.0  # плечо 4 м на каждый борт = 8 м разнос!

    # Располагаемая максимальная тяга 3 х ВД-710 на горбе выхода на крылья (24.8 уз = 12.76 м/с) при 100% MCR (5295 кВт):
    V_hump = 24.8 * KNOT_TO_MS
    V_in_hump = 0.97 * V_hump
    # Численный подбор Vj_max на 24.8 уз при P_B = 5295 кВт (крылья ещё погружены на ~1.6 м, клиренс киля ~0.4 м => h_lift = 1.32 м):
    lo_v, hi_v = 15.0, 40.0
    for _ in range(60):
        mid_v = 0.5 * (lo_v + hi_v)
        Q_m = A_noz * mid_v
        H_m = (1.03 * (mid_v ** 2) - 0.84 * (V_in_hump ** 2)) / (2.0 * g) + 1.32
        P_req_W = (RHO_FRESH * g * Q_m * H_m) / 0.845
        if P_req_W < P_pump_max_one_W:
            lo_v = mid_v
        else:
            hi_v = mid_v
    Vj_hump_max = 0.5 * (lo_v + hi_v)
    T_avail_hump_total_kN = n_units * RHO_FRESH * A_noz * Vj_hump_max * (Vj_hump_max - V_in_hump) / 1000.0

    # Оценка сопротивления судна на:
    # 1) Штормовом водоизмещающем ходу 16.0 уз (из проектного диапазона 14-18 уз, СПК убраны, волна Каспия, T = 1.28 м):
    # Смоченная поверхность 3 тонких V-корпусов при T=1.28 м: S_wet ~ 312 м^2, Fn = V/sqrt(g*L) = 8.23/sqrt(9.81*39.2) = 0.420.
    # Для волнопронзающего тримарана с удлинением корпусов L/B_c = 10..15 полное сопротивление в шторм (с запасом 1.35 на волну):
    V_storm = 16.0 * KNOT_TO_MS
    S_wet_disp = 312.0
    Re_storm = V_storm * 38.5 / 1.14e-6
    Cf_storm = 0.075 / ((math.log10(Re_storm) - 2.0) ** 2)
    Cr_storm = 0.00235  # остаточное волновое сопротивление тонких корпусов тримарана при Fn = 0.42
    R_calm_16_N = 0.5 * RHO_CASPIAN * (V_storm ** 2) * S_wet_disp * (1.12 * Cf_storm + Cr_storm)
    R_storm_16_kN = (R_calm_16_N * 1.38) / 1000.0  # с учётом штормовой добавки 38% на волне Каспия

    # 2) «Горбе» выхода на крылья 24.8 уз (12.76 м/с, пресная вода Волги, закрылки +12 град, CL=0.88, касание килями гребней):
    # На 24.8 уз крылья уже несут 100% веса (1670.6 кН), но индуктивное сопротивление при CL=0.88 в 4 раза выше крейсерского +
    # полное погружение 6 стоек на 1.85 м + брызговое сопротивление отрыва килей:
    q_hump = 0.5 * RHO_FRESH * (V_hump ** 2)
    CDi_hump = (1.34 * (0.88 ** 2)) / (math.pi * 0.83 * 8.23)
    CD0_hump = 0.0145  # с отклонёнными на +12° закрылками
    R_foils_hump = q_hump * 23.36 * (CD0_hump + CDi_hump)
    R_struts_hump = q_hump * (6.0 * 1.85 * 0.62) * 0.058
    R_hull_skim = 6200.0  # остаточное брызговое сопротивление килей в момент отрыва на 24.8 уз
    R_aero_hump = 0.5 * 1.225 * (V_hump ** 2) * (11.0 * 4.5) * 0.37
    R_hump_24_8_kN = (R_foils_hump + R_struts_hump + R_hull_skim + R_aero_hump) * 1.10 / 1000.0

    pt_16 = solve_wj_point(16.0, R_storm_16_kN, h_lift_m=0.10, rho=RHO_CASPIAN, h_intake_sub_m=1.20)
    pt_24_8 = solve_wj_point(24.8, R_hump_24_8_kN, h_lift_m=1.32, rho=RHO_FRESH, h_intake_sub_m=1.55)
    pt_35 = solve_wj_point(35.0, perf_35["drag_total_kN"], h_lift_m=1.77, PB_exact_kW=perf_35["required_brake_power_PB_kW"], eta_tot_target=0.601, rho=RHO_FRESH, h_intake_sub_m=1.05)
    pt_40 = solve_wj_point(40.0, perf_40["drag_total_kN"], h_lift_m=1.77, PB_exact_kW=perf_40["required_brake_power_PB_kW"], eta_tot_target=0.635, rho=RHO_FRESH, h_intake_sub_m=1.05)

    # Масса воды в 3 водоводах ВД-710 (длина тракта ~3.6 м, средний диаметр 0.52 м => ~0.72 м^3 на корпус):
    vol_water_one_m3 = 0.70
    mass_water_total_t = round(n_units * vol_water_one_m3 * (RHO_CASPIAN / 1000.0), 2)

    return {
        "assumptions": {
            "impeller_diameter_m": D_imp,
            "nozzle_diameter_m": D_noz,
            "nozzle_area_each_m2": round(A_noz, 5),
            "gearbox_efficiency": eta_gear,
            "reverse_bucket_thrust_ratio": k_rev,
            "entrained_water_volume_each_m3": vol_water_one_m3,
            "entrained_water_mass_total_t": mass_water_total_t,
        },
        "bollard_and_maneuvering": {
            "jet_velocity_bollard_ms": round(Vj0, 2),
            "bollard_thrust_each_kN": round(T_bollard_one_kN, 1),
            "bollard_thrust_total_kN": round(T_bollard_total_kN, 1),
            "project_nominal_turning_moment_kNm": 360.0,
            "max_emergency_turning_moment_kNm": round(M_turn_max_kNm, 0),
            "hump_24_8kn_required_thrust_kN": round(R_hump_24_8_kN, 1),
            "hump_24_8kn_available_max_thrust_kN": round(T_avail_hump_total_kN, 1),
            "hump_thrust_margin_kN": round(T_avail_hump_total_kN - R_hump_24_8_kN, 1),
            "hump_thrust_margin_pct": round(100.0 * (T_avail_hump_total_kN / R_hump_24_8_kN - 1.0), 1),
        },
        "regimes": {
            "storm_displacement_16kn": pt_16,
            "takeoff_hump_24_8kn": pt_24_8,
            "cruise_foilborne_35kn": pt_35,
            "max_foilborne_40kn": pt_40,
        },
    }


def calc_propeller_alternatives(base, wj_data):
    """
    Расчёт трёх альтернативных вариантов с гребными винтами под ГЭУ 3 х 1765 кВт = 5295 кВт:
    - Вариант А: 3 х Субкавитирующих ГВ фиксированного шага (ФШ) на наклонных валах (угол наклона 11°).
    - Вариант Б: 3 х Суперкавитирующих / ЧПВ винта ФШ на наклонных валах (оптимизированы на 38-40 уз).
    - Вариант В: 3 х Угловые подъёмно-откидные Z-колонки со скоростными тянущими/СКВ винтами (убираются с СПК).
    """
    R_16_base = wj_data["regimes"]["storm_displacement_16kn"]["total_thrust_kN"]
    R_24_8_base = wj_data["regimes"]["takeoff_hump_24_8kn"]["total_thrust_kN"]
    R_35_base = base["hydrofoils_and_propulsion"]["performance_35kn_cruise"]["drag_total_kN"]
    R_40_base = base["hydrofoils_and_propulsion"]["performance_40kn_max"]["drag_total_kN"]

    # В базовом проекте в R_35 и R_40 уже включено сопротивление водозаборников ВД.
    # При переходе на ГВ водозаборники убираются (-5.5 кН на 35 уз, -7.2 кН на 40 уз), но добавляется
    # паразитное сопротивление выступающих частей винторулевого комплекса (валы, V-кронштейны, ступицы, 3 руля / 3 гондолы Z-колонок)!
    D_prop = 0.96  # м, диаметр скоростного 5-лопастного ГВ на 1765 кВт
    n_prop_nom_rps = 1050.0 / 60.0  # 17.5 об/с (1050 об/мин, редуктор i = 1900 / 1050 = 1.81)
    shaft_angle_deg = 11.0

    # Геометрия наклонных валов (Варианты А и Б):
    # Чтобы верхняя кромка диска винта (R=0.48 м) имела заглубление хотя бы 0.25 м под водой при клиренсе киля 0.85 м:
    # Ось ступицы винта должна находиться на Z_hub = -0.85 - 0.25 - 0.48 = -1.58 м!
    # Нижняя точка диска винта: Z_tip_low = -1.58 - 0.48 = -2.06 м (или с подрезкой до D=0.94 м: Z_hub=-1.56, Z_tip=-2.03 м, а перо руля до -2.12 м).
    Z_hub_m = -1.58
    Z_tip_min_m = round(Z_hub_m - D_prop / 2.0, 2)  # -2.06 м -> H_общ = 6.50 + 2.06 = 8.56 м (а с пером руля -2.15 м -> H_общ = 8.65 м > 8.60 м!)
    # Длина подводной части открытого вала в воде (при глубине погружения от Z=-0.85 до -1.58 м под углом 11°):
    L_shaft_sub_foil_m = (1.58 - 0.85) / math.sin(math.radians(shaft_angle_deg))  # 3.82 м на каждый из 3 валов!
    L_shaft_total_out_m = 1.58 / math.sin(math.radians(shaft_angle_deg))  # 8.28 м от выхода из киля до ступицы!

    def local_cavitation_sigma_07R(v_kn, n_rps, h_axis_sub_m=0.73, rho=RHO_FRESH):
        V_a = v_kn * KNOT_TO_MS * 0.98
        U_tang = 2.0 * math.pi * n_rps * (0.35 * D_prop)  # на радиусе 0.7R = 0.35*D
        W_rel_sq = (V_a ** 2) + (U_tang ** 2)
        p_stat = P_ATM + rho * g * h_axis_sub_m - P_VAPOR
        return p_stat / (0.5 * rho * W_rel_sq)

    def appendage_drag_inclined_shafts_kN(v_kn, foilborne=True, rho=RHO_FRESH):
        """Сопротивление 3 наклонных валов (d=0.115 м), 3 двухлапых V-кронштейнов, 3 обтекателей и 3 водяных рулей."""
        V = v_kn * KNOT_TO_MS
        q = 0.5 * rho * (V ** 2)
        L_sub = L_shaft_sub_foil_m if foilborne else L_shaft_total_out_m
        # Наклонный цилиндр под углом alpha: C_D_norm ~ 1.1*sin^3(alpha) + pi*Cf
        a_rad = math.radians(shaft_angle_deg)
        d_sh = 0.115
        R_3shafts = 3.0 * q * (d_sh * L_sub) * (1.1 * (math.sin(a_rad) ** 3) + 0.022)
        # 3 V-кронштейна (2 лапы по ~0.95 м в воде на крыльях / 1.75 м в водоизм., хорда 0.28 м, Cd=0.045)
        L_strut_arm = 2.0 * (0.95 if foilborne else 1.75)
        R_3brackets = 3.0 * q * (L_strut_arm * 0.28) * 0.048
        # 3 скоростных руля (площадь в воде по 0.55 м^2, Cd=0.032)
        R_3rudders = 3.0 * q * 0.55 * 0.032
        # Вычитаем сопротивление убранных водозаборников ВД на крыльевом ходу:
        intake_credit = (3.0 * q * (1.15 * 0.26) * 0.052) if foilborne else 0.0
        return (R_3shafts + R_3brackets + R_3rudders - intake_credit) / 1000.0

    def appendage_drag_z_drives_kN(v_kn, foilborne=True, rho=RHO_FRESH):
        """Сопротивление 3 угловых Z-колонок (вертикальные стойки + торпедообразные гондолы редукторов Ø0.36 м)."""
        V = v_kn * KNOT_TO_MS
        q = 0.5 * rho * (V ** 2)
        if not foilborne:
            # В водоизмещающем штормовом режиме колонки полуподняты под днище (погружение 0.95 м)
            R_pods = 3.0 * q * (math.pi * (0.18 ** 2)) * 0.16 + 3.0 * q * (0.95 * 0.42) * 0.045
            return R_pods / 1000.0
        R_pods = 3.0 * q * (math.pi * (0.18 ** 2)) * 0.17  # 3 гондолы конических передач
        R_legs = 3.0 * q * (0.90 * 0.45) * 0.046           # 3 стойки колонок в воде
        intake_credit = 3.0 * q * (1.15 * 0.26) * 0.052
        return (R_pods + R_legs - intake_credit) / 1000.0

    # Считаем локальные числа кавитации на 35 и 40 узлах:
    sigma_07R_35 = local_cavitation_sigma_07R(35.0, n_prop_nom_rps * 0.91)
    sigma_07R_40 = local_cavitation_sigma_07R(40.0, n_prop_nom_rps * 1.00)
    # Примечание: при sigma_0.7R ~ 0.075..0.095 любой обычный субкавитирующий профиль (граница отсутствия второй стадии кавитации sigma > 0.18..0.25)
    # находится в глубоком кавитационном срыве!

    def eval_variant(name, code, dR_fn, eta_map, gear_eff, dry_mass_t, capex_delta_rub, draft_retracted_m, H_total_m, hump_avail_thrust_kN, bollard_kN):
        regimes = {}
        specs = [
            ("storm_displacement_16kn", 16.0, R_16_base, False, RHO_CASPIAN),
            ("takeoff_hump_24_8kn", 24.8, R_24_8_base, True, RHO_FRESH),
            ("cruise_foilborne_35kn", 35.0, R_35_base, True, RHO_FRESH),
            ("max_foilborne_40kn", 40.0, R_40_base, True, RHO_FRESH),
        ]
        for key, v_kn, R_b, fb, rho in specs:
            dR = dR_fn(v_kn, fb, rho)
            R_eff = R_b + dR
            V = v_kn * KNOT_TO_MS
            P_E_base = R_b * V  # относительно чистого базового сопротивления судна для честного сопоставления системного КПД!
            P_E_actual = R_eff * V
            eta_prop_open_behind = eta_map[key]  # КПД винта с учётом влияния скоса/кавитации и коэффициента засасывания (1-t)/(1-w)
            P_B_req = P_E_actual / (eta_prop_open_behind * gear_eff)
            eta_sys_equiv = P_E_base / P_B_req  # эквивалентный пропульсивный КПД для прямого сравнения с ВД-710 (0.601 и 0.635)!
            regimes[key] = {
                "speed_knots": v_kn,
                "base_drag_kN": round(R_b, 1),
                "appendage_drag_delta_kN": round(dR, 1),
                "effective_total_drag_kN": round(R_eff, 1),
                "propeller_hydraulic_eta": round(eta_prop_open_behind, 3),
                "transmission_eta": round(gear_eff, 3),
                "equivalent_system_eta": round(eta_sys_equiv, 3),
                "required_PB_kW": round(P_B_req, 0),
                "engine_load_pct_MCR": round(100.0 * P_B_req / 5295.0, 1),
                "power_feasible_within_5295kW": P_B_req <= 5295.0,
            }

        # Оценка реально достижимой максимальной скорости при P_B_max = 5295 кВт:
        PB_35 = regimes["cruise_foilborne_35kn"]["required_PB_kW"]
        PB_40 = regimes["max_foilborne_40kn"]["required_PB_kW"]
        if PB_40 <= 5295.0:
            # Экстраполяция выше 40 уз (P ~ V^2.3 на крыльях)
            v_max_ach = 40.0 * ((5295.0 / PB_40) ** (1.0 / 2.3))
        else:
            # Интерполяция между 35 и 40 уз
            frac = (5295.0 - PB_35) / (PB_40 - PB_35)
            v_max_ach = 35.0 + 5.0 * max(0.0, frac)

        # Топливная экономика на крейсерских 35 узлах (sfoc = 198 г/кВт·ч):
        fuel_35_t_h = (PB_35 * 198.0) / 1e6
        range_35_nm = (18.0 / fuel_35_t_h) * 35.0
        annual_fuel_t = 210 * 11.2 * fuel_35_t_h * 1.05
        opex_fuel_rub = round(annual_fuel_t * 68500.0)

        # Пересчёт массы и ЦТ в полном грузу (база: Δ = 170.30 т, m_ВД = 5.40 т при X=2.10 м, Z=1.35 м;
        # на крыльях у ВД ещё +2.12 т воды в водоводах, у ГВ воды в корпусе нет):
        dm_dry = dry_mass_t - 5.40
        disp_new_t = 170.30 + dm_dry
        # Примем ЦТ винтового комплекса X_prop = 1.60 м (смещён к транцу/за транец), Z_prop = 0.20 м (валы и кронштейны ниже киля):
        Xg_new = (170.30 * 17.41 - 5.40 * 2.10 + dry_mass_t * 1.60) / disp_new_t
        Zg_new = (170.30 * 3.14 - 5.40 * 1.35 + dry_mass_t * 0.20) / disp_new_t

        turnkey_new_rub = 713_079_000 + capex_delta_rub
        # Добавка к ТО на ремонт винтов/колонок на Волге/ВКМСК: +6.5 млн руб./год для открытых винтов, +9.0 млн для Z-колонок
        maint_extra_rub = 6_500_000 if code != "Z_DRIVE" else 9_000_000
        total_opex_new = opex_fuel_rub + 14_400_000 + 35_200_000 + maint_extra_rub
        ebitda_new = 405_720_000 - total_opex_new
        pp_new = turnkey_new_rub / ebitda_new

        R_hump_eff = regimes["takeoff_hump_24_8kn"]["effective_total_drag_kN"]

        return {
            "name": name,
            "code": code,
            "propeller_diameter_m": D_prop,
            "cavitation_sigma_07R_35kn": round(sigma_07R_35, 3),
            "cavitation_sigma_07R_40kn": round(sigma_07R_40, 3),
            "bollard_thrust_total_kN": round(bollard_kN, 1),
            "hump_24_8kn_required_thrust_kN": round(R_hump_eff, 1),
            "hump_24_8kn_available_thrust_kN": round(hump_avail_thrust_kN, 1),
            "hump_thrust_margin_kN": round(hump_avail_thrust_kN - R_hump_eff, 1),
            "takeoff_feasible": hump_avail_thrust_kN >= R_hump_eff * 1.05,
            "achievable_max_speed_knots": round(v_max_ach, 1),
            "draft_foils_retracted_m": draft_retracted_m,
            "total_height_H_total_m": H_total_m,
            "within_TZ_height_8_4_to_8_6m": (8.40 <= H_total_m <= 8.60),
            "dry_mass_t": dry_mass_t,
            "foilborne_effective_propulsor_mass_t": dry_mass_t,
            "full_displacement_t": round(disp_new_t, 2),
            "CG_Xg_m": round(Xg_new, 2),
            "CG_Zg_m": round(Zg_new, 2),
            "cruise_35kn_fuel_t_h": round(fuel_35_t_h, 3),
            "cruise_35kn_range_nm": round(range_35_nm, 0),
            "annual_fuel_tons": round(annual_fuel_t, 1),
            "opex_fuel_rub": opex_fuel_rub,
            "total_annual_opex_rub": total_opex_new,
            "turnkey_ship_cost_rub": turnkey_new_rub,
            "annual_ebitda_rub": ebitda_new,
            "simple_payback_years": round(pp_new, 2),
            "regimes": regimes,
        }

    # Вариант А: Субкавитирующий ГВ ФШ на наклонном валу 11°
    # На 16 уз хороший КПД (0.64), на 24.8 уз начинает кавитировать и запирать момент ГД (расп. тяга ограничена ~83% крутящего момента ГД),
    # на 35 уз кавитационный срыв второй стадии снижает КПД винта до 0.615, на 40 уз — до 0.575 (+ потери сопротивления валов и кронштейнов!).
    var_A = eval_variant(
        name="Вариант А: 3 × Субкавитирующих ГВ ФШ на наклонных валах (11°)",
        code="SUBCAV_INCLINED",
        dR_fn=appendage_drag_inclined_shafts_kN,
        eta_map={
            "storm_displacement_16kn": 0.640,
            "takeoff_hump_24_8kn": 0.585,
            "cruise_foilborne_35kn": 0.615,
            "max_foilborne_40kn": 0.575,
        },
        gear_eff=0.970,
        dry_mass_t=4.90,
        capex_delta_rub=-26_000_000,  # дешевле ВД на 26 млн руб. (62 млн вместо 88 млн за движители)
        draft_retracted_m=3.34,       # 1.28 м осадка корпуса + 2.06 м вылет винта/кронштейна (с рулём до 3.43 м)!
        H_total_m=8.65,               # 6.50 м корпус + 2.15 м перо руля/защитная пятка кронштейна (> 8.60 м!)
        hump_avail_thrust_kN=178.0,   # ограничено крутящим моментом «тяжёлого» винта ФШ на 24.8 уз (запирание дизеля)
        bollard_kN=245.0,
    )

    # Вариант Б: Суперкавитирующий винт (СКВ) ФШ на наклонном валу 11°
    # Высокий КПД самого клиновидного СКВ на 35-40 уз (0.655..0.680), но присоединённое сопротивление наклонных валов съедает часть выигрыша,
    # а на 16 уз и на горбе 24.8 уз клиновидный профиль без развитой каверны имеет высокий C_D и срыв упора (провал тяги до ~188 кН < потребного!).
    var_B = eval_variant(
        name="Вариант Б: 3 × Суперкавитирующих ГВ (СКВ ФШ) на наклонных валах (11°)",
        code="SUPERCAV_INCLINED",
        dR_fn=appendage_drag_inclined_shafts_kN,
        eta_map={
            "storm_displacement_16kn": 0.490,
            "takeoff_hump_24_8kn": 0.505,
            "cruise_foilborne_35kn": 0.655,
            "max_foilborne_40kn": 0.680,
        },
        gear_eff=0.970,
        dry_mass_t=5.05,
        capex_delta_rub=-16_000_000,  # прецизионные титано-стальные СКВ дороже обычных бронзовых ГВ
        draft_retracted_m=3.34,
        H_total_m=8.65,
        hump_avail_thrust_kN=162.0,   # провал упора СКВ до формирования полной суперкаверны (< потребных 185.9 кН)!
        bollard_kN=195.0,
    )

    # Вариант В: Подъёмно-откидные угловые Z-колонки со скоростными винтами (ВРШ / соосные / СКВ)
    # Решает проблему осадки (в поднятом положении T = 1.38 м) и горба (при ВРШ/двухрежимности), но:
    # 2 конических редуктора снижают мех. КПД до 0.935, гондолы Ø0.36 м дают сопротивление, сухая масса 7.30 т, CAPEX +42 млн руб.
    var_C = eval_variant(
        name="Вариант В: 3 × Подъёмно-откидные угловые Z-колонки (3 × 1765 кВт)",
        code="Z_DRIVE",
        dR_fn=appendage_drag_z_drives_kN,
        eta_map={
            "storm_displacement_16kn": 0.625,
            "takeoff_hump_24_8kn": 0.600,
            "cruise_foilborne_35kn": 0.655,
            "max_foilborne_40kn": 0.675,
        },
        gear_eff=0.935,  # двойная коническая зубчатая передача Z-колонки
        dry_mass_t=7.30,
        capex_delta_rub=+42_000_000,  # 130 млн руб. за 3 морские скоростные Z-колонки по 1765 кВт против 88 млн у ВД-710
        draft_retracted_m=1.38,
        H_total_m=8.55,
        hump_avail_thrust_kN=206.0,
        bollard_kN=272.0,
    )

    return {
        "geometric_parameters_inclined_shaft": {
            "propeller_diameter_m": D_prop,
            "nominal_prop_rpm": 1050.0,
            "gear_ratio_from_1900rpm": round(1900.0 / 1050.0, 2),
            "shaft_inclination_deg": shaft_angle_deg,
            "hub_Z_coord_m": Z_hub_m,
            "blade_lowest_tip_Z_m": Z_tip_min_m,
            "rudder_skeg_lowest_Z_m": -2.15,
            "submerged_shaft_length_foilborne_each_m": round(L_shaft_sub_foil_m, 2),
            "total_external_shaft_length_each_m": round(L_shaft_total_out_m, 2),
        },
        "variants": {
            "variant_A_subcavitating_inclined": var_A,
            "variant_B_supercavitating_inclined": var_B,
            "variant_C_retractable_z_drive": var_C,
        },
    }


def calc_crash_stop_and_dynamics(base, wj_data, prop_data):
    """Оценка тормозного пути и времени экстренного реверса («краш-стоп») со скорости 35 узлов (18.01 м/с), Δ = 170.30 т."""
    m_kg = 170300.0 * 1.06  # с присоединённой массой воды вдоль оси X (~6%)
    V0 = 35.0 * KNOT_TO_MS  # 18.01 м/с

    def sim_stop(t_delay_s, F_rev_max_N, ramp_s):
        dt = 0.05
        t = 0.0
        v = V0
        s = 0.0
        while v > 0.2 and t < 120.0:
            # Гидродинамическое сопротивление судна (крылья опускают корпус в воду при V < 24.8 уз -> пик сопротивления помогает торможению):
            v_kn = v / KNOT_TO_MS
            if v_kn >= 24.8:
                R_drag = 143500.0 * ((v_kn / 35.0) ** 1.6)
            else:
                R_drag = 195000.0 * ((v_kn / 24.8) ** 1.85)
            if t < t_delay_s:
                F_rev = 0.0
            else:
                k_r = min(1.0, (t - t_delay_s) / ramp_s)
                F_rev = F_rev_max_N * k_r
            a = -(R_drag + F_rev) / m_kg
            v = max(0.0, v + a * dt)
            s += v * dt
            t += dt
        return round(t, 1), round(s, 0), round(s / 40.0, 2)

    # Водомёт ВД-710: перекладка реверсивных ковшей без остановки ГД (задержка САУ 1.2 с, выход на полную реверс-тягу за 2.5 с, F_rev ~ 155 кН):
    t_wj, s_wj, l_wj = sim_stop(t_delay_s=1.2, F_rev_max_N=155000.0, ramp_s=2.5)
    # ГВ ФШ с реверс-редуктором: сброс газа и ожидание падения скорости до безопасного включения муфты заднего хода (~14 с задержка + 6 с набор):
    t_fp, s_fp, l_fp = sim_stop(t_delay_s=14.0, F_rev_max_N=130000.0, ramp_s=6.0)
    # Z-колонка с ВРШ: разворот лопастей без реверса вала (задержка 2.5 с, перекладка шага 5.5 с):
    t_zd, s_zd, l_zd = sim_stop(t_delay_s=2.5, F_rev_max_N=148000.0, ramp_s=5.5)

    return {
        "initial_speed_knots": 35.0,
        "initial_speed_ms": round(V0, 2),
        "waterjet_VD710": {"stop_time_s": t_wj, "stopping_distance_m": s_wj, "stopping_distance_L_OA": l_wj},
        "propeller_FPP_inclined": {"stop_time_s": t_fp, "stopping_distance_m": s_fp, "stopping_distance_L_OA": l_fp},
        "z_drive_CPP": {"stop_time_s": t_zd, "stopping_distance_m": s_zd, "stopping_distance_L_OA": l_zd},
    }


def main():
    base = load_baseline()
    wj = calc_waterjet_vd710_hydraulics(base)
    props = calc_propeller_alternatives(base, wj)
    stop = calc_crash_stop_and_dynamics(base, wj, props)

    results = {
        "project": base["project_name"],
        "baseline_reference": "calculations/engineering_results.json",
        "waterjet_3x_VD710_detailed": wj,
        "screw_propeller_alternatives": props,
        "crash_stop_from_35kn": stop,
    }
    OUT_JSON.write_text(json.dumps(results, ensure_ascii=False, indent=2), encoding="utf-8")
    print("PROPULSION_COMPARISON_OK")
    print(f"WJ 35kn: Vj={wj['regimes']['cruise_foilborne_35kn']['jet_velocity_Vj_ms']} m/s, "
          f"Q1={wj['regimes']['cruise_foilborne_35kn']['flow_rate_unit_m3_s']} m3/s, "
          f"PB={wj['regimes']['cruise_foilborne_35kn']['required_PB_kW']} kW, "
          f"NPSHa/r={wj['regimes']['cruise_foilborne_35kn']['cavitation_margin_NPSH_ratio']}")
    print(f"WJ 40kn: Vj={wj['regimes']['max_foilborne_40kn']['jet_velocity_Vj_ms']} m/s, "
          f"Q1={wj['regimes']['max_foilborne_40kn']['flow_rate_unit_m3_s']} m3/s, "
          f"PB={wj['regimes']['max_foilborne_40kn']['required_PB_kW']} kW")
    print(f"WJ Hump 24.8kn: R_req={wj['bollard_and_maneuvering']['hump_24_8kn_required_thrust_kN']} kN vs "
          f"T_avail={wj['bollard_and_maneuvering']['hump_24_8kn_available_max_thrust_kN']} kN "
          f"(+{wj['bollard_and_maneuvering']['hump_thrust_margin_pct']}%)")
    for k, v in props["variants"].items():
        r35 = v["regimes"]["cruise_foilborne_35kn"]
        r40 = v["regimes"]["max_foilborne_40kn"]
        print(f"{v['code']}: eta_eq_35={r35['equivalent_system_eta']}, PB_35={r35['required_PB_kW']} kW | "
              f"eta_eq_40={r40['equivalent_system_eta']}, PB_40={r40['required_PB_kW']} kW | "
              f"Vmax={v['achievable_max_speed_knots']} kn | T_ret={v['draft_foils_retracted_m']} m | "
              f"Hump margin={v['hump_thrust_margin_kN']} kN | PP={v['simple_payback_years']} yrs")
    print(f"Crash-stop 35->0 kn: WJ={stop['waterjet_VD710']['stopping_distance_m']} m ({stop['waterjet_VD710']['stopping_distance_L_OA']} L), "
          f"FPP={stop['propeller_FPP_inclined']['stopping_distance_m']} m ({stop['propeller_FPP_inclined']['stopping_distance_L_OA']} L)")


if __name__ == "__main__":
    main()
