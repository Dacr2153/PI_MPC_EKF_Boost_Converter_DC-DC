# Boost Converter DC-DC — Controlador MPC Sensorless

Controlador L-MPC (Model Predictive Control de Horizonte Largo) para convertidor Boost 12V→24V con estimación EKF de corriente del inductor. Diseñado para ejecución en OPAL-RT (tiempo real) y validación en Simulink/Simscape.

---

## Tabla de contenidos

1. [Arquitectura del sistema](#1-arquitectura-del-sistema)
2. [Planta física — Convertidor Boost](#2-planta-física--convertidor-boost)
3. [Diagrama de bloques completo](#3-diagrama-de-bloques-completo)
4. [Flujo de señales paso a paso](#4-flujo-de-señales-paso-a-paso)
5. [Estimador EKF de corriente (iL Predictor)](#5-estimador-ekf-de-corriente-il-predictor)
6. [Validación de salud del sensor](#6-validación-de-salud-del-sensor)
7. [Controlador PI+MPC híbrido](#7-controlador-pimpc-híbrido)
8. [Protección de sobrecorriente](#8-protección-de-sobrecorriente)
9. [Modo con sensor vs. modo sensorless](#9-modo-con-sensor-vs-modo-sensorless)
10. [Estructura de archivos y dependencias](#10-estructura-de-archivos-y-dependencias)
11. [Parámetros y configuración](#11-parámetros-y-configuración)
12. [Guía para modificaciones seguras](#12-guía-para-modificaciones-seguras)
13. [Ejecución y validación](#13-ejecución-y-validación)
14. [Compatibilidad OPAL-RT](#14-compatibilidad-opal-rt)

---

## 1. Arquitectura del sistema

El sistema tiene **tres lazos** que operan en cascada a una frecuencia de 50 kHz (Ts = 20 µs):

```
┌─────────────────────────────────────────────────────────────────────────┐
│                        LAZO EXTERNO — TENSIÓN                         │
│  Referencia: Vref = 24 V                                               │
│  Sensor: vC (voltaje del capacitor, medido directamente)               │
│  Acción: PI sobre error de tensión → genera iL_ref (referencia de      │
│          corriente para el lazo interno)                                │
│  Frecuencia: cada 20 µs (Ts = 1/fsw)                                  │
└────────────────────────────────┬────────────────────────────────────────┘
                                 │ iL_ref
                                 ▼
┌─────────────────────────────────────────────────────────────────────────┐
│                        LAZO INTERNO — CORRIENTE                       │
│  Referencia: iL_ref (del lazo externo)                                │
│  Sensor/Estimación: iL_feedback (sensor de corriente o EKF)           │
│  Acción: MPC resuelve QP de caja prediciendo [iL, vC] → duty          │
│  Frecuencia: cada 20 µs (mismo Ts)                                    │
└────────────────────────────────┬────────────────────────────────────────┘
                                 │ duty (d)
                                 ▼
┌─────────────────────────────────────────────────────────────────────────┐
│                     MODULACIÓN PWM + PROTECCIÓN                       │
│  PWM: d > carrier (sierra 0..1 a 50 kHz) → señal gate del MOSFET     │
│  OCP: overcurrent_supervisor recorta d si iL excede umbrales          │
│  Frecuencia: Ts_sim = 400 ns (resolución del solver Simscape)         │
└─────────────────────────────────────────────────────────────────────────┘
```

**Señales principales del sistema:**

| Señal | Descripción | Unidad |
|-------|-------------|--------|
| `vC` | Voltaje del capacitor de salida (medido) | V |
| `iL` | Corriente del inductor (estimada por EKF o medida por sensor) | A |
| `iL_ref` | Referencia de corriente (generada por PI de tensión) | A |
| `d` | Ciclo de trabajo (duty cycle) — salida del controlador | [-] (0.1 a 0.9) |
| `iL_hat` | Estimación del EKF de la corriente del inductor | A |
| `G` | Conductancia de carga estimada (1/R) por el EKF | S |

---

## 2. Planta física — Convertidor Boost

```
        L = 88 µH
  Vin ──┤├──┬──────┬──────┬────── vC (salida)
  12V       │      │      │
            │     ═╪═ C    │
            │    3300µF    │
          ┌─┴─┐           │
    Gate →│MOS│            │
          │FET│           ═╪═ R = 10 Ω
          └─┬─┘            │
            │              │
  GND ──────┴──────────────┴────── GND
```

**Parámetros físicos:**

| Parámetro | Valor | Descripción |
|-----------|-------|-------------|
| `Vin` | 12 V | Tensión de entrada |
| `Vref` | 24 V | Tensión de salida deseada |
| `L` | 88 µH | Inductancia del inductor |
| `C` | 3300 µF | Capacitancia del capacitor de salida |
| `R` | 10 Ω | Resistencia de carga nominal |
| `fsw` | 50 kHz | Frecuencia de conmutación |
| `Ts` | 20 µs | Período de muestreo (1/fsw) |
| `D*` | 0.5 | Ciclo de trabajo de equilibrio |
| `iL*` | 4.8 A | Corriente de equilibrio del inductor |

**Punto de operación (equilibrio):**

```
D* = 1 - Vin/Vref = 1 - 12/24 = 0.5
iL* = Vin / (Dp² × R) = 12 / (0.5² × 10) = 4.8 A
vC* = Vref = 24 V
```

---

## 3. Diagrama de bloques completo

### 3.1 Modelo Simulink (Build_Circuit_MPC.slx)

El modelo se construye dinámicamente con `build_circuit_model.m`. La topología es:

```
                        PLANTA (Simscape)
┌──────────────────────────────────────────────────────────────────────────┐
│                                                                          │
│  Vin ──[L]──[iL_sensor?]──┬──[D1]──┬──[C]──┬──[R_load]──┬── vC        │
│                            │        │        │            │              │
│                          [MOSFET]   │        │         [vC_sensor]       │
│                            │        │        │            │              │
│  GND ──────────────────────┴────────┴────────┴────────────┴── GND       │
│                                                                          │
└──────────────────────────────────────────────────────────────────────────┘

                    CONVERSIÓN DE SEÑALES
┌──────────────────────────────────────────────────────────────────────────┐
│                                                                          │
│  [vC_sensor] ──[PS2S_vC]──[vC_MA (FIR)]──[ZOH_vC]──┬── iL_Predictor   │
│                                                      ├── MPC_Controller │
│                                                      └── Log_vC         │
│                                                                          │
│  [iL_sensor?]──[PS2S_iL]──[iL_MA (FIR)]──[ZOH_iL]──┬── Log_iL         │
│                                                      ├── MPC_Controller │
│                                                      └── iL_Predictor   │
│                                                                          │
│  [MOSFET gate] ←──[S2PS_gate]←──[Cast_s]←──[Comp]←──┬── ZOH_d         │
│                                                        └── Carrier      │
│                                                                          │
└──────────────────────────────────────────────────────────────────────────┘

                      CONTROL (MATLAB Functions)
┌──────────────────────────────────────────────────────────────────────────┐
│                                                                          │
│  ┌─────────────────┐     ┌──────────────────┐     ┌──────────────────┐  │
│  │  iL_Predictor   │────▶│  MPC_Controller  │────▶│  MPC_Mem (1/z)  │──┤
│  │  (EKF v3)       │     │  (pi_mpc_ctrl)   │     │  IC = u_star    │  │
│  │                 │     │                  │     └──────────────────┘  │
│  │  Entradas:      │     │  Entradas:       │             │             │
│  │   1: vC_meas    │     │   1: iL_hat      │             ▼             │
│  │   2: d_prev     │     │   2: vC_meas     │     ┌──────────────────┐  │
│  │   3: i_meas     │     │   3: i_meas      │     │  ZOH_d (Ts_sim) │  │
│  │   4: sens_pres  │     │   4: sens_pres   │     └────────┬─────────┘  │
│  │                 │     │                  │              │             │
│  │  Salida:        │     │  Salida:         │              ▼             │
│  │   1: iL_hat     │     │   1: duty (d)    │     ┌──────────────────┐  │
│  └─────────────────┘     └──────────────────┘     │  Carrier (sierra)│  │
│                                                    │  0..1 @ 50 kHz  │  │
│                                                    └────────┬─────────┘  │
│                                                             │             │
│                                                    ┌────────▼─────────┐  │
│                                                    │  Comp: d > carrier│ │
│                                                    │  → gate signal   │  │
│                                                    └──────────────────┘  │
│                                                                          │
└──────────────────────────────────────────────────────────────────────────┘
```

---

## 4. Flujo de señales paso a paso

Cada 20 µs (Ts), el controlador ejecuta la siguiente secuencia. Cada paso se describe con el archivo que lo implementa:

### 4.1 Diagrama de flujo del wrapper (mpc_step_sim.m)

```
┌─────────────────────────────────────────────────────────────────────────┐
│                    INICIALIZACIÓN (solo primer paso)                    │
│  Archivo: mpc_step_sim.m, líneas 40-101                                │
│                                                                         │
│  1. Cargar parámetros:                                                  │
│     ├─ Modo SIM:    boost_config_sim() + evalin('base','p')            │
│     └─ Modo RT:     boost_config_rt()                                  │
│                                                                         │
│  2. Calcular modelo linealizado:                                        │
│     └─ [Ac,Bc,Cc,Ad,Bd,Cd] = linearize_boost(p)                      │
│                                                                         │
│  3. Construir matrices MPC:                                             │
│     └─ mpc_data = build_mpc_matrices(Ad, Bd, Cd, p)                   │
│                                                                         │
│  4. Inicializar estados:                                                │
│     ├─ x_km1 = [iL0; vC0]     (estado del predictor)                  │
│     ├─ u_prev = u_star = 0.5  (duty previo)                           │
│     ├─ obs_s = gpio_observer_init(...)  (estado del observador GPIO)   │
│     ├─ sh_prot = sensor_health_init(8)  (salud sensor protección)      │
│     └─ sh_current = sensor_health_init(8) (salud sensor regulación)    │
│                                                                         │
└────────────────────────────────────┬────────────────────────────────────┘
                                     │
                                     ▼
┌─────────────────────────────────────────────────────────────────────────┐
│                    PASO 1: OBSERVADOR GPIO                              │
│  Archivo: gpio_observer_step.m                                         │
│  Señales: iL, vC, Ts, obs_p, obs_s                                     │
│                                                                         │
│  Observador de corriente de carga (I_dc) y tensión de entrada (Vin).    │
│  Calcula residuo para detección de perturbaciones.                      │
│  Salida: resid_obs = |dvC/dt_real - dvC/dt_modelo|                    │
│                                                                         │
│  NOTA: Este observador es AUXILIAR. El controlador NO lo usa para      │
│  regular. Solo alimenta al detector de perturbaciones.                  │
│                                                                         │
└────────────────────────────────────┬────────────────────────────────────┘
                                     │
                                     ▼
┌─────────────────────────────────────────────────────────────────────────┐
│                    PASO 2: DETECTOR DE PERTURBACIONES                  │
│  Archivo: disturbance_detector.m                                       │
│  Señales: iL, vC, x_km1, u_prev, p, ekf, resid_obs                   │
│                                                                         │
│  Compara evolución real vs predicción del modelo lineal.               │
│  Si |vC_real - vC_predicha| > umbral → perturbación detectada.        │
│  Salida: disturbance_state = {detected, severity, residuo}             │
│                                                                         │
│  IMPORTANTE: Por defecto DESACTIVADO (p.hybrid.disable_disturbance_    │
│  detector = true). El MPC rechaza perturbaciones solo con              │
│  realimentación de vC.                                                  │
│                                                                         │
└────────────────────────────────────┬────────────────────────────────────┘
                                     │
                                     ▼
┌─────────────────────────────────────────────────────────────────────────┐
│                    PASO 3: ESTIMACIÓN DE CARGA (G_proxy)               │
│  Archivo: mpc_step_sim.m, líneas 132-169                               │
│  Señales: iL, vC, u_prev → G_proxy                                     │
│                                                                         │
│  Calcula la conductancia de carga estimada:                             │
│    G_proxy = (1-d) × iL / vC ≈ 1/R_eff                                │
│                                                                         │
│  Filtro EMA adaptativo sobre G_proxy:                                  │
│    ├─ Con sensor:     fc ~ 240 Hz (rápido)                            │
│    └─ Sin sensor:     fc ~ 40 Hz (lento, rompe realimentación)        │
│                                                                         │
│  Propósito: alimenta al gain scheduler y a la re-linearización MPC.    │
│  NO se usa directamente para la referencia de corriente.               │
│                                                                         │
└────────────────────────────────────┬────────────────────────────────────┘
                                     │
                                     ▼
┌─────────────────────────────────────────────────────────────────────────┐
│                    PASO 4: RE-LINEALIZACIÓN MPC                        │
│  Archivo: mpc_step_sim.m, líneas 171-208                               │
│  Señales: G_proxy, p, mpc_data_active → mpc_data_cache                │
│                                                                         │
│  Recalcula las matrices MPC si la carga estimada cambió >10%:          │
│    R_est = 1/G_proxy                                                    │
│    linearize_boost(p con R_est) → Ad, Bd                                │
│    build_mpc_matrices(Ad, Bd, Cd, p) → mpc_data_cache                 │
│                                                                         │
│  También detecta transiciones CCM↔DCM y ajusta Bd.                    │
│  Esto permite que el MPC se adapte a cambios de carga sin              │
│  sintonización manual.                                                  │
│                                                                         │
└────────────────────────────────────┬────────────────────────────────────┘
                                     │
                                     ▼
┌─────────────────────────────────────────────────────────────────────────┐
│                    PASO 5: GAIN SCHEDULING                              │
│  Archivo: gain_scheduler.m                                             │
│  Señales: G_proxy, rw_prev, p → rw_new                                │
│                                                                         │
│  Ajusta el peso rw del MPC según la carga estimada.                    │
│  Con sched.enable = false (default): rw_new = p.rw = fijo.            │
│  Con sched.enable = true: interpola tabla rw(G) con rate-limit.       │
│                                                                         │
└────────────────────────────────────┬────────────────────────────────────┘
                                     │
                                     ▼
┌─────────────────────────────────────────────────────────────────────────┐
│                    PASO 6: REFERENCIA DE CORRIENTE (PI DE TENSIÓN)     │
│  Archivo: mpc_step_sim.m, líneas 222-256                               │
│  Señales: vC, G_proxy, p → iL_ref_dynamic                             │
│                                                                         │
│  Calcula la referencia de corriente para el lazo interno:              │
│                                                                         │
│  ┌──────────────────────────────────────────────────────────────────┐   │
│  │  Feedforward:  iL_ref_ff = G_proxy × vC² / Vin                │   │
│  │  (Para boost CCM: Pin = Pout → Vin×iL = vC²×G → iL = G×vC²/Vin)│   │
│  │                                                                  │   │
│  │  PI corrector:                                                   │   │
│  │    error_vC = Vref - vC                                          │   │
│  │    integral += error_vC × Ts (saturado ±0.5)                    │   │
│  │    iL_ref_pi = Kp × error_vC + Ki × integral                    │   │
│  │                                                                  │   │
│  │  Combinación: iL_ref_dynamic = iL_ref_ff + iL_ref_pi            │   │
│  │  Rate limiter asimétrico: bajada 2 A/step, subida 6 A/step     │   │
│  │  Saturación: [iL_min, iL_max] = [0, 9.6 A]                    │   │
│  └──────────────────────────────────────────────────────────────────┘   │
│                                                                         │
│  NOTA: En modo sensorless, Ki se reduce a 2.0 (vs 3.0 con sensor)    │
│  para evitar windup excesivo con iL oscilante.                         │
│                                                                         │
└────────────────────────────────────┬────────────────────────────────────┘
                                     │
                                     ▼
┌─────────────────────────────────────────────────────────────────────────┐
│                    PASO 7: HEALTH CHECK DEL SENSOR                     │
│  Archivo: sensor_health_check.m                                        │
│  Señales: i_meas, sensor_present, iL_hat, p, sh_current               │
│                                                                         │
│  Decide si el sensor de corriente es confiable:                        │
│    Chequeo 1: ¿Está presente y es finito?                              │
│    Chequeo 2: ¿Está en rango físico [-1, 15] A?                       │
│    Chequeo 3: ¿Es plausible contra el EKF?                             │
│    Chequeo 4: ¿Está "pegado" (sensor muerto)?                         │
│                                                                         │
│  Histeresis: adopción lenta (50 muestras), abandono rápido (5).      │
│  Si pasa TODOS → iL_feedback = i_meas (sensor real).                  │
│  Si falla CUALQUIERA → iL_feedback = iL_hat (predicción EKF).        │
│                                                                         │
└────────────────────────────────────┬────────────────────────────────────┘
                                     │
                                     ▼
┌─────────────────────────────────────────────────────────────────────────┐
│                    PASO 8: CONTROLADOR PI+MPC HÍBRIDO                  │
│  Archivo: pi_mpc_controller.m                                          │
│  Señales: x_k, x_km1, u_prev, yref, iL_ref, p, mpc_data,            │
│           disturbance_state → d_raw                                    │
│                                                                         │
│  ┌────────────────────────────────────────────────────────────────┐     │
│  │  1. PI externo (tensión):                                     │     │
│  │     u_PI = u_star + Kp×e + Ki×∫e + Kd×de/dt + u_ff           │     │
│  │     (con anti-windup, escalamiento por severidad)              │     │
│  │                                                                │     │
│  │  2. MPC interno (corriente):                                   │     │
│  │     ξ_k = [iL - iL_ref; vC - Vref]  (error de tracking)      │     │
│  │     H = F'×F + rw×I  (Hessiana del QP)                       │     │
│  │     f = F'×Φ×ξ_k  (gradiente lineal)                         │     │
│  │     lb ≤ Δu ≤ ub  (restricciones de caja)                    │     │
│  │     ΔU = qp_cd_box(H, f, lb, ub)  (solver por coordenadas)   │     │
│  │     u_MPC = u_prev + Δu(1)                                   │     │
│  │                                                                │     │
│  │  3. Mezcla adaptativa:                                        │     │
│  │     α = f(|e_iL|, |e_vC|, severidad)  (0.12 a 0.85)         │     │
│  │     u_k = (1-α) × u_PI + α × u_MPC                          │     │
│  │                                                                │     │
│  │  4. Rate limiter final:                                       │     │
│  │     |u_k - u_prev| ≤ final_delta_max (0.08)                  │     │
│  └────────────────────────────────────────────────────────────────┘     │
│                                                                         │
│  El MPC predice iL y vC a lo largo de Np=75 pasos y optimiza el       │
│  control sobre un horizonte de Nc=3 pasos. El PI ofrece acción         │
│  integral que el MPC puro no tiene, evitando offset en régimen.        │
│                                                                         │
└────────────────────────────────────┬────────────────────────────────────┘
                                     │
                                     ▼
┌─────────────────────────────────────────────────────────────────────────┐
│                    PASO 9: SAFETY LIMITER DE CORRIENTE                 │
│  Archivo: iL_current_controller.m                                      │
│  Señales: iL_ref, iL_feedback, d_mpc → d_current                      │
│                                                                         │
│  Solo REDUCE duty si iL > iL_safety_limit (9.12 A):                   │
│    delta_d = -Kp × (iL - iL_safety_limit)                             │
│    d_current = saturar(d_mpc + delta_d)                                │
│  En operación normal: d_current = d_mpc (sin cambio).                  │
│                                                                         │
└────────────────────────────────────┬────────────────────────────────────┘
                                     │
                                     ▼
┌─────────────────────────────────────────────────────────────────────────┐
│                    PASO 10: PROTECCIÓN OCP                             │
│  Archivo: overcurrent_supervisor.m                                     │
│  Señales: iL_acc, d → d_safe                                          │
│                                                                         │
│  Usa una SEGUNDA instancia independiente del EKF (iL_acc) para         │
│  protección. Separa el estado del observador de regulación del de      │
│  protección (evita que el clamp perturbe la estimación).               │
│                                                                         │
│  ┌──────────────────────────────────────────────────────────────────┐   │
│  │  iL_acc < 10 A:     NO toca el duty (regulación intacta)      │   │
│  │  10 A < iL_acc < 14 A: foldback proporcional                   │   │
│  │                       d_safe = d - Kp_cc × (iL - 10)          │   │
│  │  iL_acc > 14 A:     trip duro con histeresis                   │   │
│  │                       d_safe = d - d_drop (0.20)               │   │
│  └──────────────────────────────────────────────────────────────────┘   │
│                                                                         │
└────────────────────────────────────┬────────────────────────────────────┘
                                     │
                                     ▼
┌─────────────────────────────────────────────────────────────────────────┐
│                    PASO 11: LÍMITE D CEILING/FLOOR                     │
│  Archivo: mpc_step_sim.m, líneas 356-364                               │
│                                                                         │
│  Si iL > iL_ref + 1.0 A y d > 0.52:  d = 0.52 (techo anti-overshoot) │
│  Si vC > Vref + 0.02 V y d < 0.48:   d = 0.48 (piso anti-DCM)        │
│                                                                         │
└────────────────────────────────────┬────────────────────────────────────┘
                                     │
                                     ▼
                              duty final → PWM → MOSFET
```

---

## 5. Estimador EKF de corriente (iL Predictor)

**Archivos:** `iL_ekf.m`, `iL_predictor_step.m`

El EKF estima la corriente del inductor `iL` y la conductancia de carga `G` a partir de la tensión medida `vC` y el duty cycle `d`. Opera como un modelo aumentado de 3 estados:

### 5.1 Modelo del EKF

```
Estado: x = [iL; vC; G]

Predicción (modelo bilineal del Boost en CCM):
  iL_p = iL + (Ts/L) × (Vin - r_eff×iL - Dp×vC - Dp×Vf)
  vC_p = vC + (Ts/C) × (Dp×iL - G×vC)
  G_p  = G

donde:
  Dp = 1 - d
  r_eff = rL + d×Ron_mosfet + Dp×Ron_diode
```

### 5.2 Matrices del EKF

```
Jacobiano F (predicción):
  F = [ 1-Ts×r_eff/L,  -Ts×Dp/L,      0  ]
      [ Ts×Dp/C,        1-Ts×G/C,   -Ts×vC/C ]
      [ 0,               0,           1       ]

Matrices de ruido:
  Q = diag([σ²_iL, σ²_vC, σ²_G])     (ruido de proceso)
  R = diag([R_vc, R_iin])             (ruido de medida)
```

### 5.3 Canal de medición (H)

El EKF siempre usa una estructura fija de 2 canales (codegen-safe):

```
H = [0 1 0]    → Canal 1: mide vC (siempre activo)
    [1 0 0]    → Canal 2: mide i_in (condicional)
```

**Canal 2 — tres modos:**

| Modo | Condición | z₂ | R_iin | Descripción |
|------|-----------|-----|-------|-------------|
| **Shunt** | `sensor_present && sensor OK` | `i_in_meas` | `σ²_iin` | Sensor real: carga plenamente observable |
| **Ancla** | `sensorless && anchor_w > 0` | `Dp×vC²/(R_known×Vin)` | `R_anchor²/eff_w` | Pseudo-medida de balance de potencia |
| **Predicción** | Sin shunt, sin ancla | `iL_p` | `1e12` | Canal desactivado (innovación ≈ 0) |

**Ancla de balance de potencia (modo sensorless):**
La corriente del inductor NO es observable desde solo vC en régimen (vC = Vin/Dp para cualquier carga). El ancla inyecta una pseudo-medida basada en el balance de potencia `Pin = Pout` → `iL = G×vC²/Vin` usando `R_known = 10 Ω` (carga nominal conocida). Esto evita que iL_hat "riele al piso" en lazo cerrado.

### 5.4 Ganancia de Kalman y límites

```
S = H×P×H' + R          (matriz de innovación)
K = P×H' / S             (ganancia de Kalman)

Clamp de K(3,1) si K_G_max < Inf:
  |K(3,1)| ≤ K_G_max     (evita saltos en G)
```

### 5.5 Compensación de retardo (Fase C)

Si `delay_steps > 0`, propaga `iL_hat` adelante ese número de pasos con el mismo `d_prev` para alinear con el instante de actuación del PWM.

### 5.6 Segunda instancia (protección)

`mpc_step_sim.m` línea 347 llama a `iL_ekf()` una segunda vez con su propio estado persistente. Esta instancia alimenta SOLO al `overcurrent_supervisor` y está separada de la del lazo de regulación.

---

## 6. Validación de salud del sensor

**Archivos:** `sensor_health_check.m`, `sensor_health_init.m`

### 6.1 Arquitectura

```
                ┌────────────────────────────────────────────┐
  i_meas ──────▶│          sensor_health_check               │
  sensor_pres ─▶│                                            │──▶ use_meas (bool)
  iL_pred ─────▶│  Chequeo 1: presencia y finitud            │──▶ i_use (i_meas o NaN)
  d_prev ──────▶│  Chequeo 2: rango físico [-1, 15] A       │──▶ health (struct)
  p ───────────▶│  Chequeo 3: plausibilidad |i_meas-iL_pred| │──▶ st (estado actualizado)
  st ──────────▶│    ≤ max_resid (8.0 A)                     │
                │  Chequeo 4: sensor "pegado"                │
                │    (predicción se mueve pero sensor plano) │
                │                                            │
                │  Histeresis:                               │
                │    Adopción lenta: good_cnt ≥ 50           │
                │    Abandono rápido:  bad_cnt ≥ 5           │
                └────────────────────────────────────────────┘
```

### 6.2 Importante: sin persistent internos

El estado viaja por `st` (struct pasado como parámetro). Cada punto de llamada (regulación y protección) mantiene su PROPIO `st`. Esto evita el bug de "doble-avance" del buffer que ocurriría con un persistent compartido.

### 6.3 Compatibilidad con modo sensorless

Con `sensor_present = false`:
- `present = false` desde la primera muestra
- `use_meas = false` siempre
- `i_use = NaN` siempre
- Resultado: bit-a-bit idéntico al sensorless sin health check

---

## 7. Controlador PI+MPC híbrido

**Archivo:** `pi_mpc_controller.m`

### 7.1 Arquitectura dual

```
                    ┌─────────────────────────────────────────────┐
  error_vC ────────▶│  PI EXTERNO (tensión)                      │
  (Vref - vC)      │                                             │
                    │  u_PI = u_star + Kp×e + Ki×∫e + Kd×de/dt   │
                    │        + u_ff (feedforward)                │
                    │  anti-windup: integral ± I_limit            │
                    └──────────────────┬──────────────────────────┘
                                       │ u_PI
                                       ▼
                    ┌─────────────────────────────────────────────┐
  ξ_k = [iL-iL_ref;│  MPC INTERNO (corriente + tensión)          │
   vC-Vref] ──────▶│                                             │
                    │  H = F'×F + rw×I    (Nc×Nc = 3×3)         │
                    │  f = F'×Φ×ξ_k       (Nc×1)                │
                    │  ΔU = qp_cd_box(H, f, lb, ub)             │
                    │  u_MPC = u_prev + ΔU(1)                   │
                    └──────────────────┬──────────────────────────┘
                                       │ u_MPC
                                       ▼
                    ┌─────────────────────────────────────────────┐
                    │  MEZCLA ADAPTATIVA                         │
                    │                                             │
                    │  α = f(|e_iL|, |e_vC|, severidad)          │
                    │  u_k = (1-α) × u_PI + α × u_MPC           │
                    │                                             │
                    │  Sensorless: α max = 0.60                  │
                    │  Con sensor: α puede llegar a 0.85         │
                    │  Perturbación: α sube con severidad        │
                    └──────────────────┬──────────────────────────┘
                                       │ u_k
                                       ▼
                              duty → rate limiter → salida
```

### 7.2 Solver QP (qp_cd_box.m)

El QP se resuelve por **descenso por coordenadas** (Gauss-Seidel primal). No necesita Optimization Toolbox.

```
min  (1/2) ΔU'×H×ΔU + f'×ΔU
s.a. lb ≤ ΔU ≤ ub

Método: para cada componente i:
  ΔU(i) = proyectar(ΔU(i) - g(i)/H(i,i), lb(i), ub(i))
  actualizar gradiente: g = g + H(:,i) × diff

Convergencia: < 30 iteraciones típico (H = F'F + rw×I, rw > 0 → H PD)
```

### 7.3 Acción de emergencia predictiva

Si `enable_predictive_emergency = true`:
- Predice vC un paso adelante
- Si vC_pred > Vref + 0.15 V Y dvC/dt > 0 Y severidad > 0.50
- Limita u_PI y reduce integral un factor `emerg_int_keep = 0.98`

---

## 8. Protección de sobrecorriente

**Archivos:** `overcurrent_supervisor.m`, `iL_current_controller.m`

### 8.1 Arquitectura de protección en capas

```
  iL crudo (del EKF 2ª instancia)
         │
         ▼
  ┌──────────────────────────────────────────────┐
  │  CAPA 1: iL_current_controller              │
  │  (safety limiter, NO tracking)               │
  │                                              │
  │  Si iL > iL_safety_limit (9.12 A):          │
  │    delta_d = -Kp × (iL - 9.12)              │
  │    d = saturar(d_mpc + delta_d)             │
  └──────────────────┬───────────────────────────┘
                     │ d
                     ▼
  ┌──────────────────────────────────────────────┐
  │  CAPA 2: overcurrent_supervisor              │
  │  (foldback + trip duro)                       │
  │                                              │
  │  iL < 10 A:    sin cambio (regulación libre)│
  │  10-14 A:      foldback proporcional         │
  │  > 14 A:       trip duro con histeresis      │
  └──────────────────┬───────────────────────────┘
                     │ d_safe
                     ▼
  ┌──────────────────────────────────────────────┐
  │  CAPA 3: D ceiling/floor                     │
  │                                              │
  │  Si iL > iL_ref + 1.0: d = min(d, 0.52)    │
  │  Si vC > Vref + 0.02:  d = max(d, 0.48)    │
  └──────────────────┬───────────────────────────┘
                     │ d final
                     ▼
               PWM → MOSFET
```

**ADVERTENCIA:** Esta es protección de SOFTWARE. En hardware real, la OCP primaria DEBE ser un comparador por hardware sobre la corriente del switch.

---

## 9. Modo con sensor vs. modo sensorless

### 9.1 Diferencias clave

| Aspecto | Modo con sensor | Modo sensorless |
|---------|-----------------|-----------------|
| **Medición de iL** | Sensor de corriente (shunt de entrada) | EKF v3 (solo vC + duty) |
| **Observableiedad** | Plena (2 medidas: vC + iL) | Parcial (solo vC; iL no observable en régimen) |
| **Ancla EKF** | Desactivada (canal B usa sensor real) | Activada (balance de potencia: iL = G×vC²/Vin) |
| **Filtro G_proxy** | fc ~ 240 Hz (rápido) | fc ~ 40 Hz (lento, rompe realimentación) |
| **Ki del PI** | 3.0 (full) | 2.0 (reducido, menos windup) |
| **Alpha MPC max** | 0.85 | 0.60 (limitado, evita resonancia LC) |
| **RMSE iL_hat** | ~0.024 A (0.37%) | ~0.70 A (10.5%, techo físico) |
| **Salud del sensor** | Validado en tiempo real | No aplica |
| **Modelo .slx** | `Boost_Circuit_MPC_sensor` | `Boost_Circuit_MPC` |

### 9.2 Diagrama de selección automática de fuente

```
                    ┌─────────────────────────────┐
  i_meas ─────────▶│    sensor_health_check       │
  sensor_present ─▶│                             │──▶ use_meas = true  → i_use = i_meas
  iL_hat ─────────▶│  ¿Sensor sano y confiable?  │       (canal B: carga observable)
                   │                             │
                   └──────────────┬──────────────┘
                                  │ use_meas = false
                                  ▼
                         i_use = NaN
                         (canal A: sensorless)
```

### 9.3 Impacto en el comportamiento

**Con sensor:**
- El MPC recibe iL real del sensor → tracking preciso de corriente
- El EKF usa el canal B [vC; i_in] → convergencia instantánea
- El gain scheduling es efectivo (G observable en tiempo real)
- Respuesta a perturbaciones: más rápida y precisa

**Sensorless:**
- El MPC recibe iL_hat del EKF → tracking con sesgo ~0.7 A
- El EKF usa solo vC + ancla → G convergent lento
- El gain scheduling es poco efectivo (G no confiable)
- Respuesta a perturbaciones: más lenta, con overshoot mayor

---

## 10. Estructura de archivos y dependencias

```
ProgramaTesis/
├── build_circuit_model.m          ← Genera el .slx dinámicamente (SOLO MATLAB)
├── run_circuit_sim.m              ← Ejecuta la simulación (SOLO MATLAB)
├── prepare_circuit_simulation.m   ← Prepara IC y persistentes (SOLO MATLAB)
├── verify_codegen_readiness.m     ← Verifica compatibilidad codegen
│
├── models/
│   ├── Boost_Circuit_MPC.slx          ← Modelo sensorless
│   └── Boost_Circuit_MPC_sensor.slx   ← Modelo con sensor
│
└── lib/
    ├── boost_config_sim.m         ← Parámetros para simulación (source of truth)
    ├── boost_config_rt.m          ← Parámetros para codegen/RT (codegen-safe)
    ├── boost_rt_constants.m       ← Constantes para funciones en lazo (RT-safe)
    │
    ├── control/
    │   ├── mpc_step_sim.m            ← WRAPPER PRINCIPAL del lazo de control
    │   ├── pi_mpc_controller.m       ← Controlador PI+MPC híbrido
    │   ├── iL_ekf.m                  ← EKF 3-estados [iL; vC; G]
    │   ├── iL_predictor_step.m       ← Wrapper del EKF para bloque Simulink
    │   ├── build_mpc_matrices.m      ← Construye matrices predictivas del MPC
    │   ├── qp_cd_box.m              ← Solver QP por descenso por coordenadas
    │   ├── disturbance_detector.m   ← Detección de perturbaciones no modeladas
    │   ├── gain_scheduler.m         ← Auto-resintonización del peso rw
    │   ├── overcurrent_supervisor.m ← Protección OCP (foldback + trip)
    │   ├── iL_current_controller.m  ← Safety limiter de corriente
    │   ├── sensor_health_check.m    ← Validación de salud del sensor
    │   ├── sensor_health_init.m     ← Estado inicial para health check
    │   ├── gpio_observer_init.m     ← Init del observador GPIO auxiliar
    │   └── gpio_observer_step.m     ← Paso del observador GPIO
    │
    └── model/
        ├── linearize_boost.m        ← Linealización Jacobiana del Boost
        └── compute_equilibrium.m    ← Punto de equilibrio (x*, u*)
```

### 10.1 Grafo de dependencias (lib/control/)

```
mpc_step_sim.m
├── boost_config_sim()       [solo en MATLAB]
├── boost_config_rt()        [solo en codegen]
├── linearize_boost(p)
│   └── compute_equilibrium(Vref, p)
├── build_mpc_matrices(Ad, Bd, Cd, p)
├── gpio_observer_step(...)
├── disturbance_detector(...)
│   └── linearize_boost(p)
├── gain_scheduler(G_proxy, rw_prev, p)
├── sensor_health_check(i_meas, ..., sh)
│   └── pack_health(...)    [helper local]
├── pi_mpc_controller(x_k, ..., mpc_data, ..., disturbance_state)
│   └── qp_cd_box(H, f, lb, ub)
├── iL_current_controller(...)
├── iL_ekf(vC, d, i_use)    [segunda instancia]
│   └── boost_rt_constants()
├── overcurrent_supervisor(iL_acc, d)
│   └── boost_rt_constants()
└── sensor_health_init(N)
```

---

## 11. Parámetros y configuración

### 11.1 Parámetros físicos (no modificar sin recalcular)

```matlab
p.L    = 88e-6;      % [H]   Inductancia
p.C    = 3300e-6;    % [F]   Capacitancia
p.R    = 10;         % [Ω]   Resistencia de carga
p.Vin  = 12;         % [V]   Tensión de entrada
p.Vref = 24;         % [V]   Tensión de referencia
p.fsw  = 50e3;       % [Hz]  Frecuencia de conmutación
p.Ts   = 1/p.fsw;    % [s]   Período de muestreo = 20 µs
```

### 11.2 Parámetros MPC

```matlab
p.Np = 75;           % Horizonte de predicción
p.Nc = 3;            % Horizonte de control
p.rw = 0.05;         % Peso sobre Δu en el QP
p.Q_iL = 2.0;        % Peso sobre error de iL (relativo a Q_vC)
p.Q_vC = 1.0;        % Peso sobre error de vC
```

### 11.3 Parámetros del controlador PI

```matlab
p.hybrid.Kp = 0.75;          % Proporcional sobre error de vC
p.hybrid.Ki = 3.00;          % Integral sobre error de vC
p.hybrid.Kd = 0.00;          % Derivado (desactivado)
p.hybrid.I_limit = 0.5;      % Saturación del integrador
p.hybrid.ff_gain = 0.12;     % Ganancia del feedforward
p.hybrid.Kvi = 350;          % Integral de tensión en iL_ref
p.hybrid.final_delta_max = 0.08;  % Rate limiter del duty
```

### 11.4 Parámetros del EKF

```matlab
p.ekf.Vf_model = 0.0;         % Vf del modelo (0 = sin sesgo)
p.ekf.sigma_iL_proc = 0.08;   % Ruido de proceso iL
p.ekf.sigma_vC_proc = 0.01;   % Ruido de proceso vC
p.ekf.sigma_G_proc = 0.001;   % Ruido de proceso G (lento)
p.ekf.sigma_vC_meas = 0.05;   % Ruido de medida vC
p.ekf.sigma_iin_meas = 0.20;  % Ruido de medida shunt
p.ekf.vc_prefilter_n = 15;    % EMA de vC (suaviza)
p.ekf.anchor_w = 0.6;         % Peso del ancla (sensorless)
p.ekf.R_anchor = 4.0;         % Desviación pseudo-medida [A]
p.ekf.K_G_max = Inf;          % Clamp de K(3) (desactivado)
p.ekf.delay_steps = 0;        % Compensación de retardo
```

### 11.5 Parámetros de protección (en boost_rt_constants.m)

```matlab
p.prot.enable = true;
p.prot.iL_cc = 10.0;    % Umbral CC (foldback)
p.prot.Kp_cc = 0.06;    % Ganancia foldback [duty/A]
p.prot.iL_hard = 14.0;   % Trip duro
p.prot.d_drop = 0.20;    % Recorte en trip
```

Nota: estos parámetros viven en `boost_rt_constants.m` y `boost_config_rt.m`, NO en `boost_config_sim.m`. El `overcurrent_supervisor` siempre los lee de `boost_rt_constants()`.

### 11.6 Sincronización entre archivos

Los parámetros DEBEN coincidir en los 3 archivos de configuración:

| Archivo | Uso | Cuándo se ejecuta |
|---------|-----|-------------------|
| `boost_config_sim.m` | Simulación de escritorio | `run_circuit_sim()` en MATLAB |
| `boost_config_rt.m` | Code generation | `mpc_step_sim` en modo `~coder.target('MATLAB')` |
| `boost_rt_constants.m` | Funciones en lazo | `iL_ekf`, `overcurrent_supervisor`, `gain_scheduler` |

---

## 12. Guía para modificaciones seguras

### 12.1 Reglas de oro

1. **NUNCA modificar `boost_config_sim.m` sin sincronizar `boost_config_rt.m` y `boost_rt_constants.m`**
2. **NUNCA modificar una función de control sin verificar ambos modos** (sensor y sensorless)
3. **SIEMPRE ejecutar `clear all` antes de simular** (resetea persistentes)
4. **NUNCA agregar `try/catch`, `evalin`, `fopen`, `fprintf`** en funciones de control (no son codegen-safe)
5. **NUNCA usar dimensiones variables** en structs o buffers (deben ser fijos para codegen)

### 12.2 Modificar un parámetro físico

```matlab
% 1. Modificar boost_config_sim.m (source of truth)
p.C = 4700e-6;  % Cambiar capacitancia

% 2. Sincronizar boost_config_rt.m
p.C = 4700e-6;

% 3. Sincronizar boost_rt_constants.m
pr.C = 4700e-6;

% 4. Recalcular equilibrio (verify manually)
%    iL* = Vin / (Dp² × R) = 12 / (0.25 × 10) = 4.8 A (no cambia con C)

% 5. Recalcular linealización (verify manually)
%    Ac, Bd dependen de L, C, R → verificar que los polos siguen estables

% 6. Simular ambos modos
run_circuit_sim(struct('model','Boost_Circuit_MPC_sensor','Tstop',0.1))
run_circuit_sim(struct('model','Boost_Circuit_MPC','Tstop',0.1))
```

### 12.3 Modificar ganancias del controlador

```matlab
% 1. Modificar boost_config_sim.m
p.hybrid.Kp = 1.0;  % Cambiar Kp

% 2. Sincronizar boost_config_rt.m
p.hybrid.Kp = 1.0;

% 3. NO necesita sincronizar boost_rt_constants.m (no tiene hybrid.Kp)

% 4. Simular y verificar:
%    - vC llega a 24V sin overshoot excesivo
%    - iL no excede 9.6 A
%    - Sin ciclo límite
%    - Sin oscilación sostenida
```

### 12.4 Agregar un nuevo parámetro

```matlab
% 1. Agregar a boost_config_sim.m
p.nuevo_parametro = valor;

% 2. Agregar a boost_config_rt.m
p.nuevo_parametro = valor;

% 3. Agregar a boost_rt_constants.m (SOLO si se usa en funciones en lazo)
pr.nuevo_parametro = valor;

% 4. Usar en la función de control correspondiente
%    Si es constante: acceder como p.nuevo_parametro
%    Si es dinámico: guardarlo en variable persistente
```

### 12.5 Agregar una nueva función de control

```matlab
% 1. Crear archivo en lib/control/
function [salida] = nueva_funcion(entrada, p) %#codegen
    % SIEMPRE incluir %#codegen
    % NO usar try/catch, evalin, fopen
    % Usar solo tipos fijos (double, logical)
    % Todos los buffers deben tener tamaño fijo
end

% 2. Agregar a la cadena de dependencias en mpc_step_sim.m
% 3. Agregar clear en prepare_circuit_simulation.m (línea 48)
% 4. Agregar verificación en verify_codegen_readiness.m
% 5. Simular ambos modos
```

### 12.6 Qué NO modificar

| Elemento | Razón |
|----------|-------|
| `p.Np`, `p.Nc` | Cambian dimensiones de matrices MPC → rompe codegen |
| `p.sens.win_n` | Cambia tamaño de buffers → rompe codegen |
| `p.Ts`, `p.fsw` | Cambian frecuencia de control → inestabilidad |
| `p.u_min`, `p.u_max` | Cambian rango de operación → saturación |
| `qp_cd_box.m` | Solver QP — no es codegen-safe si se modifica incorrectamente |
| `iL_ekf.m` | EKF — cualquier cambio puede causar divergencia |

---

## 13. Ejecución y validación

### 13.1 Simulación de escritorio

```matlab
% Sensor (vC=24V, iL=4.87A, RMSE~0.1A)
clear all; close all;
addpath(genpath('lib'));
run_circuit_sim(struct('model','Boost_Circuit_MPC_sensor','Tstop',0.1))

% Sensorless (vC=24V, iL=9.5A con ancla EKF)
clear all; close all;
addpath(genpath('lib'));
run_circuit_sim(struct('model','Boost_Circuit_MPC','Tstop',0.1))
```

### 13.2 Métricas de validación esperadas

| Métrica | Modo con sensor | Modo sensorless |
|---------|-----------------|-----------------|
| vC final | ~24.0 V | ~24.0 V |
| iL final | ~4.87 A | ~9.5 A (estimado) |
| RMSE iL (sensor vs EKF) | < 0.1 A | N/A |
| iL_hat (EKF) | ~4.27 A | ~4.27 A |
| Tiempo de settling vC | < 15 ms | < 20 ms |

### 13.3 Rebuild del modelo Simulink

```matlab
% Reconstruir el .slx desde cero (requiere Simscape Electrical)
build_circuit_model(struct('open', false, 'Tstop', 0.1))
```

---

## 14. Compatibilidad OPAL-RT

### 14.1 Checklist de codegen

- [x] Todas las funciones de control tienen `#%codegen`
- [x] Sin `try/catch` fuera de `coder.target('MATLAB')`
- [x] Sin `evalin`/`assignin` fuera de `coder.target('MATLAB')`
- [x] Sin `fopen`/`fprintf` fuera de `coder.target('MATLAB')`
- [x] Buffers con tamaño fijo (`sensor_health_init(8)`)
- [x] Structs con layouts deterministas
- [x] Sin memoria dinámica en el lazo de control
- [x] Parámetros sincronizados entre `boost_config_sim`, `boost_config_rt`, `boost_rt_constants`

### 14.2 Verificaciones pendientes (requieren hardware OPAL-RT)

| Verificación | Qué comprobar |
|--------------|---------------|
| Target codegen | `ert.tlc` o `opal_main.tlc` configurado en el `.slx` |
| Sample time | Charts MPC y Predictor a 20 µs |
| Simscape blocks | MOSFET, Diode, L, C soportados por OPAL-RT |
| `expm` de 2×2 | Soportado por el target de codegen |
| RAM usage | Persistentes + structs dentro de límites del hardware |

---

*Documento generado para el proyecto de tesis — Universidad Distrital FJC, 2026.*
