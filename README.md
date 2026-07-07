# Trajectory Control for a Modified Mobile Robot — MATLAB → Embedded → Real Validation

PID trajectory control for a modified mobile robot (wheeled platform), taken through
the **full engineering cycle**: analytical design in MATLAB, iterative gain search
under a hard voltage constraint, embedded deployment, and validation against real
trajectory data logged from the physical robot.

<p align="center">
  <img src="analisis_trayectoria_robot.png" alt="Trajectory analysis" width="70%">
</p>

## Highlights

- **Constraint-aware PID synthesis** ([LAB2.m](LAB2.m)): dominant poles are placed from
  settling-time (≤ 4 s) and overshoot (≤ 40 %) specs, then `Kp` is found by iterative
  search so the control effort never exceeds the **±3 V actuator limit** — checked by
  simulating the actual control signal, not just the output response.
- **Discrete gains exported for the embedded target** (`Kp`, `Ki`, `Kd`, 20 ms sampling)
  and deployed via [PlatformIO](platformio.ini) (`src/`, `include/`, `lib/`).
- **Cascade and servo-system variants** in Simulink (`.slxc`) with parameter sets
  (`parametros_pid.mat`, `parametros_cascada.mat`).
- **Real-vs-desired trajectory validation** with Python
  ([visualizador_trayectoria.py](visualizador_trayectoria.py),
  [visualizar_real.py](visualizar_real.py)) over logged data ([datos_robot.csv](datos_robot.csv)):

| Desired | Real |
|---|---|
| ![desired](trayectoria_deseada.png) | ![real](trayectoria_real.png) |

## Structure

```
LAB2.m                        PID design + voltage-constrained gain search
LAB3*.m, LAB4*.m, LAB5/       follow-up labs: cascade control, trajectory tracking
src/ include/ lib/            embedded firmware (PlatformIO)
visualizador_trayectoria.py   trajectory visualization / comparison (Python)
datos_robot.csv               logged runs from the physical system
```

## Run

```matlab
% MATLAB — design and simulate
LAB2
```

```bash
# firmware
pio run -t upload

# visualization
python visualizador_trayectoria.py
```

---
*Course project — Control Systems, Mechatronics Engineering, PUCP.*
