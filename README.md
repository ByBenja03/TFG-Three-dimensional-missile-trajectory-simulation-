# Three-dimensional missile trajectory simulation using different guidance laws

MATLAB simulator for studying three-dimensional missile-target engagements under
different guidance laws and evasive target maneuvers.

The project models a local flat-Earth inertial frame with:

- `X`: downrange axis.
- `Y`: lateral/cross-range axis.
- `Z`: altitude axis, positive upward.

State variables are handled in SI units. Acceleration limits entered as `*_g`
fields are converted internally with `g0 = 9.81 m/s^2`.

## Main capabilities

- 3D missile and target trajectory propagation with RK4 integration.
- Missile acceleration saturation through `a_max_g` and `use_actuator`.
- Launch heading errors in pitch and yaw for both missile and target.
- Base and improved time-to-go estimation.
- Classical and predictive guidance laws.
- Deterministic, periodic, reactive, stochastic, and drone-like target maneuvers.
- Batch comparison script for multiple guidance laws over the same scenario.

## Repository layout

```text
.
|-- MotorSimulador3D/
|   |-- sim_3d.m                                  # Core simulation engine
|   |-- guidance_law.m                            # Missile guidance laws
|   |-- target_maneuver.m                         # Target maneuver models
|   |-- Escenario_Control_sim_3d.m                # Single-scenario example
|   |-- Escenario_Control_Comparativa_Basic_v1.m  # Batch comparison example
|   |-- build_bangbang_data.m                     # Stochastic maneuver helper
|   `-- *.m                                       # RK4 and estimator helpers
|-- ScriptsVerificaciones/                        # Numerical verification scripts
|-- resources/project/                            # MATLAB project metadata
|-- MatlabGIT-TFG-guiado.prj                      # MATLAB project file
`-- README.md
```

## Requirements

- MATLAB, preferably a recent release.
- No external dependencies are required by the core simulator.

You can either open `MatlabGIT-TFG-guiado.prj` from MATLAB or add the simulator
folder to the MATLAB path manually.

## Quick start

From the repository root in MATLAB:

```matlab
addpath(genpath("MotorSimulador3D"));
```

Run the single-scenario example:

```matlab
run("MotorSimulador3D/Escenario_Control_sim_3d.m");
```

Or create a minimal scenario directly:

```matlab
addpath(genpath("MotorSimulador3D"));

s = struct();
s.dt = 0.01;
s.Tmax = 60;
s.a_max_g = 20;
s.use_actuator = true;
s.rk4_type = "FROZEN";

s.m_pos0 = [0; 0; 0];
s.m_vel0 = [300; 0; 0];
s.t_pos0 = [5000; 500; 100];
s.t_vel0 = [0; 0; 0];

s.r_impact_threshold = 5;
s.min_Vc_for_tgo = 5;

s.m_pitch_err_deg = 0;
s.m_yaw_err_deg = 0;
s.t_pitch_err_deg = 0;
s.t_yaw_err_deg = 0;
s.print_summary = true;

s.tgo_estimacion = struct("type", "BASE");
s.target_parameters = struct("target_type", "NON_MANEUVER");
s.guidance_parameters = struct( ...
    "law_type", "TPN", ...
    "N_PROGRAMADO", 3, ...
    "tgo_factor_protection", 10);

sim = sim_3d(s);

plot3(sim.m_pos(1,:), sim.m_pos(2,:), sim.m_pos(3,:), "b-", ...
      sim.t_pos(1,:), sim.t_pos(2,:), sim.t_pos(3,:), "r--");
grid on;
xlabel("X [m]");
ylabel("Y [m]");
zlabel("Z [m]");
legend("Missile", "Target");
```

## Scenario structure

The core entry point is:

```matlab
sim = sim_3d(scenario);
```

Important top-level fields:

| Field | Description |
| --- | --- |
| `dt` | Simulation step, in seconds. |
| `Tmax` | Maximum simulation time, in seconds. |
| `a_max_g` | Missile acceleration limit, in g. |
| `use_actuator` | Enables missile acceleration saturation when true. |
| `rk4_type` | Integration mode: `"FROZEN"` or `"UPDATED"`. |
| `m_pos0`, `m_vel0` | Initial missile position and velocity, 3x1 vectors. |
| `t_pos0`, `t_vel0` | Initial target position and velocity, 3x1 vectors. |
| `r_impact_threshold` | Distance threshold used to declare impact. |
| `min_Vc_for_tgo` | Minimum closing velocity used by the time-to-go estimator. |
| `m_pitch_err_deg`, `m_yaw_err_deg` | Missile initial heading errors, in degrees. |
| `t_pitch_err_deg`, `t_yaw_err_deg` | Target initial heading errors, in degrees. |
| `print_summary` | Prints a textual simulation summary when true. |
| `tgo_estimacion` | Time-to-go estimator configuration. |
| `guidance_parameters` | Guidance-law configuration. |
| `target_parameters` | Target maneuver configuration. |

## Guidance laws

Set `scenario.guidance_parameters.law_type` to one of:

| Law | Notes |
| --- | --- |
| `TPN` | True proportional navigation, implemented through perpendicular ZEM. |
| `PPN` | Pure proportional navigation, applied relative to missile velocity. |
| `APN` | Augmented proportional navigation using target acceleration. |
| `WEAVE` | Guidance for sinusoidal weaving targets. Valid for `WEAVE_2D` and `WEAVE_3D` periodic targets. |
| `PREDICTIVE_GUIDANCE` | Propagates the target over the estimated time-to-go and commands against predicted ZEM. |

Common fields:

```matlab
guidance_parameters.law_type = "TPN";
guidance_parameters.N_PROGRAMADO = 3;
guidance_parameters.tgo_factor_protection = 10;
```

Predictive guidance supports:

- `VENTANA_CONOCIDA`
- `INICIO_CONOCIDO`
- `ACELERACION_CONGELADA`
- `MANIOBRA_SUPUESTA`

Example:

```matlab
guidance_parameters.law_type = "PREDICTIVE_GUIDANCE";
guidance_parameters.predictive_variant = "VENTANA_CONOCIDA";
guidance_parameters.predictive_dt_factor = 5;
```

## Target maneuvers

Set `scenario.target_parameters.target_type` to one of:

| Type | Description |
| --- | --- |
| `NON_MANEUVER` | Non-maneuvering target. |
| `STEP` | Constant lateral acceleration during `[t_on, t_off]`. |
| `RAMP` | Linearly increasing lateral acceleration. |
| `PARABOLIC` | Quadratically increasing lateral acceleration. |
| `PERIODIC` | Periodic evasive maneuver. |
| `REACTIVE` | Maneuver activated by engagement geometry. |
| `BANG_BANG_STOCHASTIC` | Stochastic sign-switching lateral acceleration. |
| `DRONE_CIRCLE` | Drone-like circular maneuver. |
| `DRONE_REVERSION` | Drone-like acceleration reversion maneuver. |
| `DRONE_STOP_AND_GO` | Drone-like stop-and-go maneuver. |

Periodic subtypes are selected with `target_parameters.periodic_type`:

- `WEAVE_2D`
- `WEAVE_3D`
- `BARREL_ROLL`
- `VERTICAL_S`

Reactive subtypes are selected with `target_parameters.reactive_type`:

- `STEP_REACTIVE`
- `WEAVE_3D_REACTIVE`
- `BREAK_TURN`
- `DRONE_REACTIVE_REVERSION`

Basic maneuver fields:

```matlab
target_parameters.target_type = "STEP";
target_parameters.a_tlatmax_g = 2;
target_parameters.t_on = 20;
target_parameters.t_off = 30;
target_parameters.e_ref = [1; 0; 1];
```

For stochastic bang-bang maneuvers:

```matlab
bb_data = build_bangbang_data(t_on, t_off, lambda_bangbang, sign0);
target_parameters.target_type = "BANG_BANG_STOCHASTIC";
target_parameters.bb_data = bb_data;
```

## Simulation output

`sim_3d` returns a struct with state histories, step histories, intercept
metrics, and summary text.

Common output fields:

| Field | Description |
| --- | --- |
| `t_state` | Time vector for state histories. |
| `t_step` | Time vector for per-step quantities. |
| `m_pos`, `m_vel` | Missile position and velocity histories. |
| `t_pos`, `t_vel` | Target position and velocity histories. |
| `range` | Missile-target distance over time. |
| `Vc` | Closing velocity. |
| `tgo` | Estimated time-to-go. |
| `a_cmd` | Commanded missile acceleration. |
| `a_act` | Applied missile acceleration after saturation. |
| `a_t` | Target acceleration. |
| `ZEM`, `ZEM_PERP` | Zero-effort miss vectors. |
| `impact`, `impact_time` | Intercept flag and intercept time. |
| `miss_distance` | Final miss distance or minimum range. |
| `summary` | Text summary of the engagement. |

## Batch comparison

`MotorSimulador3D/Escenario_Control_Comparativa_Basic_v1.m` runs several
guidance laws against the same target scenario, plots comparative figures, and
writes:

- `output/resultados_lote_sim_3d.mat`
- `output/resultados_lote_sim_3d.csv`

Use this script as a starting point for comparing miss distance, impact time,
acceleration demand, and the cost metric:

```matlab
J = integral |a_act|^2 dt
```

## Verification scripts

`ScriptsVerificaciones/` contains focused checks for numerical differentiation
and estimator behavior. These scripts are useful when changing:

- `estimador_a_t.m`
- `estimador_jerk_t.m`
- `estimador_tgo.m`
- RK4 update logic

## Notes

- The simulator assumes a local flat-Earth, non-rotating frame.
- `FROZEN` RK4 keeps accelerations fixed inside each integration step.
- `UPDATED` RK4 reevaluates target and guidance-related quantities during the step.
- Use smaller `dt` values for higher fidelity, especially with high-frequency
  periodic maneuvers.
- Large batch runs with `dt = 0.001` and long `Tmax` values can be slow because
  the simulator stores full histories and generates many plots.
