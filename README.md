# RocketSim

Unity rocket landing simulation built around ML-Agents training, configurable rocket parts, scenario selection, telemetry logging, and inference playback for trained models.

This repository is a curated CV/portfolio export containing the core authored scripts, prefabs, materials, UI styles, and selected assets.

## Screenshots

![Rocket configuration panel showing adjustable body, fuel, engine layout, thrust, throttle, and spacing controls.](Docs/images/rocket-parts-config.png)

The parts panel lets the user change rocket dimensions, fuel load, engine count, thrust, throttle limits, fin layout, and other physical parameters before training or inference.

![Scenario panel showing training and inference modes with selectable landing, hover, hover tracking, takeoff, and belly-flop scenarios.](Docs/images/rocket-scenario-config.png)

Scenario configuration supports both ML-Agents training and saved-model inference, with multiple task profiles for different control problems.

![Runtime simulation view with the rocket descending toward the landing pad and an on-screen telemetry HUD.](Docs/images/rocket-runtime-hud.png)

During simulation, the HUD displays altitude, vertical and horizontal velocity, thrust, fuel, gimbal angle, and the active rocket index.

![ML-Agents training running in a terminal alongside the Unity simulation view, showing step count and mean reward progress.](Docs/images/rocket-mlagents-training.png)

Training is launched from Unity and streams ML-Agents progress while the simulation runs multiple rocket agents in the scene.

## Telemetry Analysis

![Summary dashboard showing the main telemetry report for a training or inference run.](Docs/images/00_summary_dashboard.png)

The telemetry pipeline produces a summary dashboard for quickly reviewing run health, landing behavior, and high-level performance.

![Performance metrics report with aggregated run statistics.](Docs/images/00_performance_metrics.png)

Performance metrics give a compact view of reward progress, episode outcomes, and stability indicators.

![Goal tracking report showing distance and landing target behavior over time.](Docs/images/01_goal_tracking.png)

Goal tracking plots make it easier to evaluate whether the agent is converging toward the pad instead of only surviving in flight.

![Navigation bearing report showing heading and target alignment.](Docs/images/02_navigation_bearings.png)

Navigation analysis tracks bearing and alignment so steering behavior can be inspected separately from raw position error.

![Attitude and rotation report showing rocket orientation, tilt, and angular movement.](Docs/images/03_attitude_rotation.png)

Attitude and rotation plots help diagnose instability, over-correction, and loss of upright control.

![Velocity report showing vertical, horizontal, and relative speed metrics.](Docs/images/04_velocity.png)

Velocity telemetry separates descent rate, lateral drift, and overall speed, which are critical for landing quality.

![Control and fuel report showing throttle, gimbal, fin effort, and fuel usage.](Docs/images/05_control_fuel.png)

Control and fuel analysis shows how aggressively the policy uses engines and aerodynamic controls.

![Aerodynamic loads report showing dynamic pressure, stress, heat, and related load metrics.](Docs/images/06_aero_loads.png)

Aerodynamic load plots expose unsafe flight regimes that may not be obvious from reward alone.

![Reward report showing reward components and progression over time.](Docs/images/07_reward.png)

Reward plots are used to debug shaping, compare scenarios, and identify plateaus during training.

![Hover-track curriculum report showing curriculum progression over time.](Docs/images/08_hover_track_curriculum.png)

The hover-track curriculum report shows how the task difficulty changes as agents improve.

## What It Does

- Simulates a Falcon-style vertical landing vehicle with configurable body dimensions, fuel mass, engine layout, grid fins, RCS, wind, weather, and scenario settings.
- Uses Unity ML-Agents for training behaviors such as landing, hover, hover tracking, takeoff, and belly-flop recovery.
- Provides a UI Toolkit configuration panel for changing simulation, telemetry, scenario, and ML hyperparameter settings.
- Generates ML-Agents trainer YAML and JSON run configs from in-editor settings.
- Logs step and episode telemetry for analysis.
- Supports inference mode by loading trained models from `Assets/RocketSim/Resources/Models`.

## Repository Layout

```text
Assets/RocketSim/
  Materials/          Unity material assets
  Prefabs/            Exported training area prefabs
  Resources/Models/   Expected location for trained ONNX models
  Scenes/             Placeholder for Unity scenes
  Scripts/            Runtime, ML-Agent, telemetry, UI, and component scripts
  Textures/           UI/reference texture assets
  UI/Styles/          UI Toolkit USS styles
```
