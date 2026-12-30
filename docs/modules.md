# Architecture and evidence

## Module manager

```mermaid
flowchart LR
  A[Preview] --> B{Valid signals and schema?}
  B -->|Yes| C[Install without changing the active task]
  B -->|No| D[Reject]
  C --> E[Activate]
  E --> F[Clear route, target, approval and commands]
  F --> G[Selected role]
  G -->|Remove active role| H[Standby]
```

The included catalog contains vision, follow, environment, LiDAR view, people count and logging. For a live UI example run the hub and open /modules. The registry persists across restarts. Session approval and target state must be reacquired. Imported JSON packages operate on approved scalar signals. See [the worked example](../src/DEVELOPERS.md).

## ROS 2 design from the original project report

![Intended ROS 2 topology](ros-design.png)

This reconstruction documents the intended ROS 2 topology. It was not captured with rqt_graph. The running station uses local HTTP and the benchmark calls controller functions directly. Do not use these measurements to infer ROS transport latency.

## Sensor views

In the station select LiDAR View to inspect every fourth point from the forward scan. In the physical prototype the team used RViz for sensor inspection. The physical prototype was unavailable during the benchmark. No synchronized hardware comparison, physical stop distance or real-world validation is claimed.

## Interruption and monitoring tests

The interruption test starts with a paired and approved track and a positive velocity request, then invokes vision, monitoring, stop or removal. It checks the output state and tries the previous approval against a fresh selection. All 30 cases per operation passed in the local release check. This is a sequential test with generated frames.

Survey estimates use each completed pilot route sampled once per second. A 0.2 m grid excludes cells within 0.25 m of samples and below 0.42 m of mapped clearance. The reference is the analytic field at arrival. A 1 m Gaussian bandwidth was chosen for exploratory comparison after the pilot.

| Estimator | Temperature °C | RH points | PM2.5 µg/m³ |
|---|---:|---:|---:|
| Route mean | 2.12 | 6.66 | 14.52 |
| Nearest | 1.77 | 4.93 | 12.94 |
| Gaussian | 1.59 | 4.51 | 12.39 |
| Inverse squared distance | 0.95 | 2.89 | 12.96 |

Two surveys are insufficient for ranking methods across buildings. No interpolation result validates instrument accuracy.

## Visual walkthrough

The original demonstration starts with six built-in applications installed. Select **Import module**, choose Clearance.zabof and inspect its sensor requirements before installation.

![Catalog before import](catalog.png)

Clearance Watch appears as a seventh installed application. The active role remains Standby until the operator explicitly activates a capability.

![Installed packages after importing Clearance Watch](installed.png)

The LiDAR View example below shows a simulated obstacle at 0.88 m. The red marker identifies the stop zone. This frame is from an interface demonstration, not a braking measurement.

![Simulated scan and forward range](lidar.png)

## Survey reconstruction

Run python plot_survey.py from the src directory to regenerate this figure from the first pilot survey. Orange denotes the sampled route. White denotes omitted points. Each reference and estimate pair uses the same scale.

![Reference fields and inverse squared distance estimates](survey.png)
