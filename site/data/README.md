# Localization replay data

The site is wired to the CSV history exported by `kalman_localization.py`:

```text
time_sec,ideal_x,ideal_y,ideal_theta,ideal_speed,ideal_yaw_rate,
noisy_x,noisy_y,noisy_theta,noisy_speed,noisy_yaw_rate,
filtered_x,filtered_y,filtered_theta,filtered_speed,filtered_yaw_rate
```

The raw straight-track and racing-track exports were not present in the supplied checkout or in `EXTRA/portfolio/aav-gz` and `EXTRA/portfolio/aav-scripts` when this prototype was built. They are intentionally not reconstructed from the PNG figures or from the README summary values. Add the real exports as `straight.csv` and `racing.csv` here to enable the replay panel.

`metrics.json` contains only the README summary table values. It is not a substitute for the raw trace.
