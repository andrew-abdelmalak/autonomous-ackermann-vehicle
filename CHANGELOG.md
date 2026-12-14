# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

## [2.0.0] - 2026-12-14

### Changed

- **Breaking:** the ROS 2 package is now `ackermann_vehicle`; nodes, launch files (full stack: `autonomy_stack.launch.py`), the vehicle model folder (`models/ackermann_vehicle`) and the Pico sketch folder are renamed by content. Update `ros2 launch` and `ros2 run` commands that used the old names.
- Archived report PDFs, paper figure files and site images renamed by content.
- `arduino/setup-arduino-cli` action bumped to 2.1.0; matplotlib 3.11.2 with numpy kept on the ROS 2 Jazzy major version.

### Added

- Project site on GitHub Pages, with an "Ask the paper" search that runs in the browser.

### Fixed

- Removed an unsupported scale claim; the filter test runs are described exactly.

## [1.1.0] - 2026-11-14

### Added

- Deterministic `pytest` unit and localization verification suite covering angle wrapping, quintic blend, Ackermann kinematics, SDF obstacle parsing and racing clearance planning, city loop projection, PID speed and Stanley lateral control laws, and 5-state Kalman filter gain checks.
- SHA-pinned GitHub Actions CI running Ruff lint/formatting, ROS 2 Jazzy `colcon build` and `colcon test`, and `arduino-cli` builds for Arduino Uno and Raspberry Pi Pico sketches.
- Community health files, issue forms, pull request template, release categorization config, Dependabot configuration, and citation metadata.

### Changed

- Consolidated ROS 2 Python nodes into one package and embedded firmware under `arduino/` (the package and its nodes were renamed in 2.0.0).
- Synchronized IEEE paper equations, Kalman noise matrices, controller gain descriptions, firmware specs, and verified bibliography entries with the repository source code.
- Removed duplicate `desired_speed` key in the planning launch dictionary and made `matplotlib` import lazy inside `save_artifacts_to_disk()` so headless ROS 2 environments can import and test all nodes cleanly.

## [1.0.0] - 2026-06-29

### Added

- Integrated ROS 2 Jazzy and Gazebo Harmonic Ackermann vehicle stack covering open-loop teleoperation, longitudinal PID and lateral Stanley controllers, three-track geometry-aware planner and collision monitor, and 5-state Kalman localization with CSV/PNG evaluation export.
- Arduino Uno (`vehicle_controller.ino`) and Raspberry Pi Pico RP2040 (`pico_all_tracks.ino`) serial actuator and IMU/encoder firmware.
- Compiled IEEE paper (`docs/autonomous_ackermann_vehicle_paper.pdf`), LaTeX source (`paper/main.tex`), and archived literature review and final report PDFs (`docs/`).

[Unreleased]: https://github.com/andrew-abdelmalak/autonomous-ackermann-vehicle/compare/v2.0.0...HEAD
[2.0.0]: https://github.com/andrew-abdelmalak/autonomous-ackermann-vehicle/compare/v1.1.0...v2.0.0
[1.1.0]: https://github.com/andrew-abdelmalak/autonomous-ackermann-vehicle/compare/v1.0.0...v1.1.0
[1.0.0]: https://github.com/andrew-abdelmalak/autonomous-ackermann-vehicle/releases/tag/v1.0.0
