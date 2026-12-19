# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added

- Package `a2` (practice A2, occupancy grid mapping): wheel encoder odometry and log-odds occupancy grid built with the Hokuyo lidar, driven by the A1 wall follower (see `docs/PLAN_A2.md`)
- Scripts `a2_mapping.py`, `a2_calibrate_lidar.py`, `a2_fakesim.py` and `a2_report.py`
- Optional dependency group `report` (matplotlib)
- `a2_calibrate_lidar.py` checks the beam order and angles against the vision sensor packets, which is conclusive wherever the robot is
- Odometry drift correction (phase 3): scan matching against the map (`a2/scan_matching.py`, likelihood field + two-level correlative search) fused with an EKF in `Odometry`; on by default, `--no-correct` disables it
- Controller improvement 5: the robot changes wall after every full loop (±360° accumulated turn), alternating interior walls and the outer boundary
- `a2_fakesim.py --slip` to simulate wheel slip; the fake sonars are now cones
- `a2_report.py`: result table with improvements, drift correction, seed, wall changes and corrected scans
- `a2_mapping.py --match-min-gain` (scan matching acceptance threshold, 0 = always correct) and `a2_scene_topview.py` (top view of the scene)

### Fixed

- Exact Hokuyo beam angles, verified in CoppeliaSim: two blocks of 342 beams with the endpoints included (step 120°/341)
- Ctrl+C in `a2_mapping.py` no longer breaks the ZMQ socket in the middle of a call; the map is saved before stopping the robot

## [0.2.0] - 2026-09-21

### Added

- Package `coppeliasim_core`
- Jupyter Notebooks

### Changed

- Repository structure
- Standalone Python scripts
- Notebook for the seminar S11
- Installation procedure and example of use in `README.md`

### Deprecated

- `set_speed()` in class `P3DX`

### Removed

- Matlab support

### Fixed

- Scenes compatible with CoppeliaSim 4.10.0
- Lidar data sending
- Typos in `CHANGELOG.md`

### Security

## [0.1.1] - 2026-04-16

### Added

- CHANGELOG file

### Changed

- Python ZMQ API documentation

### Removed

- `config.bash` file

### Fixed

- Broken dependencies Coppelia 4.9.0

## [0.1.0] - 2023-03-01

- Initial release

[unreleased]: https://github.com/jdlope/robotica/compare/v0.2.0...HEAD
[0.2.0]: https://github.com/jdlope/robotica/compare/v0.1.1...v0.2.0
[0.1.1]: https://github.com/jdlope/robotica/compare/v0.1.0...v0.1.1
[0.1.0]: https://github.com/jdlope/robotica/releases/tag/v0.1.0

<!--
### Added
### Changed
### Deprecated
### Removed
### Fixed
### Security
-->
