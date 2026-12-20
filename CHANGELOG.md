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
- `a2_evaluate.py`: map accuracy against the scene top view (precision, phantom cells from double walls, wall coverage), origin of the phantom cells and map evolution between snapshots
- Raw sensor log (`raw_log.npz`: encoders and integrated scans) in every run, and `a2_replay.py` to rebuild a map with other parameters from it (identical with the same parameters); it also counts the occupied cells erased by each ray type
- Only hits closer than 3 m mark cells as occupied (`--occ-max-range`); the rays of farther hits stop 0.3 m before the hit and never lower occupied cells (`--far-margin`, `--far-keep-occupied`)
- Rays of near hits stop 0.1 m before the hit (`--hit-margin`, obstacle thickness of the inverse sensor model)
- The wall loop is closed by position: back within 0.5 m of the point where the robot started following the wall (`--loop-closure`, `--no-loop-closure` for the accumulated turn criterion, `--wall-loop-turn`)
- Stop criterion: the run ends after closing one loop around an interior wall and one around the outer boundary (`--stop-after-loops`)
- `a2_mapping.py --no-render` disables the CoppeliaSim scene rendering during the run (much lower CPU load)
- `a2_calibrate_lidar.py` measures the hit accuracy on a straight wall
- `a2_mapping.py --speed-scale k`: the same controller in fast motion (speeds ×k, accelerations ×k², times ÷k), to check that the mapping stays reliable at higher speeds (the demo video runs at k = 3); the map stays reliable up to k = 4 in CoppeliaSim and fails at k = 6 (scan matching window exceeded). The default, 1, is the final map configuration

### Changed

- A2 report in Word and PDF follows E1–E15 in order, distinguishes recorded runs from map reconstructions, and includes numbered figures, tables and cross-references. The draft and plan reflect the same structure.
- Shorter comments, docstrings and `--help` texts in `a2/` and `scripts/a2_*.py`: they only document what the code does and how to use it. Design decisions and references are in `docs/PLAN_A2.md`
- `a2.controller`: `a1_wall_follow_left` and `a1_wall_follow_right` renamed to `wall_follow_left` and `wall_follow_right`
- Comments and `--help` texts about the lidar rays use plainer terms: a ray "lowers the occupancy probability" of the cells it crosses (instead of "frees" them or "lowers" occupied cells)

### Removed

- ROS map output (`map.pgm` + `map.yaml`): ROS is not used, and the assignment only recommends an array or a bitmap image, so each run saves `map.npz` (log-odds, resolution and origin; loaded with `a2.load_map()`) and `map.png`. The existing files were deleted from `maps/`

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
