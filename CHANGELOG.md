# Changelog

All notable changes to this project are documented here. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and the project uses
[Semantic Versioning](https://semver.org/).

## [Unreleased]

## [0.1.0]

### Added
- `dobot_v1.DobotV1`: serial driver for the Dobot V1.0 controller that connects without
  rebooting the Arduino Mega, decodes telemetry and raises `PoseFault` on NaN telemetry.
- `dobot_v1.protocol`: pure frame builders for target, joint, relative, trace, jog,
  config and speed-ratio commands.
- `dobot-server`: optional Flask web jog UI (`pip install dobot-v1[server]`).
