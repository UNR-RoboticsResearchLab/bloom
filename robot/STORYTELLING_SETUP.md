# Storytelling platform

## Companion repository

Requires a separate checkout of:
https://github.com/UNR-RoboticsResearchLab/m-sarg

Version used during development:
01162f6834cb450e741ecd1128f7904a5d48227e

## Working development setup

- ROS 2 Jazzy / Python 3.12
- Python environment with access to ROS system packages
- Python dependencies from llm_module/requirements.txt and
  tts_module/requirements.txt, plus aiohttp
- PulseAudio playback through paplay
- Azure credentials configured locally; never commit credentials
- m_sarg_msgs built in the m-sarg workspace

## Start on the development computer

source /opt/ros/jazzy/setup.bash
source /workspace/m-sarg/install/local_setup.bash
source /workspace/bloom/robot/install/local_setup.bash
source /workspace/venvs/bloom-llm/bin/activate
cd /workspace/bloom/robot

ros2 launch /workspace/bloom/robot/launch/storytelling_platform.launch.py motion_preview:=true

Researcher controls: http://localhost:8770/
Robot face: http://localhost:8771/

Preview mode prints nod requests without sending motor commands.
The launch does not start a motor driver.

## Moving to M

Override robot_root, m_sarg_root, python_executable, and log_dir
with the actual paths on M.

Use face_kiosk:=true to request automatic full-screen face opening.
Verify the display session, microphone, speaker, network access,
and physical movements on M before study use.

Real nod requests require motion_preview:=false and a running
m-sarg servo driver. Physical nod settings remain unverified on M.

## Install storytelling Python dependencies

Use a Python 3.12 virtual environment created with
--system-site-packages so it can access the ROS Jazzy Python packages.

With that environment activated, run from Bloom's robot directory:

    python -m pip install -r requirements-storytelling.txt
    python -m pip check

These versions were recorded on the development computer.
Installation and operation on the Raspberry Pi still require verification.

## Other prerequisites

These are not installed by the Python requirements file:

- ROS 2 Jazzy, including launch_ros, rclpy, std_msgs, and std_srvs.
- colcon and the dependencies required to build m_sarg_msgs.
- Linux audio libraries required by Azure Speech.
- paplay, supplied by Ubuntu's pulseaudio-utils package, with a working
  PulseAudio-compatible audio server.
- A graphical session and supported browser for the local M face.
- The separate m-sarg repository and its documented robot-kit/hardware
  dependencies when physical movements are enabled.
- Azure credentials configured locally outside Git.

The researcher's control webpage uses Python's standard library and
does not need a separate frontend dependency installation.
