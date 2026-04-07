# PX4 Ground-Safe Sync Dashboard

Single-page PX4 SITL dashboard for:

- ground-only parameter sync
- QGC-visible sync events
- version-compatible reference mapping
- stock PX4 reset and recovery

The intended workflow on a new machine is:

```bash
./setup.sh
./doctor.sh
./run.sh
```

## Quick Start

### 1. Clone this repo

```bash
git clone <your-repo-url> "Parameter System"
cd "Parameter System"
```

### 2. Install dashboard dependencies

```bash
./setup.sh
```

This creates `.venv`, installs Python packages from [requirements.txt](/home/ahmet/Parameter%20System/requirements.txt), and creates `.env` from [.env.example](/home/ahmet/Parameter%20System/.env.example).

### 3. Verify the machine

```bash
./doctor.sh
```

Required checks:

- Python and Python packages are OK
- PX4 repo exists
- PX4 SITL binary is built

Optional checks:

- QGroundControl in `PATH`
- browser auto-open support
- `gz` CLI in `PATH`

### 4. Start everything

```bash
./run.sh
```

This starts:

- PX4 SITL
- the dashboard on `http://localhost:5050`
- Chrome / Chromium when available
- QGroundControl when available

## Required Dependencies

### Python

- Python 3.10+
- `Flask`
- `pymavlink`

Installed automatically by [setup.sh](/home/ahmet/Parameter%20System/setup.sh).

### PX4 SITL

Expected at one of:

- `~/PX4-Autopilot`
- `/opt/PX4-Autopilot`

The SITL binary must exist at:

```text
build/px4_sitl_default/bin/px4
```

If PX4 is not installed yet:

```bash
git clone --recursive https://github.com/PX4/PX4-Autopilot.git ~/PX4-Autopilot
cd ~/PX4-Autopilot
bash ./Tools/setup/ubuntu.sh
make px4_sitl_default
```

## Local Configuration

Optional launcher overrides live in `.env`.

Start by copying:

```bash
cp .env.example .env
```

Useful variables:

- `PX4_DIR`
- `DASHBOARD_HOST`
- `DASHBOARD_PORT`
- `SITL_PROFILE`
- `OPEN_BROWSER`
- `OPEN_QGC`
- `PX4_GZ_WORLD`
- `PX4_SIM_SPEED_FACTOR`
- `PX4_HOME_LAT`
- `PX4_HOME_LON`
- `PX4_HOME_ALT`

## What `run.sh` Does

[run.sh](/home/ahmet/Parameter%20System/run.sh) now supports the current project structure:

- loads `.env` automatically
- prefers `.venv/bin/python` when available
- checks that `flask` and `pymavlink` are installed
- starts PX4 through [sitl_manager.sh](/home/ahmet/Parameter%20System/sitl_manager.sh)
- starts the latest [dashboard.py](/home/ahmet/Parameter%20System/dashboard.py)
- opens the dashboard and QGC when enabled

## Main Product Behavior

- Parameters are written only while PX4 is on the ground and disarmed.
- Airborne reference changes are deferred; no `PARAM_SET` is sent.
- Sync lifecycle messages are emitted to QGroundControl as `STATUSTEXT`.
- Server references go through version mapping and safety filtering before diff/write.

## Troubleshooting

### Dashboard says Python packages are missing

Run:

```bash
./setup.sh
```

### PX4 binary is missing

Build SITL:

```bash
cd ~/PX4-Autopilot
make px4_sitl_default
```

### Browser or QGC should not auto-open

Set these in `.env`:

```bash
OPEN_BROWSER=0
OPEN_QGC=0
```

### Gazebo Ogre2 does not open in VMware

Use the helper scripts in [tools](/home/ahmet/Parameter%20System/tools):

- [disable_vmware_ogre2_vbs.ps1](/home/ahmet/Parameter%20System/tools/windows/disable_vmware_ogre2_vbs.ps1)
- [check_vmware_ogre2_status.ps1](/home/ahmet/Parameter%20System/tools/windows/check_vmware_ogre2_status.ps1)
- [check_guest_gl.sh](/home/ahmet/Parameter%20System/tools/check_guest_gl.sh)

If Ogre2 remains unavailable, the dashboard can still open 3D view using the working fallback renderer.
