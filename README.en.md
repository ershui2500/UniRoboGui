# 🤖 UniRoboGui — Unitree SDK2 Web GUI for G1, R1, GO2 and A2 Robot Development and Debugging

<p align="center">
  <a href="README.md">简体中文</a> · <strong>English</strong>
</p>

Monitor live telemetry, 3D poses and camera feeds in your browser. Use the same workspace to build maps, navigate, tune joint targets and record motions. The controls adapt to the robot model and connected hardware.

[🚀 Quick deployment](#quick-deployment) · [💻 PC guide](docs/pc-guide.en.md) · [📋 Compare models](#compatibility) · [💡 Troubleshooting](#6-troubleshooting)

[![Four robots, one dashboard. Watch the 60-second UniRoboGui demo on YouTube](docs/screenshots/video-cover.en.jpg)](https://youtu.be/g97Jvo5LSZA)

**[▶ Watch the 60-second demo on YouTube](https://youtu.be/g97Jvo5LSZA)**

We recommend [installing on the robot](#quick-deployment) for access to onboard devices and services. You can also [run UniRoboGui on an Ubuntu PC](#pc-install) over a wired connection without installing anything on the robot.

---

## 🖥️ 1. Interface preview

These screenshots show the English interface in **G1 Mock mode**. The camera feeds and telemetry are simulated. See the [model comparison](#compatibility) for differences in hardware, accessories and services.

### 🎛️ 1.1 Integrated workstation

![UniRoboGui workstation](docs/screenshots/web-workstation.en.jpg)

View D435i color and depth feeds alongside the 29-DoF robot pose and Mid-360 point cloud. Track the robot as it builds a map, then reload the map, set an initial pose and plan a route with one or more waypoints.

### 📊 1.2 Robot status

![Live robot status](docs/screenshots/robot-status.en.jpg)

Check DDS update times, motion mode, battery status, odometry and IMU readings without taking control. Search for a joint by name to compare its angle, speed, torque and temperature with the 3D pose.

### 🦾 1.3 Robot debug console

![Joint debugging and motion recording](docs/screenshots/joint-debug.en.jpg)

Load the current pose as a starting point and adjust upper-body or full-body targets in radians or degrees. On G1, you can record hand-guided motions at 20 Hz, replay them and assign them to reserved controller shortcuts.

> **Before testing on hardware**, secure or support the robot, clear the area and check the current mode and safety interlocks. See [Motion and debugging safety](#motion-safety).

### 🔍 1.4 Diagnostics and raw data

![Robot diagnostics and raw data](docs/screenshots/diagnostics.en.jpg)

If data stops updating, check DDS initialization, LowState latency and service errors. For hardware issues, review motor temperatures, battery cell voltage differences, mainboard temperature and fan status. Fields with undocumented meanings retain their raw values for comparison with logs.

---

## 🧩 2. Feature overview

All four models share one C++17 server, `g1_web_server`, and the same HTTP and WebSocket interfaces. Select the model with `--robot` and check `/api/robot/manifest` for its configuration and capabilities. A visible control does not guarantee hardware readiness or successful testing on a physical robot.

| Module | What you can do |
| --- | --- |
| Workstation | View camera feeds, the 3D robot and the SLAM map alongside motion and voice controls. |
| Robot status | Monitor DDS, battery management, motion state, odometry, IMU readings and joint positions. |
| Diagnostics | Review motor, battery and mainboard health alongside service errors and raw readings. |
| 3D model | View the selected robot and its joint positions using locally bundled Three.js and URDF Loader assets. |
| SLAM and point clouds | Inspect live points, the accumulated map, the robot path and occupied voxels. |
| Maps | Build, save, load and download maps, exit mapping and set the initial pose. |
| Navigation | Set waypoints, pause, resume or cancel routes, and save tasks locally. Navigation is off by default on R1 and GO2. A2 requires JT128 hardware and matching services. |
| Cameras | G1 uses a D435i with librealsense. R1 uses fixed RGB and depth feeds. GO2 and A2 support RGB only. |
| Robot control | Use the safety lock, motion modes, keyboard controls, upper-body presets and motions stored in firmware. |
| Joint debugging and teaching | Adjust joint targets, record motions and assign controller shortcuts where supported. GO2 has full-body debugging only and no independent head control. |
| Speech recognition | On G1, R1 and A2, view recognition history and send transcripts to a language model. GO2 lacks speech recognition. |
| Text to speech | G1 supports local Kokoro and native speech. R1 defaults to native speech. GO2 uses Kokoro FP32 only. A2 defaults to native speech with optional Kokoro FP32. |
| Language models | Use onboard chat or an OpenAI-compatible API with custom prompts and preset answers. GO2 supports external text APIs only. Neither GO2 nor A2 has an onboard language model. |
| Language | Switch the web interface between English and Simplified Chinese. |
| Mock mode | Test the UI, HTTP, WebSocket and safety logic without initializing DDS. |

---

<a id="quick-deployment"></a>

## 🚀 3. Quick deployment

### 📍 Choose where to install

| Install on | Best for | Instructions |
| --- | --- | --- |
| **Robot (recommended default)** | Access to onboard cameras, perception and voice services | [Direct GitHub access](#online-install) · [Deploy from a PC](#from-pc) |
| **Ubuntu 22.04 x86_64 PC** | A wired connection without installing on the robot. Some features are limited. | [PC installation](#pc-install) · [Feature comparison](docs/pc-guide.en.md) |

Run `from-pc` on your computer to install UniRoboGui on the robot. Use `install --target pc` to run UniRoboGui on the computer itself.

### 🤖 Robot installation (recommended/default)

The commands, dependencies and services below apply to **robot installation**.

G1, R1, GO2 and A2 share the same deployment entry point: `scripts/deploy.sh`. The script never guesses the robot model: `--product` is **required**. Use `g1`, `r1`, `go2`, or `a2` for the corresponding robot.

General syntax:

```bash
bash scripts/deploy.sh <COMMAND> --product <g1|r1|go2|a2> [OPTIONS]
```

> `g1|r1|go2|a2` means “choose one”; do not type `g1|r1|go2|a2` literally. For example, use `--product g1` for G1 or `--product r1` for R1.

Supported commands:

| Command | Run it on | Purpose | Modifies the robot? |
| --- | --- | --- | --- |
| `install` | Robot | When the robot can reach GitHub: update source, prepare dependencies, perform a Release build and CTest, install/update the service, and run read-only acceptance checks | Yes |
| `from-pc` | Ubuntu/Linux PC that can reach GitHub and SSH to the robot | When the robot cannot reach GitHub: prepare resources on the PC, transfer them with SSH/rsync, then automatically install and verify on the robot | Yes |
| `check` | Robot | Check OS/architecture, DDS interface, packages, SDK, helpers, and other deployment prerequisites | No; it does not install or restart services |

Supported options (see [custom paths](#custom-project-and-dependency-paths) for directory and dependency options):

| Option | Required | Accepted values | Default / scope | Meaning |
| --- | --- | --- | --- | --- |
| `--product` | **Yes** | `g1`, `r1`, `go2`, `a2` | No default | Select the actual robot. Use `--product g1`, `r1`, `go2` or `a2` for the actual robot |
| `--host` | No | `USER@HOST` or an SSH Host alias | `from-pc` only; uses the product default address listed below | Override only when the actual address differs, for example `--host unitree@192.168.123.200` |
| `--lang` | No | `zh`, `en` | Default: `zh` | Changes deployment-script output language only; it does not change the Web UI language |
| `-h` / `--help` | No | None | Any scenario | Show the complete CLI help |

There is **no default robot model**; this prevents accidentally deploying G1 settings to an R1 or vice versa. For a first deployment, use one of these recommended templates based on **whether the robot itself can reach GitHub**, then replace `<PRODUCT>` with `g1`, `r1`, `go2`, or `a2`:

```bash
# Robot can reach GitHub: run on the robot
bash scripts/deploy.sh install --product <PRODUCT>

# Robot cannot reach GitHub: run on the online PC
bash scripts/deploy.sh from-pc --product <PRODUCT>
```

Choose one product column and one action below. Run each command from the cloned project root on the machine indicated; do not run all cells.

| Action / machine | G1 | R1 | GO2 | A2 |
| --- | --- | --- | --- | --- |
| Install/upgrade / robot | `bash scripts/deploy.sh install --product g1 --lang en` | `bash scripts/deploy.sh install --product r1 --lang en` | `bash scripts/deploy.sh install --product go2 --lang en` | `bash scripts/deploy.sh install --product a2 --lang en` |
| Transfer/install / PC | `bash scripts/deploy.sh from-pc --product g1 --lang en` | `bash scripts/deploy.sh from-pc --product r1 --lang en` | `bash scripts/deploy.sh from-pc --product go2 --lang en` | `bash scripts/deploy.sh from-pc --product a2 --lang en` |
| Read-only preflight / robot | `bash scripts/deploy.sh check --product g1 --lang en` | `bash scripts/deploy.sh check --product r1 --lang en` | `bash scripts/deploy.sh check --product go2 --lang en` | `bash scripts/deploy.sh check --product a2 --lang en` |

Use `bash scripts/deploy.sh --help` for help. `--lang en` changes script logs only.

Legacy `deploy_g1_*` / `install_g1*` Chinese and English scripts remain for one compatibility cycle only. They print a deprecation message and forward to `--product g1`.

### ✅ 3.1 Before robot deployment

Before cloning, the machine running `git clone` needs Git. For Method B, the online PC also needs `curl`, OpenSSH client, `rsync`, `python3` and `python3 -m pip`. On that PC, check with `command -v git curl ssh rsync python3` and `python3 -m pip --version`. If missing, install Ubuntu packages `git curl openssh-client rsync python3 python3-pip` on the PC first. Do not run robot commands in the PC terminal: a robot terminal means an SSH session logged in with a regular robot account (examples default to `unitree`) (or a terminal on the robot itself).

Method B transfers upstream sources/models/wheels, not Ubuntu system packages. Before an offline install, arrange any missing Ubuntu 20.04 arm64 (G1/R1/GO2) or Ubuntu 22.04 amd64 (A2) packages on the robot; the robot-side `check` lists missing prerequisites.


Target environment:

| Item | Requirement |
| --- | --- |
| Robot | Unitree G1 / R1 / GO2 / A2 currently registered in RobotRegistry |
| PC2 OS | G1/R1/GO2: Ubuntu 20.04 AArch64; A2: Ubuntu 22.04 x86_64 |
| User | Regular account; examples default to `unitree` |
| DDS interface | G1: `eth0`; R1: `eth10`; GO2 / A2: default `eth0`, verify on site |
| SDK prefix | G1: `/opt/unitree_robotics` or user prefix; R1/GO2/A2: default `/usr/local`, customizable |
| Web service | G1: `g1-web-control.service`; R1: `r1-web-control.service`; GO2: `go2-web-control.service`; A2: `a2-web-control.service` |
| Project directory | Recommended `/home/unitree/UniRoboGui`; any accessible directory is supported |
| Camera | G1 D435i/librealsense; R1 EDU fixed camera chain/helper; GO2 / A2 fixed RGB, no depth |
| Browser client | Computer/tablet with network reachability to the robot |

When SSH login displays a ROS environment selection prompt, press Enter and select **none**. Do not repurpose the selected product's DDS interface or source ROS/RMW/CycloneDDS into the Web process.

The installer chooses one of two service scopes:

- **Interactive sudo available:** install the selected product's system service and controlled camera helper. G1 can install/reuse SDK2; R1/GO2/A2 validate and reuse the selected SDK by default; all products support custom prefixes and explicit source installation without overwriting an existing SDK.
- **Interactive sudo unavailable:** user services are allowed only when system packages are complete, `systemctl --user` works, and `Linger=yes`. G1 may use a user SDK prefix; all products can reuse custom SDK prefixes or explicitly install into writable prefixes.

First-time TTS setup needs Python venv/pip bootstrap support. If an online user install lacks `ensurepip` but system pip is available, it downloads wheels and installs them inside the project venv. Offline `from-pc` supplies the wheels. If neither is available, follow the error message to install `python3-venv`.

External resources differ by method:

- **G1:** keeps the existing D435i/librealsense, Kokoro, and navigation defaults.
- **R1:** defaults to Unitree native TTS, does not install Kokoro, does not declare Mid-360, and does not enable real navigation.
- **GO2:** reuses existing `/usr/local` SDK, installs Kokoro FP32 and its own TTS unit, and skips RealSense/helpers, optional LiDAR and real navigation. Complete the [GO2 prerequisites](docs/go2-guide.en.md#3-deployment), especially clock and actual DDS interface checks, before either method.
- **A2:** targets the legged A2 user development unit (Ubuntu 22.04 x86_64 / Python 3.10). Deploy with `--product a2`, reusing the existing `/usr/local` SDK; native Unitree TTS is the default, with Kokoro FP32 installed as an option. Current service templates enable JT128/navigation and require the matching attachment and external `unitree_slam` service.

<a id="pc-install"></a>

### 💻 Run on an Ubuntu PC (optional)

For a first PC install, use a terminal without ROS/RMW/CycloneDDS. Run as a normal user; sudo is only needed for missing system dependencies:

```bash
sudo apt-get update
sudo apt-get install -y git
git clone https://github.com/ershui2500/UniRoboGui.git
cd UniRoboGui
bash scripts/deploy.sh install --target pc --lang en
bash scripts/deploy.sh check --target pc --lang en
bash scripts/deploy.sh start --target pc --lang en
```

Open `http://127.0.0.1:8080`, select the product and wired interface, then connect manually. In another terminal, optionally run `bash scripts/deploy.sh shortcut --target pc --lang en` to create application-menu and desktop entries. Neither installation nor startup connects automatically. See the [PC guide](docs/pc-guide.en.md) for networking, upgrades, limitations and troubleshooting. Direct `pc.sh install|check|start` calls remain supported.

<a id="custom-project-and-dependency-paths"></a>

### 📂 Custom project and dependency paths

`/home/unitree/UniRoboGui` is a recommended default, not a requirement. Any regular account with access to the selected directories can deploy. System services require sudo; user services still require complete system packages and `Linger=yes`.

**Deploy on the robot** from any checkout location. The script detects its project root independently of the current working directory:

```bash
PROJECT_DIR="$HOME/robot apps/UniRoboGui"
git clone https://github.com/ershui2500/UniRoboGui.git "$PROJECT_DIR"
bash "$PROJECT_DIR/scripts/deploy.sh" install --product a2 --lang en
```

**Deploy from a PC** using an absolute robot destination and the actual SSH account or alias:

```bash
bash scripts/deploy.sh from-pc --product a2 --host developer@robot \
  --install-dir "/home/developer/robot apps/UniRoboGui" \
  --sdk-prefix /opt/customer-sdk --lang en
```

Without `--install-dir`, the destination remains `/home/unitree/UniRoboGui`. Replace the example product, account, host and paths with your own values.

Make sure the deployment account can write to the destination; an administrator must create and grant access to locations such as `/opt` first. A custom directory does not create a separate instance: the same product keeps its Web/TTS service names and ports, and installation replaces the old service only after confirming stopped motion and zero speeds. If a systemd drop-in overrides `ExecStart`, back it up and update its project paths before moving; otherwise it may still launch the old checkout. Do not remove unrelated custom settings.

| Option | Meaning |
| --- | --- |
| `--install-dir DIR` | `from-pc` only: robot project directory; local deployment uses the script's checkout |
| `--sdk-prefix DIR` | Installed SDK2 prefix or a new installation prefix, not the SDK source tree |
| `--sdk2-source DIR` | SDK2 sources on the robot; defaults to the login account's `$HOME/unitree_sdk2`; `from-pc` transfers its PC cache here when SDK installation is requested |
| `--install-sdk2` | Allow source installation for all products when missing; reuse complete SDKs and refuse to overwrite incomplete installations |
| `--realsense-source DIR` | G1 librealsense sources on the robot; `from-pc` transfers prepared sources here |
| `--realsense-prefix DIR` | librealsense installation/search prefix; default `/usr/local` |

Without an explicit SDK prefix, deployment checks product defaults, the current account's user prefix, common locations and `CMAKE_PREFIX_PATH`. Interactive installation asks for a prefix when no SDK is found. Installing a missing R1/GO2/A2 SDK requires confirmation, or `--install-sdk2` for unattended use. G1 keeps its existing install-if-missing behavior.

For example, install SDK2 into a separate prefix on the robot:

```bash
bash scripts/deploy.sh install --product a2 --lang en \
  --install-sdk2 --sdk-prefix "$HOME/.local/unitree_sdk2" \
  --sdk2-source "$HOME/sources/unitree_sdk2"
```

Use absolute paths and quote spaces. Root directories, control characters, colons and semicolons are rejected. Path options on `from-pc` always refer to the robot; PC download caches are managed automatically. Pass the same dependency options again on subsequent deployments; script self-updates preserve them. Use `deploy.sh check --product a2 --sdk-prefix /path/to/sdk --lang en` for a read-only preflight.

The installer renders systemd units with the actual account, project root and library paths. Do not copy default `deploy/` templates directly. `KOKORO_VENV` and `KOKORO_MODEL_ROOT` remain supported and otherwise follow the project directory. Redeploy after moving an installation; existing build directories and virtual environments are not portable artifacts. The external SLAM service's `/home/unitree/testN.pcd` convention is independent of the project location.

<a id="online-install"></a>

### 🌐 3.2 Method A: the robot can access GitHub

Clone the project on the robot, then choose the command for the actual model:

```bash
git clone https://github.com/ershui2500/UniRoboGui.git /home/unitree/UniRoboGui
cd /home/unitree/UniRoboGui
```

Then run **only the command for your robot**:

| Product | Command |
| --- | --- |
| G1 | `bash scripts/deploy.sh install --product g1 --lang en` |
| R1 | `bash scripts/deploy.sh install --product r1 --lang en` |
| GO2 | `bash scripts/deploy.sh install --product go2 --lang en` |
| A2 | `bash scripts/deploy.sh install --product a2 --lang en` |

If the repository already exists, enter it and run the command for the actual product:

```bash
cd /home/unitree/UniRoboGui
```

Then run **only the command for your robot**:

| Product | Command |
| --- | --- |
| G1 | `bash scripts/deploy.sh install --product g1 --lang en` |
| R1 | `bash scripts/deploy.sh install --product r1 --lang en` |
| GO2 | `bash scripts/deploy.sh install --product go2 --lang en` |
| A2 | `bash scripts/deploy.sh install --product a2 --lang en` |

The script validates the selected product's Ubuntu version, CPU architecture and regular deployment account, DDS interface, and clean ROS/RMW state; protects dirty source trees; handles SDK/camera/TTS dependencies according to the product profile; then performs a Release build, full CTest, `ldd`, exact service installation, and read-only runtime acceptance. G1 keeps the existing SDK2/librealsense/Kokoro flow; R1 validates the selected SDK prefix by default and skips automatic librealsense/Kokoro installation.

If the first step shows that GitHub is unreachable, the script stops and tells you to use Method B.

<a id="from-pc"></a>

### 📦 3.3 Method B: the robot cannot access GitHub, but another computer can

Complete PC tools and clone first. For GO2, run the [clock procedure](docs/go2-guide.en.md#31-prerequisites-and-clock) on the PC immediately before `from-pc` (within five minutes); if it expires, correct the clock again before retrying.

On an Ubuntu/Linux computer that can access GitHub **and** connect to the robot over SSH, clone the project and run the command for the actual product:

```bash
git clone https://github.com/ershui2500/UniRoboGui.git
cd UniRoboGui
```

Then run **only the command for your robot**:

| Product | Command |
| --- | --- |
| G1 | `bash scripts/deploy.sh from-pc --product g1 --lang en` |
| R1 | `bash scripts/deploy.sh from-pc --product r1 --lang en` |
| GO2 | `bash scripts/deploy.sh from-pc --product go2 --lang en` |
| A2 | `bash scripts/deploy.sh from-pc --product a2 --lang en` |

Default SSH targets are listed below. Use `--host` when the actual address differs:

| Product | Default SSH target |
| --- | --- |
| G1 | `unitree@192.168.123.164` |
| R1 | `unitree@192.168.123.164` |
| GO2 | `unitree@192.168.123.18` (expansion computer) |
| A2 | `unitree@192.168.123.162` (user development unit) |

If the robot uses a different address, override it with `--host` while keeping the correct product value:

```bash
# G1 example
bash scripts/deploy.sh from-pc --product g1 --host unitree@<G1_IP> --lang en

# R1 example
bash scripts/deploy.sh from-pc --product r1 --host unitree@<R1_IP> --lang en

# GO2: override only if the actual address differs
bash scripts/deploy.sh from-pc --product go2 --host unitree@<GO2_IP> --lang en
bash scripts/deploy.sh from-pc --product a2 --host unitree@<A2_IP> --lang en
```

The online-computer flow checks GitHub/SSH and robot-side dirty state, prepares only the selected product's resources, and transfers them with rsync. G1 prepares SDK2, librealsense, Kokoro, and the AArch64/Python 3.8 wheelhouse. R1 neither downloads nor overwrites the existing `/usr/local` SDK and does not prepare Kokoro. GO2 also preserves the existing SDK and prepares the FP32 model and wheelhouse. Project transfer includes only Git-tracked delivery files, excluding `.git/`, AGENTS/reference material, and local robot workspaces while preserving customer runtime configuration and build output. A2 prepares the FP32 model and x86_64 / Python 3.10 wheelhouse.

If Ubuntu packages are missing, provide the required Ubuntu 20.04 arm64 (G1/R1/GO2) or Ubuntu 22.04 amd64 (A2) packages. Do not disconnect or repurpose the selected product's DDS interface.

Run Method B from an interactive terminal. The first SSH connection may ask you to verify the host fingerprint, and SSH/sudo may ask for a password. Passwords are entered only in the terminal prompts; deployment scripts do not store SSH, sudo, Wi-Fi, or API passwords.

If interactive sudo is unavailable on the robot but system packages are already complete and persistent user systemd is available with `Linger=yes`, the installer can switch to user-local deployment automatically.

### ✅ 3.4 After deployment

In the robot terminal, list available network addresses:

```bash
ip -br -4 addr
```

Open:

```text
http://<ROBOT_IP>:8080
```

Run these commands in the robot terminal; `127.0.0.1` refers to the robot. Read-only acceptance checks. System installations use `systemctl`; user-local installations use `systemctl --user`:

```bash
# Replace <service> with g1-web-control.service, r1-web-control.service or go2-web-control.service
systemctl is-active <service> 2>/dev/null || systemctl --user is-active <service>
curl --noproxy '*' -fsS http://127.0.0.1:8080/api/health
curl --noproxy '*' -fsS http://127.0.0.1:8080/api/robot/manifest
curl --noproxy '*' -fsS http://127.0.0.1:8080/api/control/status
```

If local Kokoro TTS is enabled:

```bash
systemctl is-active g1-local-tts.service 2>/dev/null || \
  systemctl --user is-active g1-local-tts.service
curl --noproxy '*' -fsS http://127.0.0.1:8765/health
```

See [docs/deployment-dependencies.en.md](docs/deployment-dependencies.en.md) for the detailed dependency and offline-transfer procedure.

### 🔄 3.5 Upgrade

Use the same deployment flow for upgrades:

- Robot can access GitHub: `bash scripts/deploy.sh install --product <PRODUCT> --lang en`.
- Robot cannot access GitHub: run `bash scripts/deploy.sh from-pc --product <PRODUCT> --lang en` on the online computer; optionally override `--host` only when the actual address differs; an existing SSH alias can also be used.

Replace `<PRODUCT>` with `g1`, `r1`, `go2`, or `a2`, for example:

```bash
# G1 upgrade
bash scripts/deploy.sh install --product g1 --lang en

# R1 upgrade
bash scripts/deploy.sh install --product r1 --lang en

# GO2 upgrade
bash scripts/deploy.sh install --product go2 --lang en
bash scripts/deploy.sh install --product a2 --lang en
```

Method A uses a safe `git pull --ff-only`. Method B updates the online checkout and synchronizes it to the robot. Both refresh upstream dependencies as needed, rebuild the project, and preserve customer runtime configuration.

If uncommitted project source changes are detected, the scripts stop instead of overwriting them.

When replacing an already running Web service, the installer requires a matching Manifest product identity, robot motion confirmed as `stopped`, and all three commanded velocities at zero. If the other product's service is active, deployment stops rather than switching products automatically. Rerunning the deployment scripts is supported; existing product dependencies and build output are reused according to policy.

---

## 🧭 4. Access and operation

Robot IPs, units and robot-local devices in this section apply to robot deployment. PC users open `http://127.0.0.1:8080`; see the [PC guide](docs/pc-guide.en.md) for networking and shutdown.

### 🔗 4.1 Web entry point

Open:

```text
http://<ROBOT_IP>:8080
```

The left navigation contains:

- **Workstation**
- **Robot Status**
- **Robot Debug**
- **Diagnostics**

The top-right area provides Chinese / English switching plus connection, battery, FSM, and control-lock summaries.

### 🌐 4.2 Network layout

Production communication uses Unitree SDK2 DDS:

```text
G1: eth0  -> Unitree SDK2 DDS
R1: eth10 -> Unitree SDK2 DDS
GO2: verified wired interface (default eth0) -> Unitree SDK2 DDS
wlan0     -> Web access / Internet when configured
```

Do not disconnect or repurpose the selected product's DDS interface to obtain Internet access. The Web, SLAM, and camera processes do not require sourcing ROS Foxy, ROS Noetic, ROS 2, or another RMW/CycloneDDS environment.

<a id="motion-safety"></a>

### 🛡️ 4.3 Motion and debugging safety

Robot control, navigation, upper-body actions, and joint debugging can create real physical motion.

Before using them:

- securely support the robot or place it in a stable state appropriate for the action;
- clear nearby people and obstacles;
- verify the Web connection and continuously updating robot telemetry;
- verify that the current FSM/control mode satisfies the UI requirements;
- prefer Mock or read-only validation first when the expected physical result is uncertain.

The Web interface does not provide built-in user authentication and should not be exposed to an untrusted network or the public Internet.

---

<a id="compatibility"></a>

## 📋 5. Compatibility

The following product defaults apply to **robot deployment**; PC requirements and feature differences are documented in the [PC guide](docs/pc-guide.en.md).

These are repository deployment defaults; verify interfaces, attachments and availability on the actual robot.

| Item | G1 | R1 | GO2 | A2 |
| --- | --- | --- | --- | --- |
| Semantic joints | 29 | 26 | 12 | 12 |
| DDS interface | `eth0` | `eth10` | `eth0` (verify on site) | `eth0` (verify on site) |
| SDK prefix | `/opt/unitree_robotics` or user prefix | default `/usr/local`; customizable, explicit source install supported | default `/usr/local`; customizable, no SDK overwrite | default `/usr/local`; customizable, no SDK overwrite |
| Web service | `g1-web-control.service` | `r1-web-control.service` | `go2-web-control.service` | `a2-web-control.service` |
| Camera | D435i/librealsense + G1 helper | fixed R1 EDU RGB/Depth + R1 helper | Fixed native RGB; depth unsupported; no privileged helper | Fixed native RGB; no depth or privileged helper |
| Default TTS | Kokoro + Unitree fallback | Unitree native TTS | Kokoro FP32; no native fallback | Unitree native + optional Kokoro FP32 |
| LiDAR/navigation default | existing G1 Mid-360/navigation configuration | no Mid-360 declaration and no real navigation | No optional LiDAR declaration or real navigation by default | JT128/navigation enabled; requires attachment and external service |
| Binary | `build/g1_web_server --robot g1` | `build/g1_web_server --robot r1` | `build/g1_web_server --robot go2` | `build/g1_web_server --robot a2` |

G1/R1/GO2 use Ubuntu 20.04 AArch64; A2 uses Ubuntu 22.04 x86_64. All four support regular deployment accounts and custom project directories; examples default to `unitree` and `/home/unitree/UniRoboGui`. Use a modern Chromium-class browser. Runtime Manifest/Capability state and field hardware remain the source of truth for actual availability.

Robot firmware, SDK2, LiDAR services, device nodes, and network addresses can differ by robot batch and field configuration. Verify against the actual robot.

### 🗂️ 5.1 Project structure

```text
UniRoboGui/
├── README.md                   # Chinese documentation
├── README.en.md                # English documentation
├── LICENSE
├── VERSION
├── CMakeLists.txt
├── include/                    # C++ headers
├── src/                        # C++ backend
├── web/                        # Web frontend and local static assets
├── tests/                      # CTest / HTTP regressions
├── scripts/                    # deployment, TTS, camera helper, release scripts
├── deploy/                     # systemd services
├── config/                     # robot-local runtime configuration created during install/use
└── docs/                       # deployment notes and screenshots
```

The recommended deployment entry point is `scripts/deploy.sh`. Legacy `deploy_g1_*` / `install_g1*` wrappers remain only for one compatibility cycle.

---

<a id="6-troubleshooting"></a>

## 💡 6. Troubleshooting

### 🌐 6.1 The robot cannot access GitHub

Do not keep retrying GitHub operations on the robot. On an Ubuntu/Linux computer that can reach GitHub:

```bash
bash scripts/deploy.sh from-pc --product g1 --lang en
bash scripts/deploy.sh from-pc --product r1 --lang en
bash scripts/deploy.sh from-pc --product go2 --lang en
bash scripts/deploy.sh from-pc --product a2 --lang en
```

The script prepares dependencies and transfers them with SSH/rsync.

### 📦 6.2 Method B still reports APT / Ubuntu mirror failures

Method B transfers GitHub, GitHub Release, and PyPI resources, but it does not package the complete Ubuntu repository.

Run the read-only preflight:

```bash
cd /home/unitree/UniRoboGui
bash scripts/deploy.sh check --product g1 --lang en
# or:
bash scripts/deploy.sh check --product r1 --lang en
```

If it reports missing Ubuntu packages, temporarily give `wlan0` access to an Ubuntu 20.04 mirror or install `.deb` dependencies matching the target product OS and architecture. Do not disconnect or modify the selected product's DDS interface, and do not mix architectures or Ubuntu releases.

### 🎙️ 6.3 G1: GitHub works but Kokoro / PyPI fails

GitHub connectivity does not guarantee PyPI connectivity. First-time Kokoro setup needs Python wheels. If robot-side PyPI access is unreliable, use Method B so the online computer prepares the AArch64 / Python 3.8 wheelhouse.

### 📶 6.4 `wlan0` is `wifi:unavailable` or sees no networks

Check:

```bash
nmcli device status
nmcli radio wifi
rfkill list wifi
```

If `rfkill` reports `Soft blocked: yes`:

```bash
nmcli radio wifi on
```

Then scan/connect again. Do not disable, reset, or disconnect the selected product's DDS interface.

If Internet access on the robot is not desired, leave Wi-Fi alone and deploy through Method B over the robot's reachable SSH network.

### 🔧 6.5 `undefined symbol: ddsi_sertype_v0`

This usually indicates that a ROS/CycloneDDS environment was mixed with Unitree SDK2 libraries.

Open a new SSH session and select **none** at the ROS environment prompt, then restart or redeploy the service.

### 🔌 6.6 Port 8080 / Web UI is unavailable

On the robot:

```bash
systemctl --no-pager --full status g1-web-control.service
systemctl --no-pager --full status r1-web-control.service
systemctl --no-pager --full status go2-web-control.service
systemctl --no-pager --full status a2-web-control.service
curl --noproxy '*' -v http://127.0.0.1:8080/api/health
ss -ltnp 'sport = :8080'
```

If the local health check succeeds, investigate the network path between the browser computer and robot.

### 📷 6.7 G1: D435i has no image

Check:

- USB enumeration for the D435i;
- whether librealsense2 is installed correctly;
- whether another robot service owns the camera;
- whether a fixed `/dev/videoN` value was entered accidentally.

"Start RGB + Depth" first tries concurrent librealsense2 access alongside the robot's existing camera service. On G1 firmware/images that allow concurrent access, `master_service` does not need to be stopped and the root helper is not required.

Only when concurrent access is rejected does the Web backend fall back to "pause camera owner service + automatic V4L2 detection".

If that fallback reports `first_person_status_failed`, rerun the official deployment flow so these files are installed and verified:

```text
/usr/local/sbin/g1-web-first-person-service
/etc/sudoers.d/g1-web-camera
```

Because video device numbers can change across USB enumeration, leave the manual device field blank unless you have a specific reason to pin it.

### 📡 6.8 Robot data is offline in the page

Check the selected product's DDS interface (G1 `eth0` / R1 `eth10` / GO2 verified wired interface, default `eth0`), the matching Web service, ROS/RMW/CycloneDDS environment contamination, and whether the Manifest-required data sources are actually publishing.

### 💬 6.9 Customer LLM does not work

Verify the API Base URL, model identifier, and authentication against the customer's actual service. UniRoboGui supports an OpenAI-compatible Chat Completions interface; model names differ between providers.

### 🐕 6.10 GO2: TTS, SDK or deployment failures

Follow the [GO2 guide](docs/go2-guide.en.md): verify clock correction, actual DDS interface, compatible `/usr/local` SDK and FP32 `model.onnx`. Inspect `go2-web-control.service` and `go2-local-tts.service` in the actual system/user scope. API success still needs on-site listening acceptance. Unsupported depth/ASR/native TTS/built-in LLM cannot be fixed by reinstalling.


---

## 📚 7. Documentation and official references

### 📖 7.1 Project documentation

- [Ubuntu PC installation and feature comparison](docs/pc-guide.en.md)
- [Dependency installation and offline deployment](docs/deployment-dependencies.en.md)
- [GO2 setup, maintenance and troubleshooting](docs/go2-guide.en.md)
- [A2 features and operation (Chinese)](docs/a2-guide.md)
- [Third-party static asset notices](web/assets/THIRD_PARTY_NOTICES.md)

### 🔗 7.2 Unitree references

- [G1: Get SDK](https://support.unitree.com/home/en/G1_developer/get_sdk)
- [G1 SLAM navigation service interface](https://support.unitree.com/home/en/G1_developer/slam_navigation_services_interface)
- [G1 LiDAR service interface](https://support.unitree.com/home/en/G1_developer/lidar_services_interface)
- [G1 depth camera instruction](https://support.unitree.com/home/en/G1_developer/depth_camera_instruction)
- [Unitree SDK2](https://github.com/unitreerobotics/unitree_sdk2)

---

## 🤝 8. Issues and contributions

Before opening an issue, check [Troubleshooting](#6-troubleshooting) and the [deployment guide](docs/deployment-dependencies.en.md) for your model and network setup.

If the issue is project-specific, open a GitHub Issue and include, where possible:

- UniRoboGui version;
- robot product/variant, firmware/SDK, deployment method and service scope; include `mode_machine` for G1 if known;
- the page and operation where the issue occurs;
- browser/HTTP errors;
- relevant `systemctl status` / `journalctl` output;
- whether it reproduces reliably and whether the robot was moving or under debug control beforehand.

Remove API keys, Wi-Fi passwords, SSH credentials, cookies, tokens, and other secrets before attaching logs or screenshots.

Contributions and secondary development are welcome. User-visible Web features must keep Chinese and English in sync. Robot-motion, navigation, mode switching, upper-body control, and teaching changes should be validated in Mock/read-only paths first, followed by explicitly safety-approved robot tests.

---

## 🙏 9. Acknowledgements and attribution

UniRoboGui builds on infrastructure from the robotics and open-source communities.

### 🤖 9.1 Robot and device stack

- [Unitree SDK2](https://github.com/unitreerobotics/unitree_sdk2) — DDS communication, robot state, and service APIs.
- [Unitree unitree_ros](https://github.com/unitreerobotics/unitree_ros) — source of the G1 URDF/STL assets distributed at pinned upstream revisions.
- [librealsense](https://github.com/realsenseai/librealsense) — Intel RealSense D435i device support.

### 🧊 9.2 3D and robot visualization

- [Three.js](https://github.com/mrdoob/three.js) — browser-side G1 model, point-cloud, and map rendering.
- [urdf-loaders](https://github.com/gkjohnson/urdf-loaders) — browser-side URDF parsing/model loading.
- [RViz](https://github.com/ros2/rviz) and [Foxglove Studio](https://github.com/foxglove/studio) — design references for robot-state visualization, point clouds, map interaction, and diagnostic organization. UniRoboGui does not require RViz or Foxglove at runtime.

### 🎙️ 9.3 Voice

- [sherpa-onnx](https://github.com/k2-fsa/sherpa-onnx) — ONNX runtime and model distribution used for local Kokoro TTS.

Thanks also to the maintainers of Boost, JsonCpp, OpenCV, libcurl, ZeroMQ, and other foundational open-source components.

---

## 📜 10. License

### 💻 10.1 UniRoboGui-owned code

UniRoboGui-owned code is released under the [MIT License](LICENSE).

The MIT License permits use, copying, modification, merging, publication, distribution, sublicensing, and sale, subject to preservation of the copyright and license notice. The software is provided "as is" without warranty. The repository [LICENSE](LICENSE) file is authoritative.

### 🗃️ 10.2 Third-party static assets distributed in this repository

Some frontend/model assets are redistributed under their upstream licenses:

| Asset | Source | License |
| --- | --- | --- |
| G1 URDF / STL | Unitree `unitree_ros` | BSD-3-Clause |
| Three.js 0.164.1 | Three.js | MIT |
| urdf-loader 0.13.1 | urdf-loaders | Apache-2.0 |

See [web/assets/THIRD_PARTY_NOTICES.md](web/assets/THIRD_PARTY_NOTICES.md) for pinned versions, upstream revisions, and local license files.

### 📦 10.3 External dependencies obtained during deployment

Unitree SDK2, librealsense2, sherpa-onnx, Kokoro model assets, and system libraries are obtained from their respective upstream sources during deployment. Their licenses, model terms, and redistribution requirements are controlled by those upstream projects.

If you redistribute binaries, models, third-party assets, or a commercial distribution, review every applicable upstream LICENSE / NOTICE / model license. UniRoboGui's MIT License does not relicense third-party components.

### 🏷️ 10.4 Trademarks and project relationship

Unitree, Intel RealSense, Three.js, Foxglove, ROS / RViz, and other third-party names and trademarks belong to their respective owners.

UniRoboGui is an independent third-party project. It is not an official Unitree product and does not imply endorsement by Unitree or any other upstream project.
