# Full OmniVLA inference on a Jetson AGX Orin developer kit

This guide is for the 64 GB NVIDIA developer kit and an Ubuntu setup computer.
The kit inspected for this project runs Jetson Linux R36.4.4 (JetPack 6.2.1),
Ubuntu 22.04.5, and CUDA 12.6, with its root filesystem on a 1 TB NVMe drive.
It covers a first boot and a standalone prediction from a saved image. Isaac Sim,
ROS, and Husky actuation are outside this workflow. Commands marked **Jetson**
run on the developer kit, either at its keyboard or over SSH.

## 1. Connect and boot the kit

The Jetson is a small Ubuntu computer. It needs its own power supply and either
a monitor with keyboard and mouse or a serial connection to your Ubuntu PC.

For the simplest first boot, connect a **DisplayPort** monitor, USB keyboard and
mouse, and Ethernet. The kit has DisplayPort output; an HDMI-only monitor needs
an *active* DisplayPort-to-HDMI adapter. Finally connect the supplied power
supply to the USB-C **power** port above the DC jack. NVIDIA says the developer
kit's eMMC is preflashed, so first try booting it before preparing a flashing
USB stick. If the Ubuntu first-use wizard appears, complete it to create your
account. If a login screen for an existing account appears, the kit has likely
been set up already; use an authorized account and inspect it before changing
the OS or storage.

For a headless first boot, connect the supplied USB-A-to-USB-C cable from the
Ubuntu PC to the kit's USB-C port **next to the 40-pin connector**. Leave
DisplayPort disconnected. Connect power separately to the USB-C power port.
On the Ubuntu PC, find the new serial device (often `/dev/ttyACM0`) and open it
at 115200 baud:

```bash
sudo apt-get install screen
sudo dmesg | tail -30
sudo screen /dev/ttyACM0 115200
```

If the text-based Ubuntu setup appears, complete it. If an existing login
prompt appears, use an authorized account. Exit `screen` with Ctrl-A, then K,
then Y.
The connector positions and headless procedure are in [NVIDIA's AGX Orin quick
start](https://docs.nvidia.com/jetson/agx-orin-devkit/user-guide/latest/quick_start.html).

## 2. Inspect the existing system before changing it

**Jetson:** Once logged in, open a terminal and run these read-only commands:

```bash
whoami
cat /etc/nv_tegra_release
cat /etc/os-release
uname -m
free -h
df -hT
lsblk -o NAME,SIZE,FSTYPE,MOUNTPOINTS
hostname -I
command -v docker || true
dpkg-query -W nvidia-jetpack 2>/dev/null || true
```

If Docker exists, also inspect its containers without starting or removing any:

```bash
docker ps -a --format 'table {{.Names}}\t{{.Image}}\t{{.Status}}'
```

If Docker access is denied, skip that command for now. Keep the output of the
other checks. `aarch64` is the expected CPU architecture. The L4T release
determines which JetPack update path and PyTorch environment can be used. Do
not run the repository's RTX 5090 Docker image on this device. The storage and
container lists may reveal prior work that should be preserved. Do not flash,
format, upgrade, or install packages until this inventory is understood.

The inspected kit already has Docker, the NVIDIA container runtime, and CUDA
12.6. The `nvidia-jetpack` metapackage is absent, but CUDA tools are present and
the PyTorch GPU check below succeeded. Its NVMe root filesystem is distinct
from the mounted eMMC partition; existing FoundationPose and Isaac ROS Docker
images should be kept intact. No OS flash or JetPack upgrade is needed for the
first full-model inference attempt.

The wired network on this kit uses DHCP. Its older `eno1` connection profile
had a static address on a different subnet, so a separate DHCP profile was
created. If the Orin is moved to another network, inspect `nmcli device status`
and `ip route` before changing either profile. The board's RTC was unset and
public NTP servers did not answer on the wired network; an incorrect system
clock causes HTTPS certificate errors. Check `timedatectl status` before
downloading images or weights.

After the inventory, if networking works, you can enable SSH on the Jetson and
use it from your PC:

```bash
sudo systemctl enable --now ssh
hostname -I
```

On the **Ubuntu PC**, connect with `ssh YOUR_JETSON_USER@JETSON_IP`. `scp` or
`rsync` can then transfer files. Shut the Jetson down with `sudo poweroff`
before disconnecting power.

## 3. Verify GPU access before installing OmniVLA

NVIDIA's [PyTorch for Jetson compatibility table](https://docs.nvidia.com/deeplearning/frameworks/install-pytorch-jetson-platform-release-notes/pytorch-jetson-rel.html)
lists release 25.06 for JetPack 6.2. Use the **`-igpu` variant** for Orin, as
[NVIDIA specifies for integrated GPUs](https://forums.developer.nvidia.com/t/igx-min-setup-to-work-with-nvidia-ngc-and-nvidia-libraries/338059/5).
The plain `25.06-py3` image detected the Orin but reported no `sm_87` build
target and failed even a one-element BF16 conversion with `no kernel image is
available for execution on the device`. CUDA detection alone was insufficient.
Check the iGPU image with a real GPU operation:

```bash
ngc_test_config=$(mktemp -d)
docker --config "$ngc_test_config" run --rm --runtime nvidia \
  nvcr.io/nvidia/pytorch:25.06-py3-igpu \
  python3 -c 'import torch; print(torch.__version__); print(torch.cuda.get_arch_list()); x = torch.tensor([1.0], device="cuda"); print(x.to(torch.bfloat16))'
rmdir "$ngc_test_config"
```

This kit had an invalid saved `nvcr.io` Docker credential. The temporary
Docker configuration avoids changing that credential. The iGPU image must
include `sm_87` in the architecture list and complete the BF16 conversion
before building OmniVLA. Do not install the ordinary desktop CUDA
PyTorch wheel from the existing `omnivla/Dockerfile`. `tegrastats` on the
Jetson can show system memory and GPU activity while inference runs.

## 4. Prepare the full-model inference inputs

Clone the feature branch on the Jetson for a fresh installation. If the branch
has already been cloned, use the matching code version on laptop and Jetson.
The USB network address `192.168.55.1` can be used for SSH and `rsync` without
relying on the router. For an existing checkout, copy just the inference tree
from the Ubuntu PC's repository root:

```bash
ssh orin@192.168.55.1 'mkdir -p ~/OmniVLA-inference/omnivla'
rsync -av --exclude='/models/' --exclude='/output/' \
  omnivla/ \
  orin@192.168.55.1:~/OmniVLA-inference/omnivla/
```

Then run `cd ~/OmniVLA-inference` on the **Jetson**. Keep the checkpoint
under the ignored `omnivla/models/` directory. Build the inference image below
first; it contains the Hugging Face downloader, so the host Python environment
does not need new packages.

The standalone entry point is `src/inference/infer_once.py`. It uses the same
`OmniVLAPredictor` as the simulator but does not start the server, dashboard,
ROS bridge, or Isaac. It needs:

- this repository's `omnivla/src` directory;
- the **full** `NHirose/omnivla-original` checkpoint, including `config.json`,
  model weights, and the step-120000 action-head and pose-projector files;
- a current RGB image, plus an instruction, goal image, or relative pose;
- a working CUDA PyTorch environment and the inference imports used by the
  repository's `run_omnivla.py`.

The root [README](../README.md) estimates roughly 15 GB of disk per full
checkpoint. Check `df -h` before downloading. The current source environment pins desktop Torch
and installs training dependencies; it should not be installed unchanged on
Jetson. The exact Jetson dependency image must be selected against the L4T
release reported in step 2 and validated on the kit.

For the inspected **JetPack 6.2.1 / L4T R36.4.4** kit, the inference-only image
is provided in `Dockerfile.jetson`. It uses NVIDIA's iGPU PyTorch base image,
checks the compiled `sm_87` flags without GPU access, and imports the predictor
during the build. The iGPU PyTorch build does not expose the distributed module
used by FSDP.
The model source imports FSDP wrapping policies only when training requests
them, so standalone inference can import the model without distributed support.

From the repository root on the **Jetson**:

```bash
ngc_build_config=$(mktemp -d)
docker --config "$ngc_build_config" build \
  -f omnivla/Dockerfile.jetson -t omnivla:jetson-jp6 omnivla
rm -r "$ngc_build_config"
```

The temporary Docker configuration avoids the kit's stale `nvcr.io` credential
while resolving the base image. If the build fails, keep its error output; a
successful source import check does not yet prove checkpoint loading.

Check a CUDA operation in the derived image before loading the full model:

```bash
docker run --rm --runtime nvidia omnivla:jetson-jp6 \
  python3 -c 'import torch; print(torch.cuda.get_arch_list()); x = torch.tensor([1.0], device="cuda"); print(x.to(torch.bfloat16))'
```

Download the pinned full checkpoint using the built image, with the output
owned by the current Jetson user:

```bash
mkdir -p omnivla/models
docker run --rm -i \
  --user "$(id -u):$(id -g)" \
  -e HOME=/tmp -e HF_HOME=/tmp/huggingface \
  -v "$PWD/omnivla/models:/models" \
  omnivla:jetson-jp6 python3 - <<'PY'
from huggingface_hub import snapshot_download
snapshot_download(
    'NHirose/omnivla-original',
    revision='e36a84d4923c041149d441f93f3bdb7092bb5f07',
    local_dir='/models/omnivla-original',
    ignore_patterns=['lora_adapter/*', 'dist_head*'],
)
PY
```

Then run the first prediction:

```bash
mkdir -p omnivla/output
docker run --rm --runtime nvidia \
  --user "$(id -u):$(id -g)" \
  -e HOME=/tmp -e HF_HOME=/tmp/huggingface \
  -v "$PWD/omnivla/models:/models:ro" \
  -v "$PWD/omnivla/output:/output" \
  omnivla:jetson-jp6 \
  python3 inference/infer_once.py \
    --model-path /models/omnivla-original \
    --current-image inference/current_img.jpg \
    --mode language \
    --language 'move toward blue trash bin' \
    --runs 2 \
    --output /output/full_omnivla_smoke.json
```

The previous plain 25.06 base image failed the GPU operation test despite
successful CUDA detection. The iGPU image and rebuilt derived image pass the
BF16 operation test on the Orin. Full checkpoint language inference also
succeeded: model loading took 18.17 seconds, one prediction took 1.61 seconds,
and peak CUDA allocation was 14.94 GiB. One prediction does not establish
steady inference speed. For another L4T release, select a matching NVIDIA
PyTorch environment rather than using this Dockerfile unchanged.

Once the checkpoint and environment are ready, run this **inside the inference
environment**, from `omnivla/src`:

```bash
python3 inference/infer_once.py \
  --model-path /models/omnivla-original \
  --resume-step 120000 \
  --current-image inference/current_img.jpg \
  --mode language \
  --language 'move toward blue trash bin' \
  --runs 2 \
  --output /output/full_omnivla_smoke.json
```

Replace `/models/...` and `/output/...` with paths that exist in the chosen
environment. The included `current_img.jpg` is a sample observation. `--runs 2`
reports first and repeated prediction times; the JSON includes the eight
predicted waypoints in metres and PyTorch's peak CUDA allocation. That CUDA
figure does not measure the Jetson's total shared-system-memory use.

For a steady inference benchmark, run the same Docker command with `--runs 20`
and `--output /output/full_omnivla_benchmark.json`. The script loads the model
once and synchronizes CUDA around every prediction, so `prediction_seconds`
reports each complete prediction call. Treat the first call as warmup, then
summarize the remaining times:

```bash
python3 - <<'PY'
import json
from statistics import mean, median

with open('omnivla/output/full_omnivla_benchmark.json', encoding='utf-8') as f:
    result = json.load(f)
times = result['prediction_seconds']
warm = times[1:]
print(f"load: {result['load_seconds']:.3f} s")
print(f"first prediction: {times[0]:.3f} s")
print(f"warm predictions: {len(warm)}")
print(f"mean: {mean(warm):.3f} s, median: {median(warm):.3f} s")
print(f"range: {min(warm):.3f}-{max(warm):.3f} s")
print(f"throughput: {1 / mean(warm):.3f} predictions/s")
print(f"peak CUDA allocation: {result['cuda_peak_allocated_gib']:.2f} GiB")
PY
```

On this kit, 20 repetitions of the same sample image and language goal gave
11.332 seconds for model loading, 1.584 seconds for the first prediction, and
0.887 seconds mean and median over the 19 warm predictions. Warm predictions
ranged from 0.863 to 0.906 seconds, or 1.127 predictions per second on average.
These timings exclude Docker startup and use fixed inputs.

For a pose goal, use `--mode pose --forward-m 2 --left-m 0 --goal-yaw-deg 0`.
For an image goal, use `--mode image --goal-image inference/goal_img.jpg`.
Use `--mode language_pose` with both the instruction and pose arguments, or
`--mode pose_image` with both pose and image arguments. These are predictions
only; the script sends no motion commands.

## What has been validated

On the inspected Orin, the derived image passes
its build-time import checks and CUDA BF16 operation. Full checkpoint language
inference succeeds, including a 20-run latency benchmark. The other goal modes
remain to be measured on the device.

The separate [physical Husky integration](../real_robot/README.md) uses this
working image for a persistent model service, a Husky-local ROS adapter, and
a laptop operator interface. Observation and limited motion were exercised on
one Husky; the installation guide lists the checks required on another robot.
