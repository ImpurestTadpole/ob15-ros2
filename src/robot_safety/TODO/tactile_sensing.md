# Tactile Sensing Integration

Optional addition that lets policies see tactile feedback alongside visual and proprioceptive inputs. Supports AnySkin and eFlesh sensors via a shared LeRobot fork module.

> **Tactile is observation-only.** It does not appear in the 18D action space. If you want tactile-triggered automatic stopping (e.g., gripper opens too forcefully), that's a separate ROS2 safety reflex node, not a feature of the policy. See `robot_safety/` for where such reflexes would live.

> **Defer this until needed.** Build the rest of the system first. Only add tactile when a specific skill is failing for tactile-relevant reasons (object slipping in gripper, fragile object crushed, etc.).

> **Calibration**: tactile sensors need calibration before use. See `sensor_calibration.md` for the calibration discipline that applies to all sensors; tactile-specific procedures are in this document.

---

## What This Adds

Mirror the pattern of `src/lerobot/cameras/` — a sensor abstraction with one implementation per supported sensor type:

```
src/lerobot/tactiles/
├── __init__.py
├── configs.py
├── tactile_sensor.py         # Abstract base class
├── utils.py
├── anyskin/
│   ├── __init__.py
│   ├── configuration_anyskin.py
│   └── anyskin.py
└── eflesh/
    ├── __init__.py
    ├── configuration_eflesh.py
    └── eflesh.py
```

Total: ~400 lines of new code in the LeRobot fork. Plus changes to the XLerobot robot class to register tactile sensors as observation sources.

---

## File 1: Abstract Base Class

```python
# src/lerobot/tactiles/tactile_sensor.py
from abc import ABC, abstractmethod
from typing import Any
import numpy as np

class TactileSensor(ABC):
    """Abstract base for all tactile sensors.
    
    Mirrors the structure of lerobot.cameras.Camera.
    Tactile sensors produce observations only — they do not appear
    in the action space.
    """
    
    @property
    @abstractmethod
    def name(self) -> str:
        """Unique sensor identifier (e.g., 'left_fingertip')."""
        ...
    
    @abstractmethod
    def connect(self) -> None:
        """Open hardware connection. Must be called before read()."""
        ...
    
    @abstractmethod
    def disconnect(self) -> None:
        """Close hardware connection."""
        ...
    
    @abstractmethod
    def is_connected(self) -> bool:
        ...
    
    @abstractmethod
    def read(self) -> np.ndarray:
        """Return current tactile reading.
        
        Shape and units depend on sensor type. Typically:
        - AnySkin: (15,) — 5 taxels x 3 axes
        - eFlesh: (M, N, K) for sensor grid
        
        Must be safely callable at the observation rate (typically 30Hz).
        """
        ...
    
    @abstractmethod
    def get_shape(self) -> tuple:
        """Return the shape read() will produce."""
        ...
```

---

## File 2: AnySkin Driver

The official `anyskin` Python package provides `AnySkinProcess` (background process for non-blocking reads). Use that directly — don't reimplement the serial protocol.

```bash
# In the LeRobot conda env
pip install anyskin
```

**Hardware**: Adafruit QT Py microcontroller + 5x MLX90393 magnetometer board, connected via QWIIC cable. QT Py exposes USB-C serial to the Jetson. See `hardware_decisions.md` for the full hardware integration.

```python
# src/lerobot/tactiles/anyskin/anyskin.py
import time
import numpy as np
from anyskin import AnySkinProcess  # upstream library

from lerobot.tactiles.tactile_sensor import TactileSensor
from lerobot.tactiles.anyskin.configuration_anyskin import AnySkinConfig


class AnySkin(TactileSensor):
    """AnySkin tactile sensor driver, wrapping the upstream anyskin library.
    
    Hardware: PCB with embedded magnets + 5x MLX90393 magnetometer array.
    Microcontroller: Adafruit QT Py with pre-loaded Arduino firmware.
    Connection: USB-C from QT Py to host.
    Output: 15 values (5 taxels × 3 axes XYZ) after temperature filtering.
    """
    
    def __init__(self, config: AnySkinConfig):
        self.config = config
        self._connected = False
        self._proc: AnySkinProcess | None = None
        self._baseline = np.zeros(15, dtype=np.float32)
    
    @property
    def name(self) -> str:
        return self.config.name
    
    def connect(self) -> None:
        if self._connected:
            return
        self._proc = AnySkinProcess(
            num_mags=5,
            port=self.config.port,
            baudrate=115200,
            burst_mode=True,
            temp_filtered=True,   # drops temperature → 15 values out of 20
        )
        self._proc.start()
        self._proc.start_streaming()
        self._connected = True
        time.sleep(0.5)  # let streaming start
        
        # Capture baseline (no contact assumed)
        self._capture_baseline()
    
    def _capture_baseline(self, duration_s: float = 2.0):
        """Capture per-session baseline with no contact."""
        samples = []
        start = time.time()
        while time.time() - start < duration_s:
            sample = self._proc.last_reading  # [timestamp, mag0x, mag0y, mag0z, ...]
            if len(sample) >= 16:
                samples.append(sample[1:].astype('float32'))  # drop timestamp
            time.sleep(0.02)
        
        if samples:
            self._baseline = np.array(samples).mean(axis=0)
    
    def recalibrate(self):
        """Re-capture baseline (call when sensor has drifted)."""
        self._capture_baseline()
    
    def disconnect(self) -> None:
        if self._proc is not None:
            self._proc.pause_streaming()
            self._proc.join(timeout=2.0)
        self._connected = False
    
    def is_connected(self) -> bool:
        return self._connected and self._proc is not None and self._proc.is_alive()
    
    def read(self) -> np.ndarray:
        """Return baseline-subtracted tactile reading."""
        sample = self._proc.last_reading  # [timestamp, 15 floats]
        if len(sample) < 16:
            return np.zeros(15, dtype=np.float32)
        raw = sample[1:].astype('float32')
        return raw - self._baseline
    
    def read_magnitude(self) -> float:
        """L2 norm of baseline-subtracted reading. Useful for thresholding."""
        return float(np.linalg.norm(self.read()))
    
    def get_shape(self) -> tuple:
        return (15,)
```

```python
# src/lerobot/tactiles/anyskin/configuration_anyskin.py
from dataclasses import dataclass

@dataclass
class AnySkinConfig:
    name: str           # e.g., 'left_fingertip'
    port: str           # e.g., '/dev/anyskin_left' (udev symlink)
    # baudrate is fixed at 115200 by AnySkin firmware
    # num_mags is fixed at 5 for the standard AnySkin sensor
```

### Smoke Test

```bash
# Verify the sensor works standalone before LeRobot integration
anyskin_viz /dev/anyskin_left
# Press B to recalibrate baseline; touch the sensor; see live response
```

### udev for Stable Port

```bash
# /etc/udev/rules.d/99-anyskin.rules — see hardware_decisions.md for full setup
SUBSYSTEM=="tty", ATTRS{idVendor}=="239a", ATTRS{serial}=="SERIAL_LEFT", \
    SYMLINK+="anyskin_left"
SUBSYSTEM=="tty", ATTRS{idVendor}=="239a", ATTRS{serial}=="SERIAL_RIGHT", \
    SYMLINK+="anyskin_right"
```

---

## File 3: eFlesh Driver

eFlesh ([https://e-flesh.com/](https://e-flesh.com/), CMU origin) is a magnetic-based tactile sensor like AnySkin but with significant differences worth understanding before committing to it.

### eFlesh vs AnySkin: What Differs

| Aspect | AnySkin | eFlesh |
|---|---|---|
| Form factor | Small PCB (~25mm × 25mm) | Flexible cut-to-fit panel |
| Taxel count | 5 taxels × 3 axes = 15 values | Configurable; typical 4×4, 8×8, or custom |
| Mounting | Rigid bolt-on at fingertip | Adhesive or wrap-around on fingertip surfaces |
| Output shape | Flat 15-vector | 2D or 3D array (HxWx3 for 3-axis taxels) |
| Calibration | Single zero baseline per session | Per-taxel offset + per-taxel gain |
| Sensitivity range | Higher resolution per taxel | Lower per-taxel but more spatial coverage |
| Cabling | Single connector | Multiple wires; harder routing |
| Available data | One published dataset (AnySkin) | Sparse public datasets |

**Practical implications**:

- **eFlesh gives spatial information** (where on the fingertip something touched), AnySkin gives concentrated 3-axis force at one point
- **eFlesh covers more surface area** — useful for picking up clothes (contact anywhere), less useful for precision insertion (need specific contact point)
- **Wiring is harder with eFlesh** — multiple wires per finger to route through the wrist
- **No pretrained datasets** include eFlesh; you train everything from scratch on your own data

### Mechanical Mounting

The mechanical mount changes between sensors:

**AnySkin** bolts to the inside of each gripper finger as a small rigid block. Modify the gripper's URDF fingertip link to include the AnySkin block geometry.

**eFlesh** is flexible and wraps around or adheres to the fingertip surface. Two installation patterns:

1. **Adhesive on flat surface**: peel-and-stick to the existing gripper finger pad. Easier but the sensor is exposed to wear.
2. **Wrap-around with protective layer**: wrap around the finger curve, cover with a thin silicone layer. More durable but harder install.

The fingertip URDF collision geometry should be slightly enlarged to reflect the sensor thickness (~2-3mm for eFlesh + protective layer). This matters for contact-aware planners; for learned policies, marginal.

### Driver Implementation

```python
# src/lerobot/tactiles/eflesh/configuration_eflesh.py
from dataclasses import dataclass, field
from typing import Tuple

@dataclass
class EFleshConfig:
    """Configuration for an eFlesh tactile sensor."""
    
    name: str                  # e.g., 'left_fingertip'
    port: str                  # serial port, e.g., '/dev/eflesh_left'
    baud: int = 230400         # eFlesh firmware typically uses higher baud
    
    # Sensor geometry — check your specific eFlesh model
    grid_rows: int = 4         # number of taxel rows
    grid_cols: int = 4         # number of taxel columns
    axes_per_taxel: int = 3    # XYZ magnetic field per taxel
    
    # Operating parameters
    fps: int = 100             # Sensor publishes ~100Hz
    
    # Calibration data — populated from calibration script
    baseline_offsets: list = field(default_factory=list)  # per-taxel zero
    per_taxel_gains: list = field(default_factory=list)   # per-taxel scale
    
    @property
    def output_shape(self) -> Tuple[int, int, int]:
        return (self.grid_rows, self.grid_cols, self.axes_per_taxel)
    
    @property
    def total_values_per_frame(self) -> int:
        return self.grid_rows * self.grid_cols * self.axes_per_taxel
```

```python
# src/lerobot/tactiles/eflesh/eflesh.py
from multiprocessing import Process, Queue
import time
import serial
import numpy as np

from lerobot.tactiles.tactile_sensor import TactileSensor
from lerobot.tactiles.eflesh.configuration_eflesh import EFleshConfig


class EFleshProcess(Process):
    """Runs in a separate process. Reads from serial, posts to queue.
    
    Same pattern as AnySkinProcess — serial reads block, isolate them
    in a separate process to avoid blocking the main robot loop.
    """
    
    def __init__(self, port: str, baud: int, expected_values: int, queue: Queue):
        super().__init__(daemon=True)
        self.port = port
        self.baud = baud
        self.expected_values = expected_values
        self.queue = queue
        self._stop = False
    
    def run(self):
        ser = serial.Serial(self.port, self.baud, timeout=1.0)
        ser.reset_input_buffer()
        
        while not self._stop:
            line = ser.readline().decode('utf-8', errors='ignore').strip()
            if not line:
                continue
            try:
                values = [float(x) for x in line.split(',')]
                if len(values) == self.expected_values:
                    if not self.queue.full():
                        self.queue.put(np.array(values, dtype=np.float32))
            except ValueError:
                continue
        
        ser.close()


class EFlesh(TactileSensor):
    """eFlesh tactile sensor driver.
    
    Hardware: flexible panel of magnetic taxels.
    Firmware: microcontroller reads magnetometer array, sends over serial.
    Output: Grid of taxels, each producing a 3-axis magnetic field reading.
    Reshaped to (rows, cols, 3) on read().
    """
    
    def __init__(self, config: EFleshConfig):
        self.config = config
        self._connected = False
        self._process: EFleshProcess | None = None
        self._queue: Queue | None = None
        self._latest_reading = np.zeros(config.output_shape, dtype=np.float32)
        
        # Load calibration if available
        self._baseline = self._load_baseline_or_zero()
        self._gains = self._load_gains_or_ones()
    
    @property
    def name(self) -> str:
        return self.config.name
    
    def _load_baseline_or_zero(self) -> np.ndarray:
        if self.config.baseline_offsets:
            return np.array(self.config.baseline_offsets, dtype=np.float32).reshape(self.config.output_shape)
        return np.zeros(self.config.output_shape, dtype=np.float32)
    
    def _load_gains_or_ones(self) -> np.ndarray:
        if self.config.per_taxel_gains:
            return np.array(self.config.per_taxel_gains, dtype=np.float32).reshape(self.config.output_shape)
        return np.ones(self.config.output_shape, dtype=np.float32)
    
    def connect(self) -> None:
        if self._connected:
            return
        self._queue = Queue(maxsize=5)
        self._process = EFleshProcess(
            port=self.config.port,
            baud=self.config.baud,
            expected_values=self.config.total_values_per_frame,
            queue=self._queue,
        )
        self._process.start()
        self._connected = True
        time.sleep(0.5)  # Let serial settle
    
    def disconnect(self) -> None:
        if self._process is not None:
            self._process._stop = True
            self._process.terminate()
            self._process.join(timeout=2.0)
        self._connected = False
    
    def is_connected(self) -> bool:
        return self._connected and self._process is not None and self._process.is_alive()
    
    def read(self) -> np.ndarray:
        """Return calibrated tactile reading shaped (rows, cols, 3)."""
        # Drain queue to get latest
        latest_flat = None
        while self._queue is not None and not self._queue.empty():
            latest_flat = self._queue.get_nowait()
        
        if latest_flat is not None:
            # Reshape flat array to grid
            raw = latest_flat.reshape(self.config.output_shape)
            # Apply calibration: (raw - baseline) * gain
            self._latest_reading = (raw - self._baseline) * self._gains
        
        return self._latest_reading.copy()
    
    def get_shape(self) -> tuple:
        return self.config.output_shape
    
    def calibrate_baseline(self, duration_s: float = 5.0) -> np.ndarray:
        """Capture per-taxel baseline with no contact.
        
        Run this with no contact on the sensor for `duration_s` seconds,
        average the readings, save as the new baseline.
        """
        if not self.is_connected():
            raise RuntimeError("Sensor must be connected to calibrate")
        
        # Temporarily zero baseline and unity gain to read raw
        old_baseline = self._baseline.copy()
        old_gains = self._gains.copy()
        self._baseline = np.zeros_like(self._baseline)
        self._gains = np.ones_like(self._gains)
        
        samples = []
        start = time.time()
        while time.time() - start < duration_s:
            samples.append(self.read())
            time.sleep(0.05)
        
        new_baseline = np.array(samples).mean(axis=0)
        self._baseline = new_baseline
        self._gains = old_gains  # restore gains
        
        return new_baseline
```

### Calibration: Critical Setup Step

Unlike AnySkin (single zero baseline), eFlesh needs **per-taxel baseline + per-taxel gain calibration**. Each taxel has a slightly different magnetic baseline (manufacturing variation) and slightly different sensitivity.

The eFlesh repository provides calibration tooling — **use that, don't write your own**:

```bash
# Reference the official eFlesh calibration tooling
# (Check the e-flesh.com repo or paper for current location)
cd ~/eflesh_tools
python3 calibrate_eflesh.py \
    --port /dev/eflesh_left \
    --output /home/robot/robot_ws/src/robot_bringup/config/calibration/tactile/eflesh_left.yaml
```

The output looks like:

```yaml
# config/calibration/tactile/eflesh_left.yaml
sensor_name: left_fingertip
grid_shape: [4, 4, 3]
calibration_timestamp: '2026-05-15 14:32'
baseline_offsets:  # per-taxel zero values (48 floats for 4x4x3)
  - [-12.3, 4.5, 102.1,    # taxel [0,0] xyz
     -15.2, 3.8, 99.4,     # taxel [0,1] xyz
     ...]
per_taxel_gains:  # per-taxel scale factors
  - [1.02, 0.98, 1.05,
     1.01, 1.04, 0.97,
     ...]
```

Load this into the EFleshConfig at robot bringup. Recalibrate baseline at every session startup (5 seconds, automated).

### Mechanical Wiring Considerations

eFlesh has more wires than AnySkin — each sensor panel has signal lines for the microcontroller plus power. For two-fingertip installation:

- Route wires along the back of each gripper finger
- Through the wrist (this is the constraint — wrist diameter limits cable count)
- Up the forearm to a microcontroller mount point
- USB to the Jetson

**Common wiring issue**: wires get pinched in finger linkage during open/close. Plan strain relief at every joint. Test by manually cycling the gripper before powering on.

### Training Data Implications (Critical)

This is the practical consequence that affects the build plan.

**No public datasets contain eFlesh data.** Open-X, DROID, ALOHA, SO-100/101 public, MolmoAct2 pretraining, π0 — none have tactile of any kind. Implication: every dimension of tactile data in your training set must come from your own teleoperation.

**The policy's tactile encoder is trained from scratch.** Vision encoders (DinoV2, CLIP, SigLIP) are pretrained and bring transferable knowledge. Tactile has no equivalent. The encoder must learn from your data alone.

**Co-training masks**: for any tactile-using policy, the mask profile changes:

| Source | Action mask | Tactile mask |
|---|---|---|
| Your data with tactile | `[1]*18` | `1` (use tactile loss) |
| Your data without tactile | `[1]*18` | `0` (mask out tactile) |
| All public datasets | varying | `0` (no tactile data) |

The tactile encoder gets gradient only from your own tactile-containing data. The vision/state path still benefits from co-training.

**Data volume implications**: budget 30-50% more episodes per skill when including tactile, because:
- You're learning a new encoder from scratch
- Tactile contact patterns vary more than visual scenes (sensor contact is binary/sparse)
- Noise in tactile data needs to be averaged out by volume

For a clothes-pickup skill that needs 200 episodes without tactile, plan for 250-300 with tactile.

### When Tactile Actually Helps

eFlesh (or any tactile) pays off for specific task categories:

**Pays off**:
- Picking up fragile objects (don't crush)
- Picking up slippery objects (detect slip)
- Insertion tasks (peg-in-hole, plug-in-outlet)
- Compliant handoffs (hand to human)
- Picking up varied weights (detect when grasp is secure)

**Doesn't pay off**:
- Standard top-down picks of rigid objects (vision handles this)
- Navigation
- Pushing objects
- Picking up large objects (clothes pickup — surprising counterexample, see below)

**Surprising case — clothes pickup**: you'd expect tactile to help (clothes are deformable, slippery). In practice, vision-only policies can pick up clothes if trained on enough varied examples. Tactile adds marginal benefit. The dominant signal is visual: see the pile, reach in, close gripper, lift.

If you've planned eFlesh for clothes pickup specifically, reconsider — the bang-for-buck is low.

### Recommended Decision Process

Given the costs (~3-4 weeks added to schedule, harder wiring, more training data, no pretraining help), be intentional about adding eFlesh:

1. **Don't include in initial build (Phases 1-5).** Get vision-only working first.
2. **In Phase 5, identify which skills are failing for tactile-relevant reasons.** If none are, defer.
3. **For specific tactile-relevant skills, add eFlesh.** Don't add globally; add per-task as needed.
4. **Plan a focused 4-week sub-project** when you add it: install, calibrate, integrate, collect data, retrain.

This is the same recommendation as for AnySkin — tactile is optional and additive. Both sensors are good. The choice between them is largely about form factor preferences and what specific tasks you're targeting.

If you must choose now:
- **AnySkin**: simpler installation, more pretrained reference data available, smaller wire bundle
- **eFlesh**: more spatial coverage, better for tasks where contact location matters, more flexible installation

For most apartment robotics tasks: AnySkin is probably the right starting choice. eFlesh's spatial advantage shines mainly in precision manipulation that's outside the typical apartment task scope.

---

## File 4: Wire Tactile Into XLerobot Robot Class

```python
# src/lerobot/robots/xlerobot_full/xlerobot_full.py
# Modify the XLerobot robot class to register tactile sensors as
# observation sources.

class XLerobotFull(Robot):
    def __init__(self, config: XLerobotFullConfig):
        super().__init__(config)
        # ... existing motor and camera setup ...
        
        # NEW: tactile sensors
        self.tactiles: dict[str, TactileSensor] = {}
        for tactile_cfg in config.tactiles:
            if tactile_cfg.type == 'anyskin':
                from lerobot.tactiles.anyskin import AnySkin, AnySkinConfig
                self.tactiles[tactile_cfg.name] = AnySkin(tactile_cfg.config)
            elif tactile_cfg.type == 'eflesh':
                from lerobot.tactiles.eflesh import EFlesh, EFleshConfig
                self.tactiles[tactile_cfg.name] = EFlesh(tactile_cfg.config)
    
    def connect(self) -> None:
        # ... existing connect logic ...
        for tactile in self.tactiles.values():
            tactile.connect()
    
    def disconnect(self) -> None:
        # ... existing disconnect logic ...
        for tactile in self.tactiles.values():
            tactile.disconnect()
    
    def get_observation(self) -> dict:
        obs = super().get_observation()
        
        # Add tactile readings to observation dict
        for name, tactile in self.tactiles.items():
            obs[f'observation.tactile.{name}'] = tactile.read()
        
        return obs
```

---

## File 5: Dependencies

```toml
# pyproject.toml additions
[project.optional-dependencies]
tactile = [
    "pyserial>=3.5",
    "numpy>=1.24",
]

# Then install
# uv pip install -e ".[tactile]"
```

---

## File 6: Config Example

```yaml
# Your robot config (config_xlerobot_full.py or YAML)
tactiles:
  - name: left_fingertip
    type: anyskin
    config:
      port: /dev/anyskin_left
      baud: 115200
      fps: 100
  
  - name: right_fingertip
    type: anyskin
    config:
      port: /dev/anyskin_right
      baud: 115200
      fps: 100
```

Add udev rules for stable port names:
```
# /etc/udev/rules.d/99-anyskin.rules
SUBSYSTEM=="tty", ATTRS{serial}=="ANYSKIN_L_xxx", SYMLINK+="anyskin_left"
SUBSYSTEM=="tty", ATTRS{serial}=="ANYSKIN_R_xxx", SYMLINK+="anyskin_right"
```

---

## Tests

```python
# tests/tactiles/test_anyskin_integration.py
import numpy as np
import pytest
from lerobot.tactiles.anyskin import AnySkin, AnySkinConfig

@pytest.mark.hardware  # Only runs with actual hardware
def test_anyskin_reads():
    config = AnySkinConfig(name='test', port='/dev/anyskin_left')
    sensor = AnySkin(config)
    sensor.connect()
    
    # Read multiple times — values should be consistent or varying
    readings = [sensor.read() for _ in range(10)]
    
    for r in readings:
        assert r.shape == (15,)
        assert r.dtype == np.float32
        assert not np.all(r == 0)  # All zeros = sensor disconnected
    
    sensor.disconnect()
    assert not sensor.is_connected()
```

---

## Live Hardware Smoke Test

```python
# scripts/tactile_smoke_test.py
# Run as standalone script with sensor connected
"""Verify tactile sensor produces sensible data."""

from lerobot.tactiles.anyskin import AnySkin, AnySkinConfig

config = AnySkinConfig(name='left_fingertip', port='/dev/anyskin_left')
sensor = AnySkin(config)
sensor.connect()

print("Press and release sensor; values should change.")
print("Press CTRL+C to exit.\n")

try:
    while True:
        reading = sensor.read()
        # Compact display
        print(f"\rReadings: {reading[:5]} ... ", end='', flush=True)
        time.sleep(0.1)
except KeyboardInterrupt:
    pass
finally:
    sensor.disconnect()
```

---

## Training Considerations

When training a policy with tactile observations:

```python
# Policy receives tactile in its observation dict
observation = {
    "observation.images.head": (H, W, 3),
    "observation.images.left_wrist": (H, W, 3),
    "observation.images.right_wrist": (H, W, 3),
    "observation.state": [18 floats],
    "observation.tactile.left_fingertip": (15,),    # NEW
    "observation.tactile.right_fingertip": (15,),   # NEW
}
```

**For ACT and Diffusion Policy**: tactile encoder learns alongside everything else. Train from scratch with tactile in your data. Works cleanly.

**For MolmoAct2 and π0.5**: not pretrained with tactile. Two options:

1. **Skip tactile for VLAs**, use ACT specialists for tactile-relevant tasks. Realistic recommendation given how few VLA pretraining datasets include tactile.

2. **Add tactile encoder as a parallel modality**, train its weights from scratch while fine-tuning the VLA. Research-grade.

---

## What This Doesn't Cover

- **Tactile-triggered safety reflexes**: that's a ROS2 safety_monitor_node concern, separate from co-training
- **Tactile calibration tooling**: AnySkin and eFlesh have their own calibration utilities; refer to their docs
- **Sensor manufacturing**: this assumes you have working sensors. AnySkin and eFlesh have open-source designs but assembly is its own project
- **Cross-embodiment tactile transfer**: tactile sensors vary too much across hardware to transfer learnings between robots

---

## Total Footprint

| File | Lines |
|---|---|
| `tactile_sensor.py` (base class) | ~50 |
| `anyskin.py` | ~120 |
| `anyskin/configuration_anyskin.py` | ~15 |
| `eflesh.py` (similar to AnySkin) | ~120 |
| `eflesh/configuration_eflesh.py` | ~15 |
| Wiring into XLerobot robot class | ~30 |
| Tests | ~80 |
| `tactile_smoke_test.py` | ~30 |

**Total: ~460 lines** of additions to the LeRobot fork.

---

## When to Add This

**Don't add tactile during initial build.** Phases 1-5 produce a working robot with vision and proprioception. Tactile is a Phase 5+ optional enhancement.

**Add it when**: a specific skill is failing for tactile-relevant reasons. E.g., gripper crushes fragile objects (need force feedback) or drops slippery objects (need slip detection).

**Don't add it when**: the policy seems to be working OK without it. Tactile doesn't help every task; the visual feedback from D405 wrist cameras already covers most cases.