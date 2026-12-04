# Automotive Piezo Haptic Controller

A zero-third-party-dependency Python 3.8+ companion controller for automotive
touchscreen piezoelectric haptics. It provides sensor conversion, press
classification, a force-adaptive electric-field target, quiet sine/sweep DAC
reference waveform generation, button staggering, JSON telemetry, and a
stdin streaming interface.

> **Hardware safety:** This repository does not drive a piezo actuator directly.
> Its WAV files are low-voltage DAC reference signals only. A real installation
> requires a suitably rated piezo driver, galvanic isolation where appropriate,
> current limiting, over-voltage protection, discharge paths, interlocks,
> measured actuator capacitance, thermal limits, and a hardware emergency stop.
> Never connect a sound-card/AD2 output directly to a piezo stack that requires
> high voltage.

## Files

- `automotive_piezo_haptic_controller.py` — controller and CLI
- `test_automotive_piezo_haptic_controller.py` — `unittest` coverage
- `README.md` — this guide

## Requirements

- Python 3.8 or newer
- Standard library only: `math`, `wave`, `struct`, `json`, `argparse`,
  `time`, `os`, `sys`, and `unittest`
- No `pip install` step

## Run in GitHub Codespaces

```bash
python --version
python -m unittest discover -s . -p "test_*.py" -v
python automotive_piezo_haptic_controller.py --demo
```

The demo creates WAV reference files in `demo_outputs/` and prints one JSON
telemetry record per scenario.

## CLI examples

Custom single-button waveform:

```bash
python automotive_piezo_haptic_controller.py \
  --vs-volts 0.9 --freq-hz 300 --waveform sine \
  --button-id 1 --out demo_outputs/custom_drive.wav
```

Sweep:

```bash
python automotive_piezo_haptic_controller.py \
  --vs-volts 0.9 --waveform sweep --duration-s 0.2 \
  --button-id 2 --out demo_outputs/sweep.wav
```

Multi-button scheduling:

```bash
python automotive_piezo_haptic_controller.py \
  --vs-volts 0.9 --buttons 1 2 3 \
  --out demo_outputs/multi_button.wav
```

Stream newline-delimited ADC readings from a DAQ/AD2 acquisition script:

```bash
printf '0.25\n0.55\n0.85\n1.10\n' | \
  python automotive_piezo_haptic_controller.py \
  --stream-adc-stdin --threshold-v 0.5
```

The stream interface emits JSON commands/telemetry. It does not open a device
or transmit samples to an Analog Discovery 2; connect its output to your
hardware-specific acquisition and driver application.

## Controller model

### Sensor-to-force conversion

For the supplied voltage-divider voltage \(V_s\):

\[
R_{ca} = \frac{150 V_s}{1 - V_s/1000}
\]

\[
F = 67.4 R_{ca}^{-0.784}
\]

The default noise threshold is 0.5 V. The optional sensitive threshold is
0.3 V. Values below the selected threshold are rejected and do not actuate.
The function accepts values in the equation's stated 0 to less-than-1000
scale; for a normalized 0–5 V ADC, pass its measured voltage directly.
Confirm the actual divider scaling and calibration before using real sensor
hardware.

Press duration classification:

| Duration | Class |
|---|---|
| Less than 0.2 s | `quick_press_0.2s` |
| 0.2 s to less than 0.5 s | `medium_press_0.5s` |
| 0.5 s and above | `long_press_1.0s` |

### Force-adaptive electric field

The controller applies the supplied load attenuation:

\[
d_{loaded} = d_{free}(E)\exp[-0.22\min(F,12)] + d_{floor}
\]

The baseline floor `d_floor` is configurable (defaults to 0 µm because no numerical value was supplied). The controller adds a tiny numerical margin to target strictly more than 2.0 µm. The supplied paper/task parameters do not specify a complete numeric
\(d_{free}(E)\) calibration curve. The code therefore uses an explicit
empirical coefficient:

\[
d_{free} = E \cdot K \cdot 0.72
\]

where \(K\) is `calibration_um_per_v_per_um`, defaulting to 1.0 for
demonstration only. **This default is not claimed to be a measured paper
constant.** Measure the actual actuator displacement versus field under the
intended mounting and temperature conditions, then pass the fitted \(K\) into
`compute_adaptive_drive_field()` or the compiler API.

The requested field is clamped to 10–30 V/µm. If the 2.0 µm target cannot be
achieved at 30 V/µm, `target_achievable` is `false`; the controller does not
claim successful tactile feedback. The 50 V/µm value is retained as a hard
breakdown guard, not an operating target.

### Stack voltage interpretation

The coating is specified as two 28 µm layers electrically in parallel.
Accordingly, voltage across each layer is calculated as:

\[
V_{drive}=E \cdot 28\ \mu m
\]

The 56 µm combined mechanical thickness is not multiplied by the field to
obtain parallel-stack voltage.

### Waveform and button scheduling

- `sine`: pure sinusoid, 100–700 Hz; default 300 Hz
- `sweep`: linear 100–700 Hz sweep
- Triangle, square, and unknown waveforms are rejected and replaced with a
  300 Hz sine.
- Mono, signed 16-bit PCM WAV at 16 kHz by default.
- Button IDs are restricted to 1–5.
- Multi-button entries receive 500 µs incremental schedule offsets. The
  generated WAV is the reference waveform for the first listed button;
  `button_schedule` reports all phase/stagger entries. This is a scheduling
  description, not independent multi-channel hardware output.

The 96.5% cabin quietness figure is a paper-reported result, not a guarantee
that this implementation or a particular vehicle installation will achieve
that acoustic performance. Validate sound pressure and vibration in the
target cabin.

## Python API

```python
from automotive_piezo_haptic_controller import (
    decode_piezo_touch_sensor,
    compute_adaptive_drive_field,
    compile_automotive_haptic_drive,
)

sensor = decode_piezo_touch_sensor(0.85, press_duration_s=0.5)
field = compute_adaptive_drive_field(
    force_n=4.0,
    calibration_um_per_v_per_um=1.0,
)
drive = compile_automotive_haptic_drive(
    waveform="sine",
    frequency_hz=300,
    force_n=4.0,
    button_id=1,
    output_path="demo_outputs/example.wav",
)
```

## Hardware integration checklist

1. Characterize the voltage-divider transfer function and ADC input range.
2. Calibrate sensor force against a traceable load cell.
3. Measure displacement versus field for the actual PET/BaTiO3/PUA/electrode
   stack and derive the calibration coefficient.
4. Verify field, voltage, current, dielectric loss, temperature, and duty-cycle
   limits with the actuator manufacturer and laboratory instrumentation.
5. Implement independent analog over-voltage/current protection and a safe
   discharge path; software limits are not safety-rated protection.
6. Validate the amplifier's gain, bandwidth, slew rate, output impedance,
   capacitive-load stability, and fault behavior.
7. Measure acoustic output, cross-talk, touch latency, and tactile perception
   across representative users, loads, temperature, and aging.
8. Only then connect the generated DAC reference through the validated driver.

## Validation

```bash
python -m unittest discover -s . -p "test_*.py" -v
```

The tests cover equations, thresholds, invalid inputs, adaptive-field bounds,
unachievable displacement reporting, waveform format, waveform rejection,
button scheduling, directory creation, demo behavior, and CLI output.

## Research attribution and scope

Companion implementation based on the project parameters supplied for:

Van-Cuong Nguyen, Pierre-Jean Cottinet, Minh-Quyen Le et al.,
“Haptic Feedback Device Using 3D-Printed Flexible, Multilayered Piezoelectric
Coating for In-Car Touchscreen Interface,” *Micromachines* 14 (2023), 1553.

This software is an engineering companion prototype. It does not reproduce
or independently verify every experimental result, equation, figure, or
future-work claim in the publication. Verify all equations and material
parameters against the paper and the specific manufactured actuator before
hardware use.

## License

MIT. Add the project's MIT `LICENSE` text at the repository root.
