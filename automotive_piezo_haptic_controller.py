# Copyright (c) 2026 Bhawna Ahirwar
# Licensed under the MIT License. See LICENSE file in the project root.
"""Automotive piezoelectric haptic companion controller.

The WAV output is a low-voltage DAC reference waveform. It is NOT a high-voltage
piezo driver and must only feed appropriately isolated, current-limited,
hardware-specific amplification and protection circuitry.
"""
import math
import wave
import struct
import json
import argparse
import time
import os
import sys

PET_DIAMETER_MM = 30.0
PET_THICKNESS_UM = 50.0
PET_YOUNGS_MODULUS_GPA = 2.62
PIEZO_RADIUS_MM = 18.0
RADIUS_RATIO = 0.6
THICKNESS_RATIO = 1.5
PIEZO_LAYER_THICKNESS_UM = 28.0
PIEZO_TOTAL_THICKNESS_UM = 56.0
ELECTRODE_STIFFNESS_FACTOR = 0.72
DEFAULT_THRESHOLD_V = 0.5
QUICK_THRESHOLD_V = 0.3
D_MIN_THRESHOLD_UM = 2.0
MIN_DRIVE_FIELD_V_PER_UM = 10.0
MAX_SAFE_FIELD_V_PER_UM = 30.0
HARD_BREAKDOWN_FIELD_V_PER_UM = 50.0
MAX_FORCE_N = 12.0
LOAD_DECAY_PER_N = 0.22
SAMPLE_RATE_HZ = 16000
DEFAULT_FREQUENCY_HZ = 300.0
MIN_FREQUENCY_HZ = 100.0
MAX_FREQUENCY_HZ = 700.0
DEFAULT_DURATION_S = 0.20
DEFAULT_CALIBRATION_UM_PER_V_PER_UM = 1.0


class HapticSafetyError(ValueError):
    """Raised when a requested drive violates configured safety constraints."""


def _finite_number(value, name):
    try:
        result = float(value)
    except (TypeError, ValueError):
        raise ValueError("{} must be a finite number".format(name))
    if not math.isfinite(result):
        raise ValueError("{} must be a finite number".format(name))
    return result


def decode_piezo_touch_sensor(vs_volts, press_duration_s=0.5,
                              threshold_v=DEFAULT_THRESHOLD_V):
    """Decode voltage-divider ADC reading using the supplied Eq. 1 and Eq. 2.

    `vs_volts` is interpreted in the same voltage scale as the equation.
    For a normalized 0-5 V ADC, pass the measured voltage directly.
    """
    vs = _finite_number(vs_volts, "vs_volts")
    duration = _finite_number(press_duration_s, "press_duration_s")
    threshold = _finite_number(threshold_v, "threshold_v")
    if not 0.0 <= vs < 1000.0:
        raise ValueError("vs_volts must satisfy 0 <= Vs < 1000")
    if duration < 0.0:
        raise ValueError("press_duration_s cannot be negative")
    if threshold <= 0.0 or threshold >= 1000.0:
        raise ValueError("threshold_v must be between 0 and 1000")

    if vs < threshold:
        gesture = "noise_rejected"
        r_ca = None
        force_n = 0.0
        accepted = False
    else:
        # Eq. (1): R_ca = (150 * Vs) / (1 - Vs/1000)
        denominator = 1.0 - (vs / 1000.0)
        if denominator <= 0.0:
            raise ValueError("Vs is too close to the divider singularity")
        r_ca = (150.0 * vs) / denominator
        # Eq. (2): F = 67.4 * R_ca ** -0.784
        force_n = 67.4 * (r_ca ** -0.784) if r_ca > 0.0 else 0.0
        if duration < 0.2:
            gesture = "quick_press_0.2s"
        elif duration < 0.5:
            gesture = "medium_press_0.5s"
        elif duration < 1.0:
            gesture = "long_press_1.0s"
        else:
            gesture = "long_press_1.0s"
        accepted = True

    return {
        "accepted": accepted,
        "vs_volts": vs,
        "threshold_v": threshold,
        "r_ca_ohms": r_ca,
        "force_n": force_n,
        "press_duration_s": duration,
        "gesture": gesture,
    }


def compute_adaptive_drive_field(force_n, calibration_um_per_v_per_um=
                                 DEFAULT_CALIBRATION_UM_PER_V_PER_UM,
                                 d_min_um=D_MIN_THRESHOLD_UM,
                                 electrode_factor=ELECTRODE_STIFFNESS_FACTOR,
                                 baseline_floor_um=0.0):
    """Compute a bounded field that targets the minimum loaded displacement.

    Empirical free-displacement model:
        d_free_um = E_V_per_um * calibration_um_per_v_per_um * electrode_factor
    Load model from the project specification:
        d_loaded = d_free * exp(-0.22 * min(F, 12))
    The calibration coefficient MUST be measured for the actual laminate,
    electrode geometry, driver and mounting stack before hardware deployment.
    """
    force = _finite_number(force_n, "force_n")
    calibration = _finite_number(calibration_um_per_v_per_um,
                                 "calibration_um_per_v_per_um")
    target = _finite_number(d_min_um, "d_min_um")
    electrode = _finite_number(electrode_factor, "electrode_factor")
    baseline = _finite_number(baseline_floor_um, "baseline_floor_um")
    if force < 0.0:
        raise ValueError("force_n cannot be negative")
    if calibration <= 0.0 or target <= 0.0:
        raise ValueError("calibration and displacement target must be positive")
    if not 0.0 < electrode <= 1.0:
        raise ValueError("electrode_factor must be in (0, 1]")
    if baseline < 0.0:
        raise ValueError("baseline_floor_um cannot be negative")

    capped_force = min(force, MAX_FORCE_N)
    load_factor = math.exp(-LOAD_DECAY_PER_N * capped_force)
    # A 1e-6 um numerical margin makes the requested threshold strictly exceeded.
    required_displacement = max(0.0, target + 1e-6 - baseline)
    required_field = required_displacement / (calibration * electrode * load_factor)
    field = min(MAX_SAFE_FIELD_V_PER_UM,
                max(MIN_DRIVE_FIELD_V_PER_UM, required_field))
    d_free = field * calibration * electrode
    d_loaded = d_free * load_factor + baseline
    achievable = d_loaded >= target

    if field > HARD_BREAKDOWN_FIELD_V_PER_UM:
        raise HapticSafetyError("Requested field exceeds hard breakdown guard")
    # Each 28 um layer is electrically in parallel: voltage across each layer
    # is E * 28 um; do not multiply by the 56 um mechanical stack thickness.
    drive_voltage_v = field * PIEZO_LAYER_THICKNESS_UM
    return {
        "force_n": force,
        "force_used_n": capped_force,
        "load_factor": load_factor,
        "calibration_um_per_v_per_um": calibration,
        "d_free_um": d_free,
        "d_loaded_um": d_loaded,
        "target_displacement_um": target,
        "baseline_floor_um": baseline,
        "target_achievable": achievable,
        "electric_field_v_per_um": field,
        "drive_voltage_v_per_layer": drive_voltage_v,
        "max_safe_field_v_per_um": MAX_SAFE_FIELD_V_PER_UM,
        "hard_breakdown_field_v_per_um": HARD_BREAKDOWN_FIELD_V_PER_UM,
        "electrode_stiffness_factor": electrode,
    }


def _button_phase(button_id, stagger_us=500):
    button = int(button_id)
    if button < 1 or button > 5:
        raise ValueError("button_id must be in the range 1..5")
    if stagger_us < 0:
        raise ValueError("stagger_us cannot be negative")
    return (button - 1) * int(stagger_us)


def _synthesize_samples(frequency_hz, waveform, duration_s, amplitude,
                        phase_rad=0.0, sample_rate=SAMPLE_RATE_HZ):
    count = max(1, int(round(duration_s * sample_rate)))
    samples = []
    for index in range(count):
        t = index / float(sample_rate)
        if waveform == "sine":
            phase = (2.0 * math.pi * frequency_hz * t) + phase_rad
        elif waveform == "sweep":
            # Linear sweep from 100 to 700 Hz over the requested duration.
            sweep_rate = (MAX_FREQUENCY_HZ - MIN_FREQUENCY_HZ) / duration_s
            phase = (2.0 * math.pi *
                     (MIN_FREQUENCY_HZ * t + 0.5 * sweep_rate * t * t))
            phase += phase_rad
        else:
            raise ValueError("Only sine and sweep waveforms are supported")
        samples.append(int(max(-32767, min(32767,
                          round(32767.0 * amplitude * math.sin(phase))))))
    return samples


def _write_wav(path, samples, sample_rate=SAMPLE_RATE_HZ):
    directory = os.path.dirname(os.path.abspath(path))
    os.makedirs(directory, exist_ok=True)
    with wave.open(path, "wb") as wav_file:
        wav_file.setnchannels(1)
        wav_file.setsampwidth(2)
        wav_file.setframerate(sample_rate)
        payload = b"".join(struct.pack("<h", sample) for sample in samples)
        wav_file.writeframes(payload)
    return path


def compile_automotive_haptic_drive(frequency_hz=DEFAULT_FREQUENCY_HZ,
                                    waveform="sine",
                                    duration_s=DEFAULT_DURATION_S,
                                    button_id=1, buttons=None,
                                    amplitude=0.5,
                                    output_path="demo_outputs/drive.wav",
                                    sample_rate=SAMPLE_RATE_HZ,
                                    force_n=0.0,
                                    calibration_um_per_v_per_um=
                                    DEFAULT_CALIBRATION_UM_PER_V_PER_UM):
    """Compile a quiet sine/sweep mono 16-bit DAC reference WAV.

    Unsupported/noisy waveform requests (triangle, square, etc.) are safely
    upgraded to a 300 Hz sine. For a button array, each requested channel is
    represented by a separate phase-offset schedule entry; the returned WAV
    is the first requested button's reference waveform.
    """
    start = time.perf_counter()
    requested_waveform = str(waveform).lower()
    requested_frequency = _finite_number(frequency_hz, "frequency_hz")
    duration = _finite_number(duration_s, "duration_s")
    amp = _finite_number(amplitude, "amplitude")
    rate = int(sample_rate)
    if duration <= 0.0 or duration > 10.0:
        raise ValueError("duration_s must be in (0, 10]")
    if rate < 8000 or rate > 192000:
        raise ValueError("sample_rate must be between 8000 and 192000 Hz")
    if not 0.0 < amp <= 1.0:
        raise ValueError("amplitude must be in (0, 1]")

    if requested_waveform not in ("sine", "sweep"):
        effective_waveform = "sine"
        effective_frequency = DEFAULT_FREQUENCY_HZ
        waveform_rejected = True
    else:
        effective_waveform = requested_waveform
        effective_frequency = requested_frequency
        waveform_rejected = False

    if effective_waveform == "sine":
        if not MIN_FREQUENCY_HZ <= effective_frequency <= MAX_FREQUENCY_HZ:
            raise ValueError("sine frequency must be within 100..700 Hz")
    else:
        effective_frequency = DEFAULT_FREQUENCY_HZ

    if buttons is None:
        button_list = [int(button_id)]
    else:
        button_list = [int(item) for item in buttons]
        if not button_list:
            raise ValueError("buttons cannot be empty")
    if len(set(button_list)) != len(button_list):
        raise ValueError("buttons must not contain duplicates")
    for item in button_list:
        _button_phase(item)

    schedule = []
    for item in button_list:
        stagger = _button_phase(item)
        schedule.append({
            "button_id": item,
            "stagger_us": stagger,
            "phase_rad": (2.0 * math.pi * (stagger / 1000000.0) *
                          (effective_frequency if effective_waveform == "sine"
                           else MIN_FREQUENCY_HZ)),
        })

    first_phase = schedule[0]["phase_rad"]
    samples = _synthesize_samples(effective_frequency, effective_waveform,
                                  duration, amp, first_phase, rate)
    _write_wav(output_path, samples, rate)
    adaptive = compute_adaptive_drive_field(
        force_n, calibration_um_per_v_per_um)
    elapsed_ms = (time.perf_counter() - start) * 1000.0
    return {
        "output_path": output_path,
        "sample_rate_hz": rate,
        "sample_count": len(samples),
        "sample_width_bits": 16,
        "channels": 1,
        "requested_waveform": requested_waveform,
        "waveform": effective_waveform,
        "waveform_rejected": waveform_rejected,
        "requested_frequency_hz": requested_frequency,
        "frequency_hz": effective_frequency,
        "duration_s": duration,
        "amplitude": amp,
        "button_schedule": schedule,
        "cross_talk_staggered": len(schedule) > 1,
        "adaptive_drive": adaptive,
        "compiler_ms": elapsed_ms,
        "output_kind": "low_voltage_dac_reference_only",
    }


def run_demo(output_dir="demo_outputs"):
    os.makedirs(output_dir, exist_ok=True)
    cases = [
        {"name": "normal_medium_press", "vs": 0.85, "duration": 0.3,
         "force": 2.0, "waveform": "sine", "buttons": [1]},
        {"name": "heavy_fingertip_load", "vs": 1.0, "duration": 1.0,
         "force": 8.5, "waveform": "sine", "buttons": [1]},
        {"name": "sub_threshold_noise", "vs": 0.25, "duration": 0.1,
         "force": 0.0, "waveform": "sine", "buttons": [1]},
        {"name": "noisy_waveform_request", "vs": 0.85, "duration": 0.3,
         "force": 2.0, "waveform": "triangle", "buttons": [1]},
        {"name": "multi_button_press", "vs": 0.9, "duration": 0.5,
         "force": 3.0, "waveform": "sine", "buttons": [1, 2]},
    ]
    results = []
    for index, case in enumerate(cases, 1):
        decoded = decode_piezo_touch_sensor(case["vs"], case["duration"])
        record = {"case": index, "scenario": case["name"], "sensor": decoded}
        if decoded["accepted"]:
            output = os.path.join(output_dir, "case_{}.wav".format(index))
            compiled = compile_automotive_haptic_drive(
                waveform=case["waveform"], duration_s=0.2,
                buttons=case["buttons"], output_path=output,
                force_n=case["force"])
            record["drive"] = compiled
        else:
            record["actuation"] = "rejected_no_waveform_generated"
        results.append(record)
        print(json.dumps(record, sort_keys=True))
    return results


def stream_adc_stdin(threshold_v=DEFAULT_THRESHOLD_V):
    """Read one ADC voltage per stdin line and emit one JSON result per line."""
    for line in sys.stdin:
        raw = line.strip()
        if not raw:
            continue
        try:
            decoded = decode_piezo_touch_sensor(float(raw),
                                                threshold_v=threshold_v)
            result = {"sensor": decoded}
            if decoded["accepted"]:
                drive = compute_adaptive_drive_field(decoded["force_n"])
                result["drive"] = drive
                result["command"] = "prepare_sine_300hz_dac_reference"
            else:
                result["command"] = "no_actuation"
            print(json.dumps(result, sort_keys=True), flush=True)
        except (ValueError, HapticSafetyError) as exc:
            print(json.dumps({"error": str(exc), "input": raw}), flush=True)


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Automotive piezo haptic DAC-reference companion controller")
    parser.add_argument("--demo", action="store_true")
    parser.add_argument("--vs-volts", type=float)
    parser.add_argument("--press-duration-s", type=float, default=0.5)
    parser.add_argument("--threshold-v", type=float, default=DEFAULT_THRESHOLD_V)
    parser.add_argument("--freq-hz", type=float, default=DEFAULT_FREQUENCY_HZ)
    parser.add_argument("--waveform", default="sine")
    parser.add_argument("--button-id", type=int, default=1)
    parser.add_argument("--buttons", type=int, nargs="+")
    parser.add_argument("--force-n", type=float, default=0.0)
    parser.add_argument("--duration-s", type=float, default=DEFAULT_DURATION_S)
    parser.add_argument("--out", default="demo_outputs/custom_drive.wav")
    parser.add_argument("--stream-adc-stdin", action="store_true")
    args = parser.parse_args(argv)

    if args.demo:
        run_demo()
        return 0
    if args.stream_adc_stdin:
        stream_adc_stdin(args.threshold_v)
        return 0
    if args.vs_volts is None:
        parser.error("provide --demo, --stream-adc-stdin, or --vs-volts")
    sensor = decode_piezo_touch_sensor(args.vs_volts,
                                       args.press_duration_s,
                                       args.threshold_v)
    result = {"sensor": sensor}
    if sensor["accepted"]:
        result["drive"] = compile_automotive_haptic_drive(
            frequency_hz=args.freq_hz, waveform=args.waveform,
            duration_s=args.duration_s, button_id=args.button_id,
            buttons=args.buttons, output_path=args.out,
            force_n=args.force_n if args.force_n else sensor["force_n"])
    print(json.dumps(result, indent=2, sort_keys=True))
    return 0


if __name__ == "__main__":
    sys.exit(main())
