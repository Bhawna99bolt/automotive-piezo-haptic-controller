# Copyright (c) 2026 Bhawna Ahirwar
# Licensed under the MIT License. See LICENSE file in the project root.
"""Unit tests for automotive_piezo_haptic_controller."""
import json
import math
import os
import struct
import unittest
import wave

import automotive_piezo_haptic_controller as controller


class SensorDecodeTests(unittest.TestCase):
    def test_noise_below_default_threshold_is_rejected(self):
        result = controller.decode_piezo_touch_sensor(0.25)
        self.assertFalse(result["accepted"])
        self.assertEqual(result["gesture"], "noise_rejected")
        self.assertEqual(result["force_n"], 0.0)

    def test_exact_threshold_is_accepted(self):
        result = controller.decode_piezo_touch_sensor(0.5)
        self.assertTrue(result["accepted"])

    def test_quick_medium_long_classification(self):
        self.assertEqual(controller.decode_piezo_touch_sensor(
            0.8, 0.1)["gesture"], "quick_press_0.2s")
        self.assertEqual(controller.decode_piezo_touch_sensor(
            0.8, 0.3)["gesture"], "medium_press_0.5s")
        self.assertEqual(controller.decode_piezo_touch_sensor(
            0.8, 0.8)["gesture"], "long_press_1.0s")

    def test_optional_sensitive_threshold(self):
        result = controller.decode_piezo_touch_sensor(
            0.35, threshold_v=controller.QUICK_THRESHOLD_V)
        self.assertTrue(result["accepted"])

    def test_equations_match_specification(self):
        vs = 0.85
        r_ca = (150.0 * vs) / (1.0 - vs / 1000.0)
        expected = 67.4 * (r_ca ** -0.784)
        result = controller.decode_piezo_touch_sensor(vs)
        self.assertAlmostEqual(result["r_ca_ohms"], r_ca)
        self.assertAlmostEqual(result["force_n"], expected)

    def test_invalid_sensor_values(self):
        for value in (-0.1, 1000.0, float("nan"), float("inf")):
            with self.assertRaises(ValueError):
                controller.decode_piezo_touch_sensor(value)

    def test_negative_duration_rejected(self):
        with self.assertRaises(ValueError):
            controller.decode_piezo_touch_sensor(0.8, -0.1)


class AdaptiveFieldTests(unittest.TestCase):
    def test_field_is_within_safe_bounds(self):
        result = controller.compute_adaptive_drive_field(4.0)
        self.assertGreaterEqual(result["electric_field_v_per_um"], 10.0)
        self.assertLessEqual(result["electric_field_v_per_um"], 30.0)

    def test_voltage_uses_single_parallel_layer_thickness(self):
        result = controller.compute_adaptive_drive_field(2.0)
        self.assertAlmostEqual(
            result["drive_voltage_v_per_layer"],
            result["electric_field_v_per_um"] * 28.0)

    def test_force_increases_required_field(self):
        low = controller.compute_adaptive_drive_field(0.0)
        high = controller.compute_adaptive_drive_field(5.0)
        self.assertGreaterEqual(high["electric_field_v_per_um"],
                                low["electric_field_v_per_um"])

    def test_force_is_capped_at_twelve_newtons(self):
        a = controller.compute_adaptive_drive_field(12.0)
        b = controller.compute_adaptive_drive_field(50.0)
        self.assertAlmostEqual(a["load_factor"], b["load_factor"])

    def test_baseline_floor_is_added_to_loaded_displacement(self):
        result = controller.compute_adaptive_drive_field(0.0, baseline_floor_um=0.5)
        self.assertGreater(result["d_loaded_um"], 2.0)
        self.assertEqual(result["baseline_floor_um"], 0.5)

    def test_invalid_force_and_calibration(self):
        with self.assertRaises(ValueError):
            controller.compute_adaptive_drive_field(-1.0)
        with self.assertRaises(ValueError):
            controller.compute_adaptive_drive_field(1.0, 0.0)

    def test_unachievable_target_is_reported_not_hidden(self):
        result = controller.compute_adaptive_drive_field(
            12.0, calibration_um_per_v_per_um=0.01)
        self.assertFalse(result["target_achievable"])
        self.assertEqual(result["electric_field_v_per_um"], 30.0)


class WaveformCompilerTests(unittest.TestCase):
    def test_wav_is_mono_16_bit_16khz(self):
        temp = os.path.join(os.getcwd(), "_test_outputs")
        os.makedirs(temp, exist_ok=True)
        path = os.path.join(temp, "nested", "drive.wav")
        result = controller.compile_automotive_haptic_drive(
            output_path=path)
        self.assertTrue(os.path.isfile(path))
        with wave.open(path, "rb") as wav_file:
            self.assertEqual(wav_file.getnchannels(), 1)
            self.assertEqual(wav_file.getsampwidth(), 2)
            self.assertEqual(wav_file.getframerate(), 16000)
            self.assertEqual(wav_file.getnframes(), result["sample_count"])

    def test_triangle_is_replaced_by_sine(self):
        temp = os.path.join(os.getcwd(), "_test_outputs")
        os.makedirs(temp, exist_ok=True)
        result = controller.compile_automotive_haptic_drive(
            waveform="triangle",
            output_path=os.path.join(temp, "drive.wav"))
        self.assertTrue(result["waveform_rejected"])
        self.assertEqual(result["waveform"], "sine")
        self.assertEqual(result["frequency_hz"], 300.0)

    def test_square_is_replaced_by_sine(self):
        temp = os.path.join(os.getcwd(), "_test_outputs")
        os.makedirs(temp, exist_ok=True)
        result = controller.compile_automotive_haptic_drive(
            waveform="square",
            output_path=os.path.join(temp, "drive.wav"))
        self.assertTrue(result["waveform_rejected"])

    def test_sine_frequency_bounds(self):
        temp = os.path.join(os.getcwd(), "_test_outputs")
        os.makedirs(temp, exist_ok=True)
        with self.assertRaises(ValueError):
            controller.compile_automotive_haptic_drive(
                frequency_hz=50, output_path=os.path.join(temp, "x.wav"))

    def test_sweep_compiles(self):
        temp = os.path.join(os.getcwd(), "_test_outputs")
        os.makedirs(temp, exist_ok=True)
        result = controller.compile_automotive_haptic_drive(
            waveform="sweep", output_path=os.path.join(temp, "s.wav"))
        self.assertEqual(result["waveform"], "sweep")
        self.assertEqual(result["sample_count"], 3200)

    def test_multibutton_schedule_is_staggered(self):
        temp = os.path.join(os.getcwd(), "_test_outputs")
        os.makedirs(temp, exist_ok=True)
        result = controller.compile_automotive_haptic_drive(
            buttons=[1, 2, 5],
            output_path=os.path.join(temp, "multi.wav"))
        offsets = [x["stagger_us"] for x in result["button_schedule"]]
        self.assertEqual(offsets, [0, 500, 2000])
        self.assertTrue(result["cross_talk_staggered"])

    def test_invalid_buttons_rejected(self):
        temp = os.path.join(os.getcwd(), "_test_outputs")
        os.makedirs(temp, exist_ok=True)
        for buttons in ([0], [6], [1, 1], []):
            with self.subTest(buttons=buttons):
                with self.assertRaises(ValueError):
                    controller.compile_automotive_haptic_drive(
                        buttons=buttons,
                        output_path=os.path.join(temp, "x.wav"))

    def test_bad_amplitude_and_duration_rejected(self):
        temp = os.path.join(os.getcwd(), "_test_outputs")
        os.makedirs(temp, exist_ok=True)
        with self.assertRaises(ValueError):
            controller.compile_automotive_haptic_drive(
                amplitude=0, output_path=os.path.join(temp, "x.wav"))
        with self.assertRaises(ValueError):
            controller.compile_automotive_haptic_drive(
                duration_s=0, output_path=os.path.join(temp, "x.wav"))

    def test_output_samples_are_signed_pcm(self):
        temp = os.path.join(os.getcwd(), "_test_outputs")
        os.makedirs(temp, exist_ok=True)
        path = os.path.join(temp, "drive.wav")
        controller.compile_automotive_haptic_drive(output_path=path)
        with wave.open(path, "rb") as wav_file:
            payload = wav_file.readframes(wav_file.getnframes())
        values = struct.unpack("<{}h".format(len(payload) // 2), payload)
        self.assertTrue(all(-32768 <= x <= 32767 for x in values))


class CliAndDemoTests(unittest.TestCase):
    def test_demo_creates_five_case_outputs_except_rejected_noise(self):
        temp = os.path.join(os.getcwd(), "_test_outputs")
        os.makedirs(temp, exist_ok=True)
        results = controller.run_demo(temp)
        self.assertEqual(len(results), 5)
        self.assertFalse(results[2].get("sensor", {}).get("accepted"))
        self.assertTrue(os.path.isfile(os.path.join(temp, "case_1.wav")))
        self.assertFalse(os.path.exists(os.path.join(temp, "case_3.wav")))

    def test_cli_custom_drive(self):
        temp = os.path.join(os.getcwd(), "_test_outputs")
        os.makedirs(temp, exist_ok=True)
        path = os.path.join(temp, "custom.wav")
        code = controller.main([
            "--vs-volts", "0.9", "--freq-hz", "300",
            "--waveform", "sine", "--button-id", "1", "--out", path])
        self.assertEqual(code, 0)
        self.assertTrue(os.path.isfile(path))


if __name__ == "__main__":
    unittest.main()
