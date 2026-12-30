#!/usr/bin/env python3
"""Regression checks for recorded dual-IMU acceleration ranges."""
import csv
import json
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

TOOLS = Path(__file__).resolve().parents[2] / 'tools'
sys.path.insert(0, str(TOOLS))
import validate_dual_imu_capture as capture
import analyze_dual_imu_bias as bias
import analyze_dual_imu_thermal as thermal


class CaptureRangeTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.run = Path(self.tmp.name)

    def make_capture(self, range_g, encoded_range=None):
        encoded_range = range_g if encoded_range is None else encoded_range
        summary = {'icm_configuration': {'accel_range_g': range_g},
                   'bmi_configuration': {'accel_range_g': range_g}}
        fields = ['host_start_ns', 'host_end_ns', 'valid', 'saturated', 'sensor_time',
                  'ax_raw', 'ay_raw', 'az_raw', 'gx_raw', 'gy_raw', 'gz_raw',
                  'ax_g', 'ay_g', 'az_g', 'gx_dps', 'gy_dps', 'gz_dps', 'temp_c',
                  'gyro_bias_applied', 'gx_corrected_dps', 'gy_corrected_dps', 'gz_corrected_dps']
        value = 4096 / (32768 / encoded_range)
        for name in ('icm42688', 'bmi270'):
            with (self.run / (name + '.csv')).open('w', newline='') as stream:
                writer = csv.DictWriter(stream, fieldnames=fields)
                writer.writeheader()
                for i in range(100):
                    start = 1_000_000_000 + i * 8_000_000
                    writer.writerow(dict(zip(fields, [start, start + 1000, 1, 0, i + 1,
                        4096, 0, 0, 0, 0, 0, value, 0, 0, 0, 0, 0, 25,
                        0, 0, 0, 0])))
            summary[name] = {'samples': 100, 'mean': [value, 0, 0, 0, 0, 0, 25],
                             'stddev': [0] * 7,
                             'gyro_correction': {'applied': False, 'bias_dps': [0] * 3,
                                                 'mean_dps': [0] * 3, 'stddev_dps': [0] * 3}}
        return summary

    def test_recorded_ranges_and_phase_parent(self):
        for range_g in (4, 16):
            with self.subTest(range_g=range_g):
                summary = self.make_capture(range_g)
                phase = {name: summary[name] for name in ('icm42688', 'bmi270')}
                self.assertTrue(capture.validate_streams(self.run, summary, True)['validated'])
                self.assertTrue(capture.validate_streams(self.run, phase, True, summary)['validated'])
                with self.assertRaises(ValueError):
                    capture.validate_streams(self.run, phase, True)
                for name in phase:
                    with mock.patch.object(thermal, 'block_stats', side_effect=RuntimeError('reached blocks')):
                        with self.assertRaisesRegex(RuntimeError, 'reached blocks'):
                            thermal.analyze_sensor(self.run, name, summary, 1_000_000_000, 0.8)

    def test_wrong_conversion_rejected_for_both_sensors(self):
        for expected, encoded in ((4, 16), (16, 4)):
            summary = self.make_capture(expected, encoded)
            with self.assertRaisesRegex(ValueError, 'conversion mismatch'):
                capture.validate_streams(self.run, summary, True)
            for name in ('icm42688', 'bmi270'):
                with self.assertRaises(AssertionError):
                    thermal.analyze_sensor(self.run, name, summary, 1_000_000_000, 0.8)

    def test_bad_second_stream_cannot_pass(self):
        summary = self.make_capture(16)
        path = self.run / 'bmi270.csv'
        with path.open(newline='') as stream:
            reader = csv.DictReader(stream)
            fields = reader.fieldnames
            rows = list(reader)
        for row in rows:
            row['ax_g'] = str(float(row['ax_g']) / 4)
        with path.open('w', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=fields)
            writer.writeheader()
            writer.writerows(rows)
        with self.assertRaisesRegex(ValueError, 'bmi270: conversion mismatch'):
            capture.validate_streams(self.run, summary, True)

    def test_missing_invalid_and_disagreeing_ranges_rejected(self):
        for invalid in (None, 0, -4, 3, '4', True, float('nan')):
            summary = self.make_capture(4)
            summary['icm_configuration']['accel_range_g'] = invalid
            for function in (capture.acceleration_scales, thermal.acceleration_scales):
                with self.subTest(value=invalid, function=function.__module__):
                    with self.assertRaises(ValueError):
                        function(summary)
        summary = self.make_capture(4)
        del summary['bmi_configuration']
        for function in (capture.acceleration_scales, thermal.acceleration_scales):
            with self.assertRaises(ValueError):
                function(summary)
        summary['bmi_configuration'] = {'accel_range_g': 16}
        for function in (capture.acceleration_scales, thermal.acceleration_scales):
            with self.assertRaises(ValueError):
                function(summary)

    def test_bias_analysis_passes_parent_configuration_to_phases(self):
        summary = self.make_capture(16)
        phase = {name: summary[name] for name in ('icm42688', 'bmi270')}
        summary.update({'stationary_confirmed': True, 'elapsed_seconds': 1,
                        'calibration_profile': {}, 'phases': {'warmup': phase, 'calibration': phase}})
        (self.run / 'summary.json').write_text(json.dumps(summary))
        (self.run / 'calibration.json').write_text('{}')
        with mock.patch.object(bias, 'validate', return_value={}), \
             mock.patch.object(bias, 'validate_streams', return_value={}) as validate_phase:
            with self.assertRaises(ValueError):
                bias.analyze(self.run, {}, {})
        self.assertEqual(validate_phase.call_count, 2)
        for call in validate_phase.call_args_list:
            self.assertEqual(call.args[3], summary)


if __name__ == '__main__':
    unittest.main()
