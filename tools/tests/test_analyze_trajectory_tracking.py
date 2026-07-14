#!/usr/bin/env python3

import csv
import contextlib
import io
import importlib.util
import math
import struct
import tempfile
import unittest
from pathlib import Path


SCRIPT_PATH = Path(__file__).resolve().parents[1] / "analyze_trajectory_tracking.py"
SPEC = importlib.util.spec_from_file_location("analyze_trajectory_tracking", SCRIPT_PATH)
ANALYZER = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(ANALYZER)


def pose_row(t, x=0.0, y=0.0, z=0.0, roll=0.0, pitch=0.0, yaw=0.0):
    return {
        "t": t,
        "x": x,
        "y": y,
        "z": z,
        "roll": roll,
        "pitch": pitch,
        "yaw": yaw,
    }


def joint_row(t):
    row = {"t": t}
    for index in range(1, 8):
        row[f"q{index}"] = float(index)
        row[f"dq{index}"] = float(10 + index)
        row[f"tau_commanded_{index}"] = float(20 + index)
        row[f"tau_measured_{index}"] = float(30 + index)
    return row


def write_joint_csv(path, rows):
    write_csv(path, ANALYZER.JOINT_STATE_TORQUE_FIELDS, rows)


def write_csv(path, fieldnames, rows):
    with path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)


def write_pose_csv(path, rows):
    write_csv(path, ("t",) + ANALYZER.FIELDS, rows)


def png_dimensions(path):
    with path.open("rb") as stream:
        signature = stream.read(8)
        if signature != b"\x89PNG\r\n\x1a\n":
            raise ValueError(f"not a PNG file: {path}")
        length = struct.unpack(">I", stream.read(4))[0]
        chunk_type = stream.read(4)
        if chunk_type != b"IHDR" or length < 8:
            raise ValueError(f"missing PNG IHDR: {path}")
        return struct.unpack(">II", stream.read(8))


class TrajectoryAnalysisTest(unittest.TestCase):
    def test_paper_figure_uses_double_column_width_and_600_dpi(self):
        self.assertEqual(ANALYZER.PLOT_DPI, 600)
        self.assertEqual(ANALYZER.FIGURE_SIZE_IN, (7.16, 4.9))

    def test_prepare_plot_data_uses_common_initial_reference_and_unwraps_angles(self):
        self.assertTrue(
            hasattr(ANALYZER, "prepare_plot_data"),
            "prepare_plot_data() must expose the plotting data semantics",
        )

        desired = [
            pose_row(0.0, x=1.0, yaw=math.radians(179.0)),
            pose_row(0.01, x=1.01, yaw=math.radians(-179.0)),
        ]
        actual = [
            pose_row(0.0, x=1.002, yaw=math.radians(178.0)),
            pose_row(0.01, x=1.009, yaw=math.radians(-178.0)),
        ]
        error = [
            pose_row(0.0, x=-0.002, yaw=math.radians(1.0)),
            pose_row(0.01, x=0.001, yaw=math.radians(-1.0)),
        ]

        plot_data = ANALYZER.prepare_plot_data(desired, actual, error)

        self.assertEqual(plot_data["time"], [0.0, 0.01])
        for actual_value, expected_value in zip(plot_data["desired_position_mm"]["x"], [0.0, 10.0]):
            self.assertAlmostEqual(actual_value, expected_value, places=9)
        for actual_value, expected_value in zip(plot_data["actual_position_mm"]["x"], [2.0, 9.0]):
            self.assertAlmostEqual(actual_value, expected_value, places=9)
        self.assertAlmostEqual(plot_data["desired_orientation_deg"]["yaw"][1], 2.0, places=9)
        self.assertAlmostEqual(plot_data["actual_orientation_deg"]["yaw"][0], -1.0, places=9)
        self.assertAlmostEqual(plot_data["actual_orientation_deg"]["yaw"][1], 3.0, places=9)
        for actual_value, expected_value in zip(plot_data["position_error_mm"]["x"], [-2.0, 1.0]):
            self.assertAlmostEqual(actual_value, expected_value, places=9)

    def test_prepare_plot_data_aligns_equivalent_actual_angle_branch(self):
        self.assertTrue(hasattr(ANALYZER, "prepare_plot_data"))
        desired = [pose_row(0.0, yaw=math.radians(179.0))]
        actual = [pose_row(0.0, yaw=math.radians(-179.0))]
        error = [pose_row(0.0, yaw=math.radians(-2.0))]

        plot_data = ANALYZER.prepare_plot_data(desired, actual, error)

        self.assertAlmostEqual(plot_data["actual_orientation_deg"]["yaw"][0], 2.0, places=9)

    def test_orientation_norm_and_rms_use_so3_minimum_rotation_angle(self):
        desired = [pose_row(0.0, roll=math.pi / 2.0, pitch=math.pi / 2.0)]
        actual = [pose_row(0.0)]
        error = [pose_row(0.0, roll=math.pi / 2.0, pitch=math.pi / 2.0)]

        plot_data = ANALYZER.prepare_plot_data(desired, actual, error)
        summary = ANALYZER.summarize(desired, actual, error)

        expected_angle = 2.0 * math.pi / 3.0
        self.assertAlmostEqual(
            plot_data["orientation_error_norm_deg"][0],
            math.degrees(expected_angle),
            places=9,
        )
        self.assertAlmostEqual(summary["orientation_error_rms_rad"], expected_angle, places=9)
        self.assertAlmostEqual(summary["orientation_error_max_rad"], expected_angle, places=9)
        self.assertAlmostEqual(plot_data["orientation_error_deg"]["roll"][0], 90.0, places=9)
        self.assertAlmostEqual(plot_data["orientation_error_deg"]["pitch"][0], 90.0, places=9)

    def test_candidate_roots_include_host_mounted_nested_output_directory(self):
        expected = ANALYZER.script_repo_root() / "output" / "output" / "trajectory_tracking"
        self.assertIn(expected, ANALYZER.candidate_output_roots())

    def test_read_joint_state_torque_csv_reads_all_joint_data_fields(self):
        with tempfile.TemporaryDirectory() as temporary_directory:
            csv_path = Path(temporary_directory) / "joint_state_torque.csv"
            write_joint_csv(csv_path, [joint_row(0.25)])

            rows = ANALYZER.read_joint_state_torque_csv(csv_path)

        self.assertEqual(rows[0]["q7"], 7.0)
        self.assertEqual(rows[0]["tau_commanded_1"], 21.0)
        self.assertEqual(rows[0]["tau_measured_7"], 37.0)

    def test_read_joint_state_torque_csv_rejects_nonexact_headers(self):
        valid_fields = ANALYZER.JOINT_STATE_TORQUE_FIELDS
        cases = {
            "missing": valid_fields[:-1],
            "extra": valid_fields + ("unexpected",),
            "duplicate": valid_fields + ("q7",),
            "reordered": (valid_fields[1], valid_fields[0]) + valid_fields[2:],
        }

        with tempfile.TemporaryDirectory() as temporary_directory:
            temporary_path = Path(temporary_directory)
            for case_name, fieldnames in cases.items():
                with self.subTest(case=case_name):
                    csv_path = temporary_path / f"{case_name}.csv"
                    row = joint_row(0.25)
                    if case_name == "extra":
                        row["unexpected"] = 1.0
                    with csv_path.open("w", newline="") as stream:
                        writer = csv.writer(stream)
                        writer.writerow(fieldnames)
                        writer.writerow([row[field] for field in fieldnames])

                    with self.assertRaises(ValueError):
                        ANALYZER.read_joint_state_torque_csv(csv_path)

    def test_read_joint_state_torque_csv_rejects_empty_data(self):
        with tempfile.TemporaryDirectory() as temporary_directory:
            csv_path = Path(temporary_directory) / "empty.csv"
            write_joint_csv(csv_path, [])

            with self.assertRaises(ValueError):
                ANALYZER.read_joint_state_torque_csv(csv_path)

    def test_read_joint_state_torque_csv_rejects_non_float_values(self):
        with tempfile.TemporaryDirectory() as temporary_directory:
            csv_path = Path(temporary_directory) / "invalid-value.csv"
            row = joint_row(0.25)
            row["dq3"] = "not-a-float"
            write_joint_csv(csv_path, [row])

            with self.assertRaises(ValueError):
                ANALYZER.read_joint_state_torque_csv(csv_path)

    def test_read_joint_state_torque_csv_rejects_nonexact_data_row_widths(self):
        fields = ANALYZER.JOINT_STATE_TORQUE_FIELDS
        values = [joint_row(0.25)[field] for field in fields]
        cases = {
            "extra": values + [38.0],
            "missing": values[:-1],
        }

        with tempfile.TemporaryDirectory() as temporary_directory:
            temporary_path = Path(temporary_directory)
            for case_name, row_values in cases.items():
                with self.subTest(case=case_name):
                    csv_path = temporary_path / f"{case_name}-row.csv"
                    with csv_path.open("w", newline="") as stream:
                        writer = csv.writer(stream)
                        writer.writerow(fields)
                        writer.writerow(row_values)

                    with self.assertRaisesRegex(
                        ValueError,
                        rf"row 2 has {len(row_values)} columns; expected {len(fields)}",
                    ):
                        ANALYZER.read_joint_state_torque_csv(csv_path)

    @unittest.skipUnless(importlib.util.find_spec("matplotlib"), "matplotlib is not installed")
    def test_overview_legends_are_anchored_above_plot_area(self):
        self.assertTrue(
            hasattr(ANALYZER, "create_tracking_overview_figure"),
            "the overview figure must expose its layout for visual regression checks",
        )
        desired = [pose_row(0.0), pose_row(0.01, x=0.001, pitch=0.01)]
        actual = [pose_row(0.0), pose_row(0.01, x=0.0008, pitch=0.008)]
        error = [pose_row(0.0), pose_row(0.01, x=0.0002, pitch=0.002)]
        plot_data = ANALYZER.prepare_plot_data(desired, actual, error)
        plt = ANALYZER.load_matplotlib()

        figure, axes = ANALYZER.create_tracking_overview_figure(plt, plot_data)
        figure.canvas.draw()

        for axis in axes.flat:
            legend_anchor = axis.get_legend().get_bbox_to_anchor()
            axis_bounds = axis.get_window_extent()
            self.assertGreaterEqual(legend_anchor.y0, axis_bounds.y1)
        for axis in axes[1]:
            self.assertTrue(axis.get_legend().get_title().get_text().startswith("RMS"))
            self.assertFalse(any(text.get_text().startswith("RMS") for text in axis.texts))
        plt.close(figure)

    @unittest.skipUnless(importlib.util.find_spec("matplotlib"), "matplotlib is not installed")
    def test_write_plots_generates_one_double_column_high_resolution_png_without_joint_rows(self):
        desired = [
            pose_row(0.0),
            pose_row(0.01, x=0.001, pitch=math.radians(0.2)),
            pose_row(0.02, x=0.002, pitch=math.radians(0.4)),
        ]
        actual = [
            pose_row(0.0, x=-0.0001),
            pose_row(0.01, x=0.0008, pitch=math.radians(0.15)),
            pose_row(0.02, x=0.0018, pitch=math.radians(0.35)),
        ]
        error = [
            pose_row(0.0, x=0.0001),
            pose_row(0.01, x=0.0002, pitch=math.radians(0.05)),
            pose_row(0.02, x=0.0002, pitch=math.radians(0.05)),
        ]

        with tempfile.TemporaryDirectory() as temporary_directory:
            analysis_dir = Path(temporary_directory)
            ANALYZER.write_plots(desired, actual, error, None, analysis_dir)

            png_files = sorted(analysis_dir.glob("*.png"))
            self.assertEqual([path.name for path in png_files], ["trajectory_tracking_overview.png"])
            width, height = png_dimensions(png_files[0])
            self.assertGreaterEqual(width, 4200)
            self.assertGreaterEqual(height, 2800)

    @unittest.skipUnless(importlib.util.find_spec("matplotlib"), "matplotlib is not installed")
    def test_write_plots_generates_joint_figure_when_joint_rows_are_provided(self):
        desired = [pose_row(0.0), pose_row(0.01, x=0.001)]
        actual = [pose_row(0.0), pose_row(0.01, x=0.0008)]
        error = [pose_row(0.0), pose_row(0.01, x=0.0002)]
        joint_rows = [joint_row(0.0), joint_row(0.01)]

        with tempfile.TemporaryDirectory() as temporary_directory:
            analysis_dir = Path(temporary_directory)
            ANALYZER.write_plots(desired, actual, error, joint_rows, analysis_dir)

            self.assertEqual(
                sorted(path.name for path in analysis_dir.glob("*.png")),
                ["trajectory_tracking_joints.png", "trajectory_tracking_overview.png"],
            )

    @unittest.skipUnless(importlib.util.find_spec("matplotlib"), "matplotlib is not installed")
    def test_joint_figure_uses_fixed_joint_colors_line_styles_and_nonoverlapping_legends(self):
        plt = ANALYZER.load_matplotlib()
        figure, axes = ANALYZER.create_joint_state_torque_figure(
            plt,
            [joint_row(0.0), joint_row(0.01)],
        )
        figure.canvas.draw()

        self.assertEqual(len(axes), 3)
        for axis in axes[:2]:
            self.assertEqual([line.get_color() for line in axis.lines], list(ANALYZER.JOINT_COLORS))
            self.assertTrue(all(line.get_linestyle() == "-" for line in axis.lines))

        torque_axis = axes[2]
        self.assertEqual(
            [line.get_color() for line in torque_axis.lines[::2]],
            list(ANALYZER.JOINT_COLORS),
        )
        self.assertEqual(
            [line.get_color() for line in torque_axis.lines[1::2]],
            list(ANALYZER.JOINT_COLORS),
        )
        self.assertTrue(all(line.get_linestyle() == "-" for line in torque_axis.lines[::2]))
        self.assertTrue(all(line.get_linestyle() == "--" for line in torque_axis.lines[1::2]))

        renderer = figure.canvas.get_renderer()
        for axis in axes:
            legend_bounds = axis.get_legend().get_window_extent(renderer)
            axis_bounds = axis.get_window_extent(renderer)
            self.assertFalse(legend_bounds.overlaps(axis_bounds))
        plt.close(figure)

    @unittest.skipUnless(importlib.util.find_spec("matplotlib"), "matplotlib is not installed")
    def test_main_old_run_without_joint_csv_is_silent_and_writes_only_overview(self):
        rows = [pose_row(0.0), pose_row(0.01, x=0.001)]
        with tempfile.TemporaryDirectory() as temporary_directory:
            run_dir = Path(temporary_directory) / "run"
            analysis_dir = Path(temporary_directory) / "analysis"
            run_dir.mkdir()
            write_pose_csv(run_dir / "desired_trajectory.csv", rows)
            write_pose_csv(run_dir / "actual_trajectory.csv", rows)
            write_pose_csv(run_dir / "tracking_error.csv", rows)

            stdout = io.StringIO()
            stderr = io.StringIO()
            with contextlib.redirect_stdout(stdout), contextlib.redirect_stderr(stderr):
                self.assertEqual(
                    ANALYZER.main([str(run_dir), "--analysis-dir", str(analysis_dir)]),
                    0,
                )

            self.assertEqual(stderr.getvalue(), "")
            self.assertNotIn("trajectory_tracking_joints.png", stdout.getvalue())
            self.assertEqual(
                sorted(path.name for path in analysis_dir.glob("*.png")),
                ["trajectory_tracking_overview.png"],
            )


if __name__ == "__main__":
    unittest.main()
