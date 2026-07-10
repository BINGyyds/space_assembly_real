#!/usr/bin/env python3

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

    def test_candidate_roots_include_host_mounted_nested_output_directory(self):
        expected = ANALYZER.script_repo_root() / "output" / "output" / "trajectory_tracking"
        self.assertIn(expected, ANALYZER.candidate_output_roots())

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
    def test_write_plots_generates_one_double_column_high_resolution_png(self):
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
            ANALYZER.write_plots(desired, actual, error, analysis_dir)

            png_files = sorted(analysis_dir.glob("*.png"))
            self.assertEqual([path.name for path in png_files], ["trajectory_tracking_overview.png"])
            width, height = png_dimensions(png_files[0])
            self.assertGreaterEqual(width, 4200)
            self.assertGreaterEqual(height, 2800)


if __name__ == "__main__":
    unittest.main()
