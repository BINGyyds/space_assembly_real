#!/usr/bin/env python3
"""Read-only preflight for an existing contact_field_python environment.

No package installation, network calls, ROS node/master connection, publishers,
or robot commands. Run using the Python executable intended for the worker.
Exit 0 means all requested checks passed; 1 means a preflight check failed.
"""
import argparse
import contextlib
import importlib
import importlib.util
import json
import os
from pathlib import Path
import sys

for _name in ('BLIS_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS'):
    os.environ[_name] = '1'
os.environ['PYTHONDONTWRITEBYTECODE'] = '1'
sys.dont_write_bytecode = True

EXPECTED = {'numpy': '2.2.6', 'scipy': '1.15.2'}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--without-ros', action='store_true',
                        help='Check the numerical/model environment only; skip ROS imports explicitly.')
    parser.add_argument('--manifold', type=Path,
                        help='Validate this CSV instead of the repository lib/offline_data.csv.')
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    package = root / 'src/space_assembly_estimation'
    runtime = package / 'lib/contact_field_runtime'
    manifold = (args.manifold if args.manifold is not None else package / 'lib/offline_data.csv').resolve()
    checks = []

    def record(name, passed, **details):
        checks.append(dict(check=name, passed=bool(passed), **details))

    record('python', sys.version_info >= (3, 10), executable=sys.executable,
           current='.'.join(str(v) for v in sys.version_info[:3]), required='>=3.10 for the validated numerical environment')
    imports_ok = True
    versions_match = True
    for name, expected in EXPECTED.items():
        try:
            module = importlib.import_module(name)
            current = str(module.__version__)
            versions_match = versions_match and current == expected
            record(name, current == expected, current=current, validated=expected,
                   version_difference=current != expected,
                   note='A different version is reported as an unvalidated environment, not automatically upgraded.')
        except Exception as exc:
            imports_ok = False
            record(name, False, validated=expected, error=type(exc).__name__ + ': ' + str(exc))

    if args.without_ros:
        record('ros_imports', True, skipped=True, reason='--without-ros: numerical/model check only')
    else:
        try:
            # Keep the chosen NumPy/SciPy environment first. Noetic provides
            # pure-Python helpers such as rospkg in this system directory.
            # Appending only after numerical imports avoids shadowing them.
            ros_helpers = Path('/usr/lib/python3/dist-packages')
            if ros_helpers.is_dir() and str(ros_helpers) not in sys.path:
                sys.path.append(str(ros_helpers))
            rospy = importlib.import_module('rospy')
            srv = importlib.import_module('space_assembly_estimation.srv')
            register = getattr(srv, 'RegisterContactField')
            anchor = getattr(srv, 'EvaluateCaptureAnchor')
            required = [
                (register._response_class, 'observation_token'),
                (register._request_class, 'operation'),
                (register._response_class, 'operation'),
                (register._response_class, 'solver_version'),
                (register._response_class, 'registration_dof'),
                (register._response_class, 'initial_guesses'),
                (anchor._request_class, 'registration_request_id'),
                (anchor._request_class, 'observation_token'),
                (anchor._request_class, 'applied_target_row_major'),
                (anchor._response_class, 'information_target6_row_major'),
                (anchor._response_class, 'information_target_row_major'),
                (anchor._response_class, 'information_source'),
            ]
            for message, field in required:
                if field not in message.__slots__:
                    raise RuntimeError('Generated service schema is stale: ' + message.__name__ + '.' + field)
            for message, field in ((register._response_class, 'pcf_estimate_row_major'),
                                   (anchor._request_class, 'pcf_target_row_major')):
                if field in message.__slots__:
                    raise RuntimeError('Retired service fields remain; rebuild the catkin workspace and source devel/setup.bash')
            record('ros_imports', True, skipped=False, rospy=str(Path(rospy.__file__).resolve()),
                   generated_services=str(Path(srv.__file__).resolve()),
                   master_contacted=False, node_initialized=False)
        except Exception as exc:
            record('ros_imports', False, skipped=False,
                   error=type(exc).__name__ + ': ' + str(exc),
                   hint='Use an existing Python environment with ROS Python packages and source the built workspace.')

    # Never run numerical model validation on an interpreter/dependency stack
    # that has already failed the frozen-version check.
    if sys.version_info >= (3, 10) and imports_ok and versions_match:
        try:
            path = runtime / 'bridge.py'
            if not path.is_file() or not (runtime / 'model_manifest.json').is_file():
                raise FileNotFoundError('Repository-local frozen runtime is missing: ' + str(runtime))
            sys.path.insert(0, str(runtime))
            spec = importlib.util.spec_from_file_location('preflight_contact_field_bridge', path)
            bridge = importlib.util.module_from_spec(spec)
            sys.modules[spec.name] = bridge
            with contextlib.redirect_stdout(sys.stderr):
                spec.loader.exec_module(bridge)
                solver = bridge.FrozenHardwareRegistration()
                match = bridge.verify_runtime_manifold_csv(manifold, solver.manifold)
            record('frozen_model_and_manifold', True, runtime=str(runtime), manifold=str(manifold),
                   model_id=bridge.MODEL_ID, solver_version=solver.metadata['solver_version'],
                   registration_dof=solver.metadata['registration_dof'],
                   initial_guesses=solver.metadata['initial_guesses'],
                   runtime_k=60, points=match['points'],
                   maximum_matrix_difference=match['maximum_matrix_difference'])
        except Exception as exc:
            record('frozen_model_and_manifold', False, runtime=str(runtime), manifold=str(manifold),
                   error=type(exc).__name__ + ': ' + str(exc))
    else:
        record('frozen_model_and_manifold', False, skipped=True,
               reason='Requires the validated Python/NumPy/SciPy environment first.')

    passed = all(item['passed'] for item in checks)
    output = dict(passed=passed, mode='numerical_only' if args.without_ros else 'numerical_and_ros_imports',
        contact_field_python=sys.executable, checks=checks,
        robot_connected=False, ros_master_contacted=False, files_written=False,
        meaning='Environment, generated services and frozen-reference preflight only; no robot connection.')
    print(json.dumps(output, indent=2, allow_nan=False))
    return 0 if passed else 1


if __name__ == '__main__':
    sys.exit(main())
