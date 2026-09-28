#!/usr/bin/env python3
"""Pose-only frozen K60 registration and applied-target information services.

No robot publishers or controller inputs. Register returns an UNLIMITED raw
estimate. Evaluate uses the exact cached observations AFTER the C++ common
limiter supplies the actually applied target; it never reuses raw-target info.
ROS imports are deferred so the boundary can be verified without ROS.
"""
import importlib.util
import json
import math
import os
from pathlib import Path
import re
import sys
import threading
import time
import uuid

if sys.version_info < (3, 8):
    raise RuntimeError('Python >=3.8 required; the numerical deployment must include compatible NumPy and SciPy')
for _key in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS', 'BLIS_NUM_THREADS'):
    os.environ[_key] = '1'
os.environ['PYTHONDONTWRITEBYTECODE'] = '1'
sys.dont_write_bytecode = True
import numpy as np

INFORMATION_COORDINATES = 'target_local_right_x_y_z_rx_ry_rz'
INFORMATION_UNITS = 'standardized_height_squared_per_m_rad_outer_product'


def validate_identity(request, contract, expected_base_frame):
    if not re.fullmatch(r'[A-Za-z0-9_./:-]{1,96}', request.run_id):
        raise ValueError('run_id is missing or malformed')
    if (not re.fullmatch(r'[A-Za-z0-9_./:-]{1,128}', request.request_id)
            or not request.request_id.startswith(request.run_id + '/')):
        raise ValueError('request_id must be a valid ID bound to run_id')
    if request.base_frame_id != expected_base_frame:
        raise ValueError('base_frame_id differs from configured robot base')
    for key, value in contract.items():
        if getattr(request, key) != value:
            raise ValueError('contract mismatch: ' + key)


def request_to_bridge(request, contract, expected_base_frame):
    validate_identity(request, contract, expected_base_frame)
    if request.operation not in {'register_pose','cache_prior','register_cmr'}:
        raise ValueError('unsupported registration operation')
    count = int(request.observation_count)
    if not 100 <= count <= 10000 or len(request.observations_row_major) != 16 * count:
        raise ValueError('observation_count/row-major length mismatch')
    if len(request.prior_row_major) != 16:
        raise ValueError('prior must have 16 row-major values')
    # Never copy an Eigen matrix's default column-major data pointer here.
    observations = np.asarray(request.observations_row_major, dtype=float).reshape(count, 4, 4, order='C')
    prior = np.asarray(request.prior_row_major, dtype=float).reshape(4, 4, order='C')
    return {**contract, 'request_id': request.request_id,
            'observations_base_male': observations, 'prior_base_target': prior}


def response_values(request, result, bridge):
    if (result.get('status') != 'ok' or result.get('request_id') != request.request_id
            or result.get('model_id') != request.model_id or result.get('method') != 'single60'):
        raise ValueError('solver result identity/status mismatch')
    estimate = bridge.check_se3(result['estimate_base_target'], 'service estimate')
    diag = result['diagnostics']
    if (diag.get('solver_version') != bridge.SOLVER_VERSION
            or diag.get('registration_dof') != bridge.REGISTRATION_DOF
            or diag.get('initial_guesses') != bridge.INITIAL_GUESSES):
        raise ValueError('solver version/dimension/initial-guess mismatch')
    if (int(diag['observations']) != int(request.observation_count)
            or not 1 <= int(diag['iterations']) <= 20
            or not diag['numeric_result_valid'] or not diag['input_gate_passed']
            or diag['correction_limits_applied']):
        raise ValueError('invalid solver diagnostics or already-limited output')
    for name, value in [('solver_seconds', result['solver_seconds']),
                        ('processing_seconds', result['request_processing_seconds']),
                        ('final_loss', diag['final_loss'])]:
        if not math.isfinite(float(value)) or float(value) < 0:
            raise ValueError('nonfinite/negative result: ' + name)
    rank = int(diag['final_rank'])
    if not 0 <= rank <= bridge.REGISTRATION_DOF:
        raise ValueError('invalid rank')
    finite_condition = bool(diag['condition_is_finite'])
    condition = float(diag['final_condition']) if finite_condition else 0.0
    if not math.isfinite(condition) or condition < 0:
        raise ValueError('invalid finite condition diagnostic')
    return dict(
        request_id=request.request_id, operation=request.operation, run_id=request.run_id, model_id=request.model_id,
        base_frame_id=request.base_frame_id,
        success=True, error='', estimate_row_major=estimate.reshape(16, order='C').tolist(),
        solver_seconds=float(result['solver_seconds']),
        processing_seconds=float(result['request_processing_seconds']),
        observations=int(diag['observations']), iterations=int(diag['iterations']),
        solver_version=bridge.SOLVER_VERSION, registration_dof=bridge.REGISTRATION_DOF,
        initial_guesses=bridge.INITIAL_GUESSES,
        final_rank=rank, condition_is_finite=finite_condition, final_condition=condition,
        final_loss=float(diag['final_loss']),
        diagnostics_json=json.dumps(diag, allow_nan=False, separators=(',', ':')))


def load_module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


class Worker:
    def __init__(self, bridge, solver, response_type, base_frame,
                 anchor_response_type=None, information_function=None,
                 request_timeout_s=30., cache_ttl_s=60., clock=time.monotonic,
                 cmr_solver=None, shared_probe=None, shared_variant=""):
        if not math.isfinite(request_timeout_s) or not 1 <= request_timeout_s <= 60:
            raise ValueError('request_timeout_s must lie in [1,60]')
        if not math.isfinite(cache_ttl_s) or cache_ttl_s <= 0:
            raise ValueError('positive finite cache_ttl_s required')
        self.bridge, self.solver, self.response_type = bridge, solver, response_type
        self.base_frame, self.anchor_response_type = base_frame, anchor_response_type
        self.information_function = information_function
        self.request_timeout_s, self.cache_ttl_s = request_timeout_s, cache_ttl_s
        self.clock = clock
        self.lock = threading.Lock()
        self.cache = None
        self.cmr_solver = cmr_solver
        self.shared_probe, self.shared_variant = shared_probe, shared_variant
        self.seen_registration_ids = set()
        self.seen_anchor_ids = set()

    def failure(self, request, exc, anchor=False):
        values = dict(request_id=getattr(request, 'request_id', ''),
            run_id=getattr(request, 'run_id', ''), model_id=getattr(request, 'model_id', ''),
            base_frame_id=getattr(request, 'base_frame_id', ''), success=False,
            error=type(exc).__name__ + ': ' + str(exc))
        if anchor:
            values.update(registration_request_id=getattr(request, 'registration_request_id', ''),
                observation_token=getattr(request, 'observation_token', ''),
                applied_target_row_major=[0.]*16, information_target6_row_major=[0.]*36,
                information_coordinates=INFORMATION_COORDINATES, information_units=INFORMATION_UNITS)
            return self.anchor_response_type(**values)
        values.update(operation=getattr(request,'operation',''), observation_token='', estimate_row_major=[0.]*16)
        return self.response_type(**values)

    def shared_values(self, request, pose_request):
        context = self.shared_probe
        if context.mode == 'collect':
            if request.operation != 'register_pose' or self.shared_variant != 'pcf_compliance':
                raise ValueError('collection must use PCF without capture')
            result = self.solver.process(pose_request)
            pcf = response_values(request, result, self.bridge)
            started = self.clock()
            cmr_target, history = self.cmr_solver(pose_request['observations_base_male'], pose_request['prior_base_target'])
            cmr_seconds = self.clock() - started
            cmr_target = self.bridge.check_se3(cmr_target, 'shared CMR target')
            if not history or len(history) > 100:
                raise ValueError('invalid CMR iteration history')
            cmr = dict(pcf, estimate_row_major=cmr_target.reshape(16).tolist(),
                solver_seconds=cmr_seconds, iterations=len(history),
                solver_version='symmetric_cmr_nearest_group6_single60_v1',
                final_rank=0, condition_is_finite=False, final_condition=0., final_loss=0.,
                diagnostics_json=json.dumps(dict(cmr_history=history, runtime_query_K=60,
                    initial_guesses=1, registration_dof=6, cmr_loss_and_rank_available=False)))
            prior = dict(pcf, estimate_row_major=pose_request['prior_base_target'].reshape(16).tolist(),
                solver_seconds=0., iterations=0, registration_dof=0, initial_guesses=0,
                final_rank=0, condition_is_finite=False, final_condition=0., final_loss=0.,
                diagnostics_json=json.dumps(dict(registration_executed=False, information_at='visual_prior')))
            responses = dict(pcf=pcf, cmr=cmr, prior=prior)
            information = {}
            for role, values in responses.items():
                target = np.asarray(values['estimate_row_major']).reshape(4,4)
                info = self.information_function(pose_request['observations_base_male'], target, 'hardware',
                    manifold=self.solver.manifold, field=self.solver.fields['single60'])
                self.validate_information(info, target, request.observation_count)
                information[role] = info
            content = context.publish(pose_request['observations_base_male'], pose_request['prior_base_target'],
                responses, information, request.request_id)
            role = 'pcf'
        else:
            from shared_probe import ROLES
            role = ROLES[self.shared_variant]
            expected = {'pcf':'register_pose', 'cmr':'register_cmr', 'prior':'cache_prior'}[role]
            if request.operation != expected:
                raise ValueError('shared operation does not match capture role')
            content = context.matched(pose_request['observations_base_male'], pose_request['prior_base_target'])
        values = dict(content['responses'][role])
        diag = json.loads(values['diagnostics_json'])
        diag.update(context.diagnostics(content), registration_recomputed=context.mode == 'collect',
            selected_target_source=role, solver_time_source='shared_collection')
        values.update(request_id=request.request_id, operation=request.operation, run_id=request.run_id,
            model_id=request.model_id, base_frame_id=request.base_frame_id, diagnostics_json=json.dumps(diag))
        return values

    @staticmethod
    def validate_information(result, target, count):
        if not np.array_equal(np.asarray(result['estimate_B_F']), target):
            raise ValueError('information evaluated at a different target')
        matrix = np.asarray(result['information_target6'], float)
        if matrix.shape != (6,6) or not np.isfinite(matrix).all() or not np.allclose(matrix, matrix.T, atol=1e-10, rtol=0):
            raise ValueError('invalid information matrix')
        scale = np.array([.001,.001,.001,*np.deg2rad([1.,1.,1.])])
        normalized = scale[:,None] * matrix * scale[None,:]
        if np.linalg.eigvalsh(normalized).min() < -1e-10 * max(1., np.linalg.norm(normalized)):
            raise ValueError('information matrix is not PSD')
        support = result['support']
        if support['observations'] != count or not support['all_observations_retained'] or support['runtime_query_K'] != 60:
            raise ValueError('information changed observation set or K')

    def handle(self, request):
        # Concurrent callbacks are rejected; a new registration invalidates the
        # previous observation cache even if this new registration later fails.
        acquired = self.lock.acquire(blocking=False)
        started = self.clock()
        try:
            if not acquired:
                raise ValueError('worker busy; no solve started for this request')
            self.cache = None
            pose_request = request_to_bridge(request, self.bridge.CONTRACT, self.base_frame)
            if request.request_id in self.seen_registration_ids:
                raise ValueError('duplicate or stale registration request_id')
            if len(self.seen_registration_ids) >= 4096:
                raise ValueError('request identity capacity reached; restart worker explicitly')
            self.seen_registration_ids.add(request.request_id)
            if self.shared_probe is not None:
                values = self.shared_values(request, pose_request)
                values['processing_seconds'] = self.clock() - started
            elif request.operation == 'register_cmr':
                raise ValueError('CMR+RAC requires an explicit shared matrix bundle')
            elif request.operation == 'register_pose':
                result = self.solver.process(pose_request)
                values = response_values(request, result, self.bridge)
            else:
                _, checked_obs, prior, distinct, tcover, rcover = self.solver.validate_observations(pose_request)
                # No call to process/solve; cache the shared observations for information at the visual prior.
                values = dict(request_id=request.request_id,operation=request.operation,
                    run_id=request.run_id,model_id=request.model_id,
                    base_frame_id=request.base_frame_id,success=True,error='',
                    estimate_row_major=prior.reshape(16,order='C').tolist(),solver_seconds=0.,
                    processing_seconds=self.clock()-started,observations=len(checked_obs),iterations=0,
                    solver_version=self.bridge.SOLVER_VERSION, registration_dof=0,initial_guesses=0,
                    final_rank=0,condition_is_finite=False,final_condition=0.,final_loss=0.,
                    diagnostics_json=json.dumps(dict(registration_executed=False,information_at='visual_prior',
                        observations=len(checked_obs),distinct_exact_matrices=distinct,
                        translation_coverage_m=tcover,rotation_coverage_rad=rcover)))
            if self.clock() - started > self.request_timeout_s:
                raise TimeoutError('registration exceeded full-chain request timeout; late result rejected')
            observations = self.bridge.check_se3(pose_request['observations_base_male'], 'cached observations', batch=True)
            observations.flags.writeable = False
            token = uuid.uuid4().hex
            self.cache = dict(registration_request_id=request.request_id, token=token,
                run_id=request.run_id, model_id=request.model_id,
                base_frame_id=request.base_frame_id, observations=observations,
                operation=request.operation,prior=pose_request['prior_base_target'].copy(),
                selected_target=np.array(values['estimate_row_major']).reshape(4,4),
                chain_started=started, created=self.clock())
            values['observation_token'] = token
            return self.response_type(**values)
        except Exception as exc:
            return self.failure(request, exc)
        finally:
            if acquired:
                self.lock.release()

    def handle_anchor(self, request):
        if self.anchor_response_type is None or self.information_function is None:
            raise RuntimeError('anchor service not configured')
        acquired = self.lock.acquire(blocking=False)
        started = self.clock()
        try:
            if not acquired:
                raise ValueError('worker busy; no information evaluation started')
            validate_identity(request, self.bridge.CONTRACT, self.base_frame)
            cache = self.cache
            if cache is None:
                raise ValueError('no live registration observation cache')
            for name in ['run_id', 'model_id', 'base_frame_id', 'registration_request_id']:
                if getattr(request, name) != cache[name]:
                    raise ValueError('cached registration identity mismatch: ' + name)
            if request.observation_token != cache['token']:
                raise ValueError('observation_token mismatch; stale/different observations')
            if request.request_id == request.registration_request_id or request.request_id in self.seen_anchor_ids:
                raise ValueError('anchor request_id must be new and distinct from registration request_id')
            if self.clock() - cache['created'] > self.cache_ttl_s:
                self.cache = None
                raise TimeoutError('registration observation cache expired')
            if self.clock() - cache['chain_started'] > self.request_timeout_s:
                self.cache = None
                raise TimeoutError('Register-to-Evaluate full-chain timeout exceeded')
            if len(request.applied_target_row_major) != 16:
                raise ValueError('applied target must have 16 row-major values')
            target = self.bridge.check_se3(np.asarray(request.applied_target_row_major, float).reshape(4,4,order='C'), 'applied target')
            if cache['operation']=='cache_prior' and not np.array_equal(target,cache['prior']):
                raise ValueError('RAC-only information target must equal the unchanged visual prior')
            self.seen_anchor_ids.add(request.request_id)
            information_target = target
            if self.shared_probe is not None:
                from shared_probe import ROLES
                content = self.shared_probe.matched(cache['observations'], cache['prior'])
                if not np.allclose(target, cache['selected_target'], atol=1e-12, rtol=0):
                    raise ValueError('shared capture must use the frozen raw target without clipping')
                result = content['information'][ROLES[self.shared_variant]]
                information_target = np.asarray(result['estimate_B_F'])
                result = dict(result, diagnostic_scaled_singular_values=np.asarray(result['diagnostic_scaled_singular_values']))
            else:
                result = self.information_function(cache['observations'], information_target, 'hardware',
                    manifold=self.solver.manifold, field=self.solver.fields['single60'])
            if not np.array_equal(np.asarray(result['estimate_B_F']), information_target):
                raise ValueError('information evaluated at a different applied target')
            I = np.asarray(result['information_target6'], float)
            if I.shape != (6,6) or not np.isfinite(I).all() or not np.allclose(I,I.T,atol=1e-10,rtol=0):
                raise ValueError('information must be finite symmetric 6x6')
            scale = np.array([.001,.001,.001,*np.deg2rad([1.,1.,1.])])
            normalized = scale[:,None]*I*scale[None,:]
            if np.linalg.eigvalsh(normalized).min() < -1e-10*max(1.,np.linalg.norm(normalized)):
                raise ValueError('information is not PSD in physical scaled coordinates')
            support = result['support']
            if (support['observations'] != len(cache['observations'])
                    or not support['all_observations_retained'] or support['runtime_query_K'] != 60):
                raise ValueError('information changed frozen observation set or K')
            if self.clock() - cache['chain_started'] > self.request_timeout_s:
                self.cache = None
                raise TimeoutError('information completed after full-chain timeout; late result rejected')
            elapsed = self.clock() - started
            diagnostics = dict(support=support,
                diagnostic_scaled_rank6=result['diagnostic_scaled_rank6'],
                diagnostic_scaled_singular_values=result['diagnostic_scaled_singular_values'].tolist(),
                observed_count=len(cache['observations']), information_at='exact_applied_target',
                all_observations_from_registration_cache=True,
                live_information_from_current_observations=self.shared_probe is None,
                shared_probe=self.shared_probe.diagnostics(content) if self.shared_probe else {},
                cache_age_s=self.clock()-cache['created'],
                full_chain_elapsed_s=self.clock()-cache['chain_started'],
                request_timeout_s=self.request_timeout_s, cache_ttl_s=self.cache_ttl_s,
                coordinate=result['coordinate'], residual_unit=result['residual_unit'],
                matrix_units=result['matrix_units'], frozen=result['frozen'],
                covariance_interpretation=False, capture_stiffness_interpretation=False,
                target_truth_used=False)
            response = self.anchor_response_type(request_id=request.request_id,
                registration_request_id=request.registration_request_id, observation_token=request.observation_token,
                run_id=request.run_id, model_id=request.model_id,
                base_frame_id=request.base_frame_id, success=True, error='',
                applied_target_row_major=target.reshape(16,order='C').tolist(),
                information_target_row_major=information_target.reshape(16,order='C').tolist(),
                information_source='applied_target',
                information_target6_row_major=I.reshape(36,order='C').tolist(),
                information_coordinates=INFORMATION_COORDINATES, information_units=INFORMATION_UNITS,
                observations=len(cache['observations']), processing_seconds=elapsed,
                diagnostics_json=json.dumps(diagnostics, allow_nan=False, separators=(',',':')))
            self.cache = None  # A successful anchor consumes this exact observation token.
            return response
        except Exception as exc:
            return self.failure(request, exc, anchor=True)
        finally:
            if acquired:
                self.lock.release()


def main():
    # Noetic's pure Python ROS helpers may be installed for system Python.
    # Append them only after the selected NumPy/SciPy stack has been imported.
    ros_system_packages = '/usr/lib/python3/dist-packages'
    if Path(ros_system_packages).is_dir() and ros_system_packages not in sys.path:
        sys.path.append(ros_system_packages)
    import rospy
    from space_assembly_estimation.srv import (RegisterContactField, RegisterContactFieldResponse,
        EvaluateCaptureAnchor, EvaluateCaptureAnchorResponse)
    rospy.init_node('contact_field_k60_worker')
    configured = rospy.get_param('~backend_root', '')
    backend_root = Path(configured) if configured else Path(__file__).resolve().parents[1]/'lib/contact_field_runtime'
    path = backend_root/'bridge.py'
    if not backend_root.is_absolute() or not path.is_file() or not (backend_root/'model_manifest.json').is_file():
        raise RuntimeError('~backend_root must be the packaged lib/contact_field_runtime directory')
    sys.path.insert(0, str(backend_root))
    bridge = load_module('frozen_contact_field_bridge',path)
    information = load_module('frozen_capture_information',backend_root/'information.py')
    if rospy.get_param('~model_id','') != bridge.MODEL_ID:
        raise RuntimeError('explicit frozen model acknowledgement required')
    base_frame = rospy.get_param('~base_frame_id','')
    if not base_frame or base_frame.startswith('/'):
        raise RuntimeError('~base_frame_id must be the configured robot base without a leading slash')
    service_name = rospy.get_param('~service_name','/space_assembly/registration/contact_field_k60')
    anchor_name = rospy.get_param('~anchor_service_name',service_name+'/anchor')
    if not service_name.startswith('/') or not anchor_name.startswith('/') or anchor_name==service_name:
        raise RuntimeError('distinct absolute service names required')
    solver = bridge.FrozenHardwareRegistration()
    runtime_csv = rospy.get_param('~runtime_manifold_path','')
    if not runtime_csv:
        runtime_csv = rospy.get_param('/space_assembly/config/experiment/online_contact_manifold/common/manifold_path')
    match = bridge.verify_runtime_manifold_csv(Path(runtime_csv),solver.manifold)
    shared_mode = rospy.get_param('~shared_probe_mode', '')
    shared_probe = None
    cmr_solver = None
    shared_variant = rospy.get_param('~experiment_variant', '')
    if shared_mode:
        if shared_mode not in {'collect','reuse'}:
            raise ValueError('invalid shared matrix probe mode')
        from shared_probe import SharedProbe
        from symmetric_cmr import SymmetricCMR
        active = {name: rospy.get_param('/space_assembly/config/' + name) for name in ('experiment','control','robot')}
        active['controller_identity'] = {name: rospy.get_param('/space_assembly_controller/' + name)
            for name in ('type','algorithm','joint_hold_only')}
        shared_probe = SharedProbe(rospy.get_param('~shared_probe_path'), shared_mode,
            rospy.get_param('~shared_block_id'), rospy.get_param('~bias_id'), base_frame,
            active, json.loads((backend_root/'model_manifest.json').read_text()))
        if shared_mode == 'collect':
            cmr_solver = SymmetricCMR(solver.manifold)
    worker = Worker(bridge,solver,RegisterContactFieldResponse,base_frame,
        anchor_response_type=EvaluateCaptureAnchorResponse,
        information_function=information.extract_information,
        request_timeout_s=float(rospy.get_param('~request_timeout_s',30.)),cache_ttl_s=60.,
        cmr_solver=cmr_solver,
        shared_probe=shared_probe, shared_variant=shared_variant)
    rospy.loginfo('contact_field_k60 model preflight: %d exact model positions; max difference=%g',
        match['points'],match['maximum_matrix_difference'])
    service = rospy.Service(service_name,RegisterContactField,worker.handle)
    anchor = rospy.Service(anchor_name,EvaluateCaptureAnchor,worker.handle_anchor)
    rospy.loginfo('contact_field_k60 ready: model=%s; registration and applied-target information only',
        bridge.MODEL_ID)
    rospy.spin()
    anchor.shutdown('worker stopped');service.shutdown('worker stopped')


if __name__=='__main__':main()
