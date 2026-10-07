#!/usr/bin/env python3
"""Fixed five-round capture-only experiment. No numerical solver or preparation step."""
import csv
import fcntl
import hashlib
import io
import json
import os
from pathlib import Path
import random
import signal
import sys
import threading

import run_target_matrix as matrix
import run_shared_matrix as shared

ROOT = Path(__file__).resolve().parents[1]
INPUTS = ROOT / 'src/space_assembly_estimation/lib/precomputed_capture/inputs.json'
DIRECTORY = ROOT / 'output/capture_replay_20000_five_rounds'
STATE = 'capture_replay_state.json'
SCHEMA = 'capture_replay_five_rounds_v1'
MODEL = 'hardware_b07_add157_20000_unbalanced'
ROUND_MAPPING = (1, 2, 3, 1, 2)


def load_inputs(path=INPUTS, expected_digest=None):
    raw = path.read_bytes()
    actual = hashlib.sha256(raw).hexdigest()
    expected = expected_digest or INPUTS.with_suffix('.sha256').read_text().strip()
    if actual != expected:
        raise ValueError('固定配准/RAC 输入被修改，停止实验')
    data = json.loads(raw)
    expected_blocks = {f'r{r:02d}_{b}' for r in (1, 2, 3) for b in matrix.BIAS_IDS}
    if (data['schema'] != 'precomputed_capture_v1' or data['model_id'] != MODEL
            or data['round_mapping'] != list(ROUND_MAPPING) or set(data['records']) != expected_blocks):
        raise ValueError('固定输入的模型、轮次或工况不完整')
    for key, block in data['records'].items():
        if block['source_block'] != key or set(block['methods']) != {'pcf_rac', 'cmr_rac'}:
            raise ValueError('固定输入方法/来源不一致')
    return data, actual


def make_plan():
    rng = random.Random(20260928)
    first = {}
    for bias in matrix.BIAS_IDS:
        first[bias] = ['pcf_rac', 'cmr_rac']
        rng.shuffle(first[bias])
    plan = []
    for repeat, source in enumerate(ROUND_MAPPING, 1):
        for bias in matrix.BIAS_IDS:
            order = first[bias] if repeat % 2 else first[bias][::-1]
            for slot, method in enumerate(order):
                plan.append(dict(round=repeat, bias=bias, method=method, slot=slot,
                    block_id=f'r{repeat:02d}_{bias}', source_block=f'r{source:02d}_{bias}',
                    source_round=source, training_overlap=source == 1 and bias == 'B07'))
    return plan


def save_state(directory, state):
    matrix.atomic_write_text(directory / STATE, json.dumps(state, ensure_ascii=False, indent=2, allow_nan=False) + '\n')


def load_state(directory, input_digest):
    state = json.loads((directory / STATE).read_text())
    if (state['schema'] != SCHEMA or state['plan'] != make_plan()
            or state['input_digest'] != input_digest
            or type(state['completed']) is not int or not 0 <= state['completed'] <= 130):
        raise ValueError('捕获进度、输入或计划不一致，拒绝续跑')
    load_inputs(directory / 'inputs.json', input_digest)
    return state


def batch_options(directory, trial):
    batch = matrix.parse_arguments(['experiment_variant:=' + trial['method'],
        'start_bias:=' + trial['bias'], 'end_bias:=' + trial['bias']])
    batch.update(round=trial['round'], output_root=directory, run_suffix='_fixed_capture',
        capture_replay=True, contact_field_k60=False,
        precomputed_capture_path=str(directory / 'inputs.json'),
        precomputed_capture_block=trial['source_block'])
    batch['research_arguments'] = ['precomputed_capture_path:=' + batch['precomputed_capture_path'],
        'precomputed_capture_block:=' + trial['source_block']]
    return batch


def validate_environment(directory, state):
    load_inputs(directory / 'inputs.json', state['input_digest'])
    active = shared.active_configuration()
    if active != state['configuration']:
        print('警告：当前配置与批次初始配置不同，继续执行；本次配置将单独记录。', flush=True)
    return active


def summarize(directory, state):
    rows = []
    for attempt in state['attempts']:
        if attempt['status'] != 'completed':
            continue
        path = Path(attempt['batch_directory']) / 'matrix_summary.csv'
        with path.open() as stream:
            for row in csv.DictReader(stream):
                rows.append(dict(row, test='capture_replay', round=attempt['round'],
                    block_id=attempt['block_id'], method=attempt['method'], capture_slot=attempt['slot'],
                    source_round=attempt['source_round'], source_block=attempt['source_block'],
                    model_id=MODEL, fixed_input_sha256=state['input_digest'],
                    training_source_overlap=attempt['training_overlap']))
    if rows:
        temp = directory / 'matrix_summary.csv.tmp'
        with temp.open('w', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
            writer.writeheader(); writer.writerows(rows)
        os.replace(temp, directory / 'matrix_summary.csv')


def finish_attempt(directory, state, attempt, batch):
    run = shared.successful_record(batch['batch_directory'], batch)
    if run is None:
        raise RuntimeError('捕获记录不完整，不能推进实验进度')
    attempt.update(status='completed', exit_code=0, run_directory=run)
    state['completed'] = attempt['index'] + 1
    save_state(directory, state)
    summarize(directory, state)


def recover_backend_label_record(batch):
    """Recover only the known false rejection, after full current validation."""
    directory = Path(batch['batch_directory'])
    manifest = directory / 'manifest.csv'
    if not manifest.is_file():
        return False
    original = manifest.read_text()
    reader = csv.DictReader(io.StringIO(original))
    rows = list(reader)
    if len(rows) != 1:
        return False
    row = rows[0]
    if (row.get('status') != 'incomplete' or row.get('terminal_phase') != 'hold'
            or row.get('exit_code') != '0' or row.get('bias_id') != batch['bias_ids'][0]
            or row.get('detail') != '缺少文件：online_contact_points_metadata.yaml(wrong_registration_backend)'):
        return False
    run = Path(row['run_directory'])
    if run.resolve().parent != (directory / 'runs').resolve():
        return False
    md = matrix.read_flat_yaml(run / 'metadata.yaml')
    if md.get('experiment_variant') != batch['variant'] or md.get('bias_id') != row['bias_id']:
        return False
    if matrix.validate_run_files(run, batch['variant'], batch):
        return False
    backup = directory / 'manifest.before_backend_label_recovery.csv'
    if not backup.exists():
        matrix.atomic_write_text(backup, original)
    row.update(status='completed', detail='已完整复核：固定回放后端标签误判已修复')
    stream = io.StringIO()
    writer = csv.DictWriter(stream, fieldnames=reader.fieldnames)
    writer.writeheader(); writer.writerows(rows)
    matrix.write_summary(directory, rows)
    matrix.atomic_write_text(manifest, stream.getvalue())
    matrix.write_batch_status(directory, 'completed', rows, row['detail'])
    print('复核通过，复用已完成的捕获记录，不重复运动：' + str(run), flush=True)
    return True


def execute_plan(directory, state, interrupted):
    for index in range(state['completed'], len(state['plan'])):
        if interrupted.is_set():
            return 130
        active = validate_environment(directory, state)
        trial = state['plan'][index]
        batch = batch_options(directory, trial)
        previous = [a for a in state['attempts'] if a['index'] == index]
        last = previous[-1] if previous else None
        if last and last['status'] in {'running', 'stopped'} and last.get('batch_directory'):
            batch['batch_directory'] = last['batch_directory']
            recover_backend_label_record(batch)
            if shared.successful_record(last['batch_directory'], batch):
                finish_attempt(directory, state, last, batch)
                continue
            if last['status'] == 'running':
                last['status'] = 'interrupted'
        attempt = dict(index=index, **trial, status='running', attempt=len(previous) + 1,
                       configuration=active)
        state['attempts'].append(attempt)
        save_state(directory, state)
        def created(path):
            attempt['batch_directory'] = path
            save_state(directory, state)
        batch['batch_created_callback'] = created
        print(f"[{index+1}/130] 第{trial['round']}轮 {trial['bias']} {trial['method']}；固定输入 {trial['source_block']}", flush=True)
        result = matrix.run_batch(batch, interrupted)
        if result:
            attempt.update(status='stopped', exit_code=result)
            save_state(directory, state)
            return result
        finish_attempt(directory, state, attempt, batch)
        if index + 1 < 130 and interrupted.wait(batch['inter_trial_delay']):
            return 130
    return 0


def main(arguments=None):
    arguments = sys.argv[1:] if arguments is None else arguments
    if arguments:
        print('本脚本无需参数：tools/run_capture_replay.sh', file=sys.stderr)
        return 2
    lock = None
    try:
        data, input_digest = load_inputs()
        lock = Path('/tmp/space_assembly_target_matrix.lock').open('w')
        fcntl.flock(lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        state = load_state(DIRECTORY, input_digest) if (DIRECTORY / STATE).exists() else None
        if state and state['completed'] == 130:
            summarize(DIRECTORY, state)
            print('五轮已全部完成：' + str(DIRECTORY))
            return 0
        import rospy
        rospy.init_node('fixed_capture_replay_runner', anonymous=True, disable_signals=True)
        matrix.preflight()
        active = shared.active_configuration()
        if active != data['configuration'] or (state and active != state['configuration']):
            print('警告：当前标定/先验/控制配置与固定输入或历史批次不同，继续执行；结果不再属于严格同配置回放。', flush=True)
        completed = state['completed'] if state else 0
        print(f'20,000 点固定结果；PCF+RAC / CMR+RAC；已完成 {completed}/130 次。')
        print('仅执行接近和捕获，历史探索轮次依次为 1、2、3、1、2。')
        if input('确认现场监护与急停就绪，输入 RUN 开始：').strip() != 'RUN':
            print('已取消'); return 0
        if state is None:
            DIRECTORY.mkdir(parents=True, exist_ok=True)
            matrix.atomic_write_text(DIRECTORY / 'inputs.json', INPUTS.read_text())
            state = dict(schema=SCHEMA, input_digest=input_digest, configuration=active,
                plan=make_plan(), completed=0, attempts=[])
            save_state(DIRECTORY, state)
        interrupted = threading.Event()
        old = {sig: signal.signal(sig, lambda *_: interrupted.set()) for sig in (signal.SIGINT, signal.SIGTERM)}
        try:
            return execute_plan(DIRECTORY, state, interrupted)
        finally:
            for sig, handler in old.items():
                signal.signal(sig, handler)
            print('结果目录：' + str(DIRECTORY))
            print('中断后继续：tools/run_capture_replay.sh')
    except ImportError as error:
        print('请在原工控机 ROS 容器中运行：' + str(error), file=sys.stderr)
        return 2
    except (ValueError, RuntimeError, OSError, KeyError) as error:
        print('捕获实验停止：' + str(error), file=sys.stderr)
        return 2
    finally:
        if lock:
            lock.close()


if __name__ == '__main__':
    sys.exit(main())
