#!/usr/bin/env python3
"""Shared-exploration suites: one exploration per block, reused by every exploring method.

Blocks are round x bias for the target matrix, one per round for the camera case and
round x scale for the scaled camera error. Compliance never explores. Invoked by run_test.sh.
"""
import csv
import fcntl
import json
import os
from pathlib import Path
import random
import signal
import sys
import threading
import run_target_matrix as matrix

# PCF and CMR use the block's eight starts; the camera case compares PCF with compliance and RAC only.
DEFAULT_METHODS = {
    'matrix': ('compliance', 'pcf_compliance', 'rac_only', 'cmr_rac', 'pcf_rac'),
    'camera': ('compliance', 'pcf_compliance', 'rac_only', 'pcf_rac'),
    'camera_scale': ('rac_only', 'pcf_rac'),
}
STATE_FILE = 'shared_matrix_state.json'
REGISTERING = ('pcf_compliance', 'cmr_rac', 'pcf_rac')


def block_id(test, repeat, case, scale):
    if test == 'matrix':
        return f'r{repeat:02d}_{case}'
    return f'camera_r{repeat:02d}_x{scale:g}'


def parse_arguments(arguments):
    values = dict(test='matrix', experiment_variant='all', methods='', rounds='5', seed='20260928',
        start_bias='B01', end_bias='B12', resume_dir='', dry_run='false', confirm='true',
        trial_timeout='150', post_terminal_duration='2.2', inter_trial_delay='2',
        batch_output_root=str(matrix.DEFAULT_OUTPUT_ROOT),
        contact_field_model_root='', short_preparation='false', probe_dir='')
    seen = set()
    for argument in arguments:
        if ':=' not in argument:
            raise ValueError('参数必须使用 key:=value')
        key, value = argument.split(':=', 1)
        if key not in values or key in seen:
            raise ValueError('未知或重复参数：' + key + '；共享矩阵续跑使用 resume_dir')
        values[key] = value; seen.add(key)
    test = values['test']
    if test not in DEFAULT_METHODS or values['experiment_variant'] != 'all':
        raise ValueError('共享探索用于 test:=matrix/camera/camera_scale，方法由 methods 指定')
    if values['resume_dir']:
        if not Path(values['resume_dir']).is_absolute() or seen - {'test','resume_dir','dry_run'}:
            raise ValueError('续跑使用绝对路径 resume_dir；原轮次、顺序和参数从目录恢复')
    if test != 'matrix' and {'start_bias', 'end_bias'} & seen:
        raise ValueError('相机测试不使用 start_bias/end_bias')
    methods = tuple(m for m in values['methods'].split(',') if m) or DEFAULT_METHODS[test]
    if len(set(methods)) != len(methods) or any(m not in matrix.VALID_VARIANTS for m in methods):
        raise ValueError('methods 只能是不重复的 ' + '、'.join(sorted(matrix.VALID_VARIANTS)))
    if test == 'camera_scale' and 'compliance' in methods:
        raise ValueError('倍率测试只比较探索型方法')
    if values['probe_dir']:
        if not Path(values['probe_dir']).is_absolute() or 'compliance' in methods:
            raise ValueError('probe_dir 为绝对路径，只用于复用已有探索的方法（不含 compliance）')
    # Reuse the established time/range/environment validation.
    skip = {'seed', 'resume_dir', 'methods', 'probe_dir'} | ({'start_bias', 'end_bias'} if test != 'matrix' else set())
    matrix.parse_arguments([f'{k}:={v}' for k,v in values.items() if k not in skip])
    values.update(rounds=int(values['rounds']), seed=int(values['seed']), dry_run=matrix.parse_bool(values['dry_run']),
                  methods=list(methods))
    if not 0 <= values['seed'] < 2**32:
        raise ValueError('seed 必须为 0--4294967295')
    return values


def make_plan(options):
    test = options.get('test', 'matrix')
    methods = options.get('methods') or list(DEFAULT_METHODS['matrix'])
    if test == 'matrix':
        groups = [(case, 1.0) for case in matrix.BIAS_IDS[
            matrix.BIAS_IDS.index(options['start_bias']):matrix.BIAS_IDS.index(options['end_bias'])+1]]
    elif test == 'camera':
        groups = [('', 1.0)]
    else:
        groups = [('', scale) for scale in matrix.CAMERA_SCALES]
    exploring = [m for m in methods if m != 'compliance']
    rng = random.Random(options['seed'])
    orders = {}
    for group in groups:
        order = list(exploring); rng.shuffle(order); orders[group] = order
    plan = []
    for repeat in range(1, options['rounds'] + 1):
        for case, scale in groups:
            block = block_id(test, repeat, case, scale)
            # Rotating a seeded permutation balances capture slots across repeats.
            offset = (repeat - 1) % max(len(exploring), 1)
            order = orders[case, scale][offset:] + orders[case, scale][:offset]
            stages = [('direct', 'compliance')] if 'compliance' in methods else []
            if exploring and not options.get('probe_dir'):
                # Exploration and registration only; the reuse stages capture.
                stages.append(('collect', exploring[0]))
            stages += [('reuse', method) for method in order]
            for slot, (mode, method) in enumerate(stages):
                plan.append(dict(round=repeat, bias=case, camera_scale=scale, block_id=block, slot=slot,
                                 mode=mode, method=method))
    return plan


def batch_options(options, trial):
    # Suites saved before short_preparation existed resume with the original preparation.
    test = options.get('test', 'matrix')
    args = [f'{key}:={options[key]}' for key in ('trial_timeout','post_terminal_duration','inter_trial_delay',
        'batch_output_root','contact_field_model_root','short_preparation') if key in options]
    args += ['test:=' + ('matrix' if test == 'matrix' else 'camera'), 'experiment_variant:='+trial['method']]
    if test == 'matrix':
        args += ['start_bias:='+trial['bias'], 'end_bias:='+trial['bias']]
    batch = matrix.parse_arguments(args)
    batch.update(round=trial['round'], camera_scale=trial.get('camera_scale', 1.0), shared_probe_mode=trial['mode'],
        shared_block_id=trial['block_id'], run_suffix='_shared_'+trial['mode'])
    if trial['method'] in REGISTERING:
        batch['research_arguments'] = batch['research_arguments'] + ['start_perturbation_key:=' + trial['block_id']]
    return batch


def save_state(directory, state):
    matrix.atomic_write_text(directory/STATE_FILE, json.dumps(state, indent=2, ensure_ascii=False, allow_nan=False)+'\n')


def load_state(directory):
    return json.loads((directory/STATE_FILE).read_text())


def successful_record(batch_directory, options):
    path = Path(batch_directory)/'manifest.csv'
    if not path.is_file():
        return None
    with path.open() as stream:
        rows = list(csv.DictReader(stream))
    if len(rows) != 1 or rows[0]['status'] != 'completed':
        return None
    run = Path(rows[0]['run_directory'])
    problems = matrix.validate_run_files(run, options['variant'], options)
    if problems:
        raise RuntimeError('已完成记录未通过复核：' + ', '.join(problems))
    return str(run)


def summarize(directory, state):
    rows = []
    for attempt in state['attempts']:
        if attempt['status'] != 'completed' or attempt['mode'] == 'collect':
            continue
        summary = Path(attempt['batch_directory'])/'matrix_summary.csv'
        if summary.is_file():
            with summary.open() as stream:
                for row in csv.DictReader(stream):
                    rows.append(dict(row, round=attempt['round'], block_id=attempt['block_id'],
                        method=attempt['method'], capture_slot=attempt['slot']))
    if rows:
        temporary = directory/'matrix_summary.csv.tmp'
        with temporary.open('w', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=list(rows[0])); writer.writeheader(); writer.writerows(rows)
        os.replace(temporary, directory/'matrix_summary.csv')


def finish_attempt(directory, state, attempt, batch):
    run = successful_record(batch['batch_directory'], batch)
    if run is None:
        raise RuntimeError('实验没有唯一完整记录，不能推进进度')
    if attempt['mode'] == 'collect':
        if not Path(attempt['cache']).is_file():
            raise RuntimeError('共享采集完成但缺少观测文件')
        state['blocks'][attempt['block_id']] = dict(cache=attempt['cache'], source_run=run, ready=True)
    attempt.update(status='completed', exit_code=0, run_directory=run)
    state['completed'] = attempt['index'] + 1
    save_state(directory, state)
    summarize(directory, state)


def execute_plan(directory, state, interrupted):
    for index in range(state['completed'], len(state['plan'])):
        if interrupted.is_set(): return 130
        trial = state['plan'][index]
        previous = [a for a in state['attempts'] if a['index'] == index]
        # Recover a completed recording if the runner died before journaling progress.
        unfinished = previous[-1] if previous else None
        if unfinished and unfinished['status'] == 'running' and unfinished.get('batch_directory'):
            batch = configured_batch(directory, state, trial, unfinished['cache'])
            batch['batch_directory'] = unfinished['batch_directory']
            if successful_record(batch['batch_directory'], batch):
                finish_attempt(directory, state, unfinished, batch)
                continue
            unfinished['status'] = 'interrupted'
        block = state['blocks'].get(trial['block_id'], {})
        if trial['mode'] == 'reuse' and state['options'].get('probe_dir') and not block:
            cache = Path(state['options']['probe_dir'])/f"{trial['block_id']}.json"
            if not cache.is_file():
                raise RuntimeError('probe_dir 中缺少 ' + cache.name)
            block = state['blocks'][trial['block_id']] = dict(cache=str(cache), source_run='probe_dir', ready=True)
            save_state(directory, state)
        if trial['mode'] == 'reuse':
            cache = Path(block.get('cache',''))
            if not block.get('ready') or not cache.is_file():
                raise RuntimeError('本组共享观测缺失；不重新探索来替换本块已用数据')
        else:
            cache = directory/'probes'/f"{trial['block_id']}_attempt{len(previous)+1:02d}.json"
            if trial['mode'] == 'collect' and cache.exists():
                raise RuntimeError('采集输出已存在，拒绝覆盖')
        batch = configured_batch(directory, state, trial, str(cache))
        attempt = dict(index=index, **trial, cache=str(cache), status='running')
        state['attempts'].append(attempt); save_state(directory, state)
        def created(path):
            attempt['batch_directory'] = path; save_state(directory, state)
        batch['batch_created_callback'] = created
        print(f"[{index+1}/{len(state['plan'])}] {trial['block_id']}：" +
            ('共享探索与配准' if trial['mode']=='collect' else trial['method']), flush=True)
        result = matrix.run_batch(batch, interrupted)
        if result == 0:
            finish_attempt(directory, state, attempt, batch)
        else:
            attempt.update(status='stopped', exit_code=result)
            save_state(directory, state); return result
        if index+1 < len(state['plan']) and interrupted.wait(batch['inter_trial_delay']): return 130
    return 0


def configured_batch(directory, state, trial, cache):
    batch = batch_options(state['options'], trial)
    batch.update(output_root=directory, shared_suite_root=str(directory), shared_probe_path=cache)
    batch['research_arguments'] += ['shared_probe_mode:='+trial['mode'], 'shared_probe_path:='+cache,
        'shared_block_id:='+trial['block_id']]
    return batch


def main(arguments=None):
    lock = None
    try:
        options = parse_arguments(sys.argv[1:] if arguments is None else arguments)
        directory = Path(options['resume_dir']) if options['resume_dir'] else None
        state = load_state(directory) if directory else None
        effective = state['options'] if state else options
        plan = state['plan'] if state else make_plan(effective)
        completed = state['completed'] if state else 0
        pending = plan[completed:]
        probes = sum(t['mode']=='collect' for t in pending)
        test = effective.get('test', 'matrix')
        methods = effective.get('methods') or list(DEFAULT_METHODS['matrix'])
        print(f"{test}：{effective['rounds']}轮；方法 {'、'.join(methods)}；"
              f"尚余{probes}段共享探索、{len(pending)-probes}次捕获。")
        if effective.get('probe_dir'):
            print('复用已有探索：' + effective['probe_dir'] + '（不重新探索）')
        print('每个探索块：Compliance（如有）→ 共享探索 → 其余方法复用同一段观测；顺序预先随机并跨轮平衡。')
        grouped = {}
        for t in pending:
            grouped.setdefault(t['block_id'], []).append('共享探索' if t['mode']=='collect' else t['method'])
        for block, stages in grouped.items():
            print(f"  {block}：" + ' → '.join(stages))
        estimates = [batch_options(effective,t) for t in pending]
        if options['dry_run'] or not pending:
            if estimates: matrix.print_estimated_duration(estimates)
            return 0
        lock = Path('/tmp/space_assembly_target_matrix.lock').open('w')
        fcntl.flock(lock.fileno(), fcntl.LOCK_EX|fcntl.LOCK_NB)
        import rospy
        rospy.init_node('shared_target_matrix_runner', anonymous=True, disable_signals=True)
        matrix.preflight()
        matrix.print_estimated_duration(estimates, rospy.get_param('/space_assembly/config/experiment'))
        if matrix.parse_bool(effective['confirm']) and input('确认现场监护与急停就绪，输入 RUN 开始：').strip() != 'RUN':
            print('已取消'); return 0
        if state is None:
            parent = Path(effective['batch_output_root']); parent.mkdir(parents=True, exist_ok=True)
            directory = parent/(matrix.timestamp()+'_shared_'+test)
            directory.mkdir(exist_ok=False)
            state = dict(options=effective, plan=plan, completed=0, blocks={}, attempts=[])
            save_state(directory, state)
        print('测试目录：'+str(directory), flush=True)
        interrupted = threading.Event()
        old = {sig: signal.signal(sig, lambda *_: interrupted.set()) for sig in (signal.SIGINT,signal.SIGTERM)}
        try:
            return execute_plan(directory, state, interrupted)
        finally:
            for sig, handler in old.items(): signal.signal(sig, handler)
            print('继续未完成实验：tools/run_test.sh test:=matrix resume_dir:='+str(directory), flush=True)
    except (ValueError,RuntimeError,OSError,KeyError) as error:
        print('已停止：'+str(error), file=sys.stderr); return 2
    finally:
        if lock: lock.close()


if __name__ == '__main__':
    sys.exit(main())
