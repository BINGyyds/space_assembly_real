#!/usr/bin/env python3
"""Matched target-source capture runs; delegates all motion/safety to the existing runner."""
import csv
import fcntl
import json
import os
from pathlib import Path
import signal
import sys
import threading
import run_target_matrix as matrix

SCHEMA = 'target_source_capture_pairs_v1'
DEFAULT_CASES = ('B07', 'B11', 'B12')

def parse_arguments(arguments):
    values = dict(rounds='5', cases=','.join(DEFAULT_CASES), resume_dir='', dry_run='false',
        batch_output_root=str(matrix.DEFAULT_OUTPUT_ROOT),
        contact_field_python=os.environ.get('CONTACT_FIELD_PYTHON', '/opt/contact_field_env/bin/python'),
        contact_field_backend_root='')
    seen = set()
    for argument in arguments:
        if ':=' not in argument:
            raise ValueError('参数必须使用 key:=value')
        key, value = argument.split(':=', 1)
        if key not in values or key in seen:
            raise ValueError('未知或重复参数：' + key)
        values[key] = value; seen.add(key)
    if values['resume_dir'] and seen - {'resume_dir', 'dry_run'}:
        raise ValueError('断点续跑只指定 resume_dir，可同时使用 dry_run；原计划与参数从该目录读取')
    rounds = int(values['rounds'])
    if not 1 <= rounds <= 20:
        raise ValueError('rounds 必须为1--20')
    cases = values['cases'].split(',')
    if not cases or len(set(cases)) != len(cases) or any(c not in matrix.BIAS_IDS for c in cases):
        raise ValueError('cases 使用不重复的 B00--B12，以逗号分隔')
    if not Path(values['batch_output_root']).is_absolute():
        raise ValueError('batch_output_root 必须是绝对路径')
    if values['resume_dir'] and not Path(values['resume_dir']).is_absolute():
        raise ValueError('resume_dir 必须是绝对路径')
    values.update(rounds=rounds, cases=cases, dry_run=matrix.parse_bool(values['dry_run']))
    return values

def make_plan(options):
    plan=[]
    for repeat in range(1, options['rounds']+1):
        for i, case in enumerate(options['cases']):
            sources = ('cmr','pcf') if (repeat+i)%2 else ('pcf','cmr')
            for slot, source in enumerate(sources):
                plan.append(dict(round=repeat, bias=case, source=source,
                    pair_id=f'r{repeat:02d}_{case}', slot=slot))
    return plan

def batch_options(options, trial):
    args = ['experiment_variant:=pcf_rac', 'start_bias:='+trial['bias'],
        'end_bias:='+trial['bias'], 'contact_field_python:='+options['contact_field_python'],
        'batch_output_root:='+options['batch_output_root']]
    if options['contact_field_backend_root']:
        args.append('contact_field_backend_root:='+options['contact_field_backend_root'])
    result = matrix.parse_arguments(args)
    result.update(round=trial['round'], paired_target_source=trial['source'],
        run_suffix='_target_'+trial['source'], pair_id=trial['pair_id'])
    return result

def load_state(directory):
    state = json.loads((directory/'target_pair_state.json').read_text())
    if state.get('schema') != SCHEMA or state['plan'] != make_plan(state['options']):
        raise ValueError('配对计划损坏或不一致')
    completed = state['completed']
    if not isinstance(completed,int) or not 0 <= completed <= len(state['plan']):
        raise ValueError('配对完成进度无效')
    return state

def save_state(directory, state):
    matrix.atomic_write_text(directory/'target_pair_state.json', json.dumps(state,indent=2,ensure_ascii=False)+'\n')

def active_configuration():
    import rospy
    config={name:rospy.get_param('/space_assembly/config/'+name) for name in ('experiment','control','robot')}
    config['controller_identity']={name:rospy.get_param('/space_assembly_controller/'+name)
        for name in ('type','algorithm','joint_hold_only')}
    return config

def trial_damping(batch):
    with (Path(batch['batch_directory'])/'manifest.csv').open() as stream:
        completed = [row for row in csv.DictReader(stream) if row['status']=='completed']
    if len(completed)!=1:
        raise RuntimeError('配对单次批次没有唯一完整记录')
    md=matrix.read_flat_yaml(Path(completed[0]['run_directory'])/'online_contact_points_metadata.yaml')
    metric=md.get('capture_damping_row_major')
    if not isinstance(metric,list) or len(metric)!=25:
        raise RuntimeError('缺少实际执行的 RAC 阻尼矩阵')
    return metric

def execute_plan(directory, state, interrupted):
    """Resume only an unfinished trial; never silently replace a completed pair member."""
    options=state['options'];plan=state['plan']
    for index in range(state['completed'],len(plan)):
        if interrupted.is_set():return 130
        if active_configuration()!=state['active_configuration']:
            raise RuntimeError('活动配置与本配对套件冻结配置不一致；停止，不覆盖原结果')
        trial=plan[index];pair_id=trial['pair_id'];pairs=state['pairs']
        if trial['slot']==0:
            attempt=1+sum(a['index']==index for a in state['attempts'])
            cache=directory/'pairs'/f'{pair_id}_attempt{attempt:02d}.json'
            if cache.exists():raise RuntimeError('新尝试的缓存路径已存在')
            pairs[pair_id]=dict(cache=str(cache), first_completed=False)
            mode='create'
        else:
            pair=pairs.get(pair_id,{})
            if not pair.get('first_completed') or not Path(pair.get('cache','')).is_file():
                raise RuntimeError('第二条实验缺少本对第一条已完成实验的缓存；停止，不重新估计替代')
            cache=Path(pair['cache']);mode='reuse'
        batch=batch_options(options,trial)
        batch.update(output_root=directory, pair_suite_root=str(directory), pair_cache=str(cache))
        batch['research_arguments'] += ['paired_target_source:='+trial['source'],
            'pair_cache:='+str(cache),'pair_cache_mode:='+mode,'pair_id:='+pair_id]
        attempt_record=dict(index=index, **trial, cache=str(cache), status='running')
        state['attempts'].append(attempt_record);save_state(directory,state)
        print(f"[{index+1}/{len(plan)}] 第{trial['round']}轮 {trial['bias']}：{trial['source'].upper()}目标＋共享RAC；缓存{mode}",flush=True)
        result=matrix.run_batch(batch,interrupted)
        attempt_record.update(status='completed' if result==0 else 'stopped',
            exit_code=result,batch_directory=batch.get('batch_directory',''))
        if result==0:
            if not cache.is_file():
                attempt_record.update(status='stopped',exit_code=7)
                save_state(directory,state)
                raise RuntimeError('实验结束但没有冻结信息缓存')
            actual_damping=trial_damping(batch)
            if trial['slot']==0:
                pairs[pair_id].update(first_completed=True,actual_damping=actual_damping)
            elif actual_damping!=pairs[pair_id].get('actual_damping'):
                attempt_record.update(status='stopped',exit_code=7)
                save_state(directory,state)
                raise RuntimeError('同对两次实际 RAC 阻尼矩阵不一致；保留数据并停止')
            attempt_record['actual_damping']=actual_damping
            state['completed']=index+1
        save_state(directory,state)
        if result!=0:return result
        if index+1<len(plan) and interrupted.wait(batch['inter_trial_delay']):return 130
    return 0

def main(arguments=None):
    try:
        options=parse_arguments(sys.argv[1:] if arguments is None else arguments)
        directory=Path(options['resume_dir']) if options['resume_dir'] else None
        state=load_state(directory) if directory else None
        effective=state['options'] if state else options
        plan=state['plan'] if state else make_plan(effective)
        completed=state['completed'] if state else 0
        pending=plan[completed:]
        print(f"目标来源配对验证：{effective['rounds']}轮，工况 {', '.join(effective['cases'])}；总计{len(plan)}次，已完成{completed}次")
        print('每次独立探索并同时求PCF/CMR；每对使用第一条shadow PCF的同一冻结信息矩阵；方法先后交替。')
        print('控制增益、20秒捕获时序、修正约束、安全门槛均继承当前配置。')
        for i, trial in enumerate(pending,completed+1):
            print(f"  {i:02d} 轮{trial['round']} {trial['bias']} {trial['source'].upper()}  {'创建' if trial['slot']==0 else '复用'}同对信息缓存")
        if pending:matrix.print_estimated_duration([batch_options(effective,t) for t in pending])
        if options['dry_run'] or not pending:return 0
        lock=Path('/tmp/space_assembly_target_matrix.lock').open('w')
        fcntl.flock(lock.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
        import rospy
        rospy.init_node('target_pair_runner',anonymous=True,disable_signals=True)
        matrix.preflight()
        active=active_configuration()
        if state and state['active_configuration']!=active:
            raise ValueError('活动配置不同于原套件；不能继续配对')
        if input(f'将执行剩余{len(pending)}次实验，请确认有人监护且急停可用，输入 RUN 开始：').strip()!='RUN':
            print('已取消');return 0
        if state is None:
            parent=Path(options['batch_output_root']);parent.mkdir(parents=True,exist_ok=True)
            directory=parent/(matrix.timestamp()+'_target_source_pairs')
            directory.mkdir(exist_ok=False)
            state=dict(schema=SCHEMA,options=options,plan=plan,completed=0,pairs={},attempts=[],active_configuration=active)
            save_state(directory,state)
        print('测试目录：'+str(directory),flush=True)
        interrupted=threading.Event()
        old={sig:signal.signal(sig,lambda *_:interrupted.set()) for sig in (signal.SIGINT,signal.SIGTERM)}
        try:return execute_plan(directory,state,interrupted)
        finally:
            for sig,handler in old.items():signal.signal(sig,handler)
            print('继续未完成试验：tools/run_target_pair.sh resume_dir:='+str(directory),flush=True)
            lock.close()
    except (ValueError,RuntimeError,OSError,KeyError) as error:
        print('已停止：'+str(error),file=sys.stderr);return 2

if __name__=='__main__':sys.exit(main())
