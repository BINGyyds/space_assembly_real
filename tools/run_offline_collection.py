#!/usr/bin/env python3
"""Own the recorder and collection sender for one offline acquisition.

Interfaces with an offline_collection section (hexagonal, cross) follow the
simulation collector and take all configured groups in one run: train, then
calibration (fits the PCF blend weight on separate episodes); validation only
checks a held-out error and may be left out. Episode i of a group uses seed =
seed base + group offset + i, cycles the episode depths and draws the spiral
phase, three rotation phases and radius scale from that seed exactly as the
simulation does. The episodes and the attachment-male mount are written to
collection.json in the recording directory. --resume continues an interrupted
run from the depth block of its last episode with samples; the simulation import
keeps the later copy of a repeated episode.

  tools/run_offline_collection.sh
  tools/run_offline_collection.sh --resume <recording directory>
"""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

import run_target_matrix as matrix

OUTPUT_ROOT=Path('/home/developer/catkin_ws/output/runs')
OFFSETS={'train':0,'calibration':100000,'validation':200000}


def stop(process):
    if process is None or process.poll() is not None:
        return
    os.killpg(process.pid, signal.SIGINT)
    try:
        process.wait(timeout=15)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGTERM)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()


def episode_parameters(seed):
    """Spiral phase, three rotation phases and radius scale, drawn as in the simulation collector."""
    import numpy as np
    rng=np.random.default_rng(seed)
    return [float(rng.uniform(0,2*math.pi)),*map(float,rng.uniform(0,2*math.pi,3)),float(rng.uniform(.9,1.1))]


def resume_position(directory,interface,seed_base,groups,block):
    """Plan position to continue from: the start of the depth block of the last episode with samples."""
    import csv
    directory=Path(directory) if Path(directory).is_dir() else OUTPUT_ROOT/directory
    previous=json.loads((directory/'collection.json').read_text(encoding='utf-8'))
    if (previous['interface'],previous['seed_base'],previous.get('groups'))!=(interface,seed_base,groups):
        raise ValueError(f'{directory} 不是本接口当前计划的采集记录')
    samples=directory/'offline_contact_samples.csv'
    positions=[]
    if samples.is_file():
        with samples.open(newline='',encoding='utf-8') as stream:positions=[int(row['episode']) for row in csv.DictReader(stream)]
    episodes=previous['episodes']
    return episodes[min(max(positions),len(episodes)-1) if positions else 0]['plan_position']//block*block


def collection_plan(args):
    """Episodes of this run for an interface with an offline_collection section, else None."""
    config=matrix.repository_experiment_config();interface=config['interface']
    section=config.get('offline_collection')
    if section is None:
        if args.resume:raise ValueError(f'接口 {interface} 没有 offline_collection，不能续采')
        return None
    depths=config['trajectory']['profiles']['spiral_collection_experiment']['spiral']['episode_depths']
    # Group sizes are whole depth blocks, so a position in the run cycles the depths like the index in its group.
    episodes=section['episodes']
    if set(episodes)-set(OFFSETS) or not {'train','calibration'}<=set(episodes):raise ValueError('offline_collection.episodes 须含 train 和 calibration，可选 validation')
    groups={group:int(episodes[group]) for group in OFFSETS if group in episodes}
    if any(count<=0 or count%len(depths) for count in groups.values()):raise ValueError(f'各组段数须为 {len(depths)} 的正整数倍')
    import yaml
    robot=yaml.safe_load((matrix.SCRIPT_DIRECTORY.parent/'src/space_assembly_bringup/config/interfaces'/interface/'robot.yaml').read_text(encoding='utf-8'))['docking_interface']
    rotation,position=robot['rotation_attachment_male'],robot['position_attachment_male']
    if len(position)!=3:raise ValueError(f'interfaces/{interface}/robot.yaml 尚未填写 position_attachment_male')
    mount=[[*rotation[3*r:3*r+3],position[r]] for r in range(3)]+[[0.0,0.0,0.0,1.0]]
    plan=[]
    for group,count in groups.items():
        for index in range(count):
            seed=section['seed_base']+OFFSETS[group]+index;phase,rx,ry,rz,scale=episode_parameters(seed)
            plan.append(dict(plan_position=len(plan),group=group,index=index,episode_id=OFFSETS[group]+index,seed=seed,
                             depth_m=depths[index%len(depths)],spiral_phase=phase,rotation_phase=[rx,ry,rz],radius_scale=scale))
    start=resume_position(args.resume,interface,section['seed_base'],groups,len(depths)) if args.resume else 0
    return dict(interface=interface,seed_base=section['seed_base'],groups=groups,resumed_from=args.resume or '',
                transform_attachment_male=mount,episodes=[dict(position=p,**e) for p,e in enumerate(plan[start:])])


def main():
    parser=argparse.ArgumentParser(description=__doc__,formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--run-id',help='默认 <接口>_offline（续采为 <接口>_offline_resume），无 offline_collection 的接口为 offline_collection')
    parser.add_argument('--resume',help='中断的采集记录目录（或 output/runs 下的目录名），从其最后一个有样本的深度轮次续采')
    parser.add_argument('--timeout',type=float,help='默认按段数估计')
    args=parser.parse_args()
    try:
        plan=collection_plan(args)
    except (OSError,KeyError,ValueError) as error:
        parser.error(str(error))
    run_id=args.run_id or (f"{plan['interface']}_offline"+('_resume' if args.resume else '') if plan else 'offline_collection')
    timeout=args.timeout or (600+60*len(plan['episodes']) if plan else 3600)
    if not math.isfinite(timeout) or timeout<=0:parser.error('timeout must be positive')
    if plan:
        first=plan['episodes'][0];total=sum(plan['groups'].values())
        print(f"{plan['interface']}：{'，'.join(f'{g} {n} 段' for g,n in plan['groups'].items())}；本次自计划第 {first['plan_position']} 段"
              f"（{first['group']} 第 {first['index']} 段）起共 {len(plan['episodes'])}/{total} 段，记录 {run_id}",flush=True)
    import rospy
    from std_msgs.msg import Empty
    rospy.init_node('offline_collection_runner',anonymous=True,disable_signals=True)
    master=rospy.get_master()
    def subscribers():
        code,reason,state=master.getSystemState()
        if code!=1:raise RuntimeError(reason)
        return state
    def active_nodes():
        return {node for entries in subscribers() for _,nodes in entries for node in nodes}
    nodes=active_nodes()
    other_runners={n for n in nodes if n.startswith('/offline_collection_runner_') and n!=rospy.get_name()}
    conflicts=nodes & {'/experiment_recorder','/contact_detector','/planner_command_sender','/contact_manifold_task','/trajectory_tracking_recorder'}
    conflicts |= other_runners
    if conflicts:raise RuntimeError('请先结束已有实验节点：'+', '.join(sorted(conflicts)))
    cancel=rospy.Publisher('/space_assembly/control/cancel',Empty,queue_size=1)
    recorder=sender=None
    success=False
    motion_started=False
    def interrupted(signum,frame):raise KeyboardInterrupt()
    signal.signal(signal.SIGINT,interrupted);signal.signal(signal.SIGTERM,interrupted)
    try:
        started=time.time()
        recorder=subprocess.Popen(['roslaunch','space_assembly_bringup','experiment.launch','recording:=experiment','contact_manifold_collection:=true','run_id:='+run_id],start_new_session=True)
        deadline=time.monotonic()+30
        while True:
            if recorder.poll() is not None:raise RuntimeError('记录进程提前退出')
            states=subscribers()
            topics={topic for topic,nodes in states[1] if '/experiment_recorder' in nodes}
            if '/space_assembly/control/trajectory' in topics and len(topics)>=4:break
            if time.monotonic()>deadline:raise RuntimeError('记录器30秒内未就绪；未发送轨迹')
            time.sleep(.1)
        # Explicit episodes reach the sender as a private parameter; a stale
        # list from an earlier run must not leak into a profile collection.
        name='/planner_command_sender/episode_parameters'
        if plan:
            directories=[d for d in OUTPUT_ROOT.glob('*_'+run_id) if d.is_dir() and d.stat().st_mtime>=started-1]
            if len(directories)!=1:raise RuntimeError(f'找不到本次记录目录 {OUTPUT_ROOT}/*_{run_id}')
            matrix.atomic_write_text(directories[0]/'collection.json',json.dumps(plan,indent=1)+'\n')
            rospy.set_param(name,[[e['spiral_phase'],*e['rotation_phase'],e['radius_scale']] for e in plan['episodes']])
        elif rospy.has_param(name):
            rospy.delete_param(name)
        # Reuse the recorder's loaded experiment snapshot. The existing sender
        # handles controller readiness and waits for each segmented episode.
        sender=subprocess.Popen(['rosrun','space_assembly_runtime','planner_command_sender','_trajectory:=spiral_collection_experiment','_interface_namespace:=/space_assembly','_experiment_config_root:=/space_assembly/recording_config/experiment'],start_new_session=True)
        motion_started=True
        deadline=time.monotonic()+timeout
        while sender.poll() is None:
            if recorder.poll() is not None or '/experiment_recorder' not in active_nodes():
                raise RuntimeError('采集记录器退出，取消运动')
            if time.monotonic()>deadline:raise RuntimeError('采集超时，取消运动')
            time.sleep(.1)
        if sender.returncode!=0:raise RuntimeError('轨迹发送或执行失败')
        # Sender may also return after a cancellation (e.g. sample target).
        # Do not claim full trajectory completion or sufficient sample count.
        time.sleep(.5)
        success=True
        print('采集发送流程已结束，正在关闭记录；实际点数和停止原因以本轮记录为准。')
    finally:
        if motion_started and not success:
            cancel.publish(Empty());time.sleep(.2)
        stop(sender)
        stop(recorder)
        rospy.signal_shutdown('collection runner finished')

if __name__=='__main__':
    try:main()
    except KeyboardInterrupt:raise SystemExit(130)
    except Exception as error:
        print('离线采集失败：'+str(error),flush=True)
        raise SystemExit(1)
