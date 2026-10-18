#!/usr/bin/env python3
"""Own the recorder and collection sender for one offline acquisition.

Interfaces with an offline_collection section (hexagonal, cross) follow the
simulation collector: one run is one group (train, calibration or validation)
of a stage (pilot or offline); episode i uses seed = seed base + group offset + i,
cycles the episode depths and draws the spiral phase, three rotation phases and
radius scale from that seed exactly as the simulation does. The episodes and the
attachment-male mount are written to collection.json in the recording directory.

  tools/run_offline_collection.sh --stage pilot --group train
  tools/run_offline_collection.sh --group calibration [--episodes 24] [--start 0]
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


def collection_plan(args):
    """Episodes of this run for an interface with an offline_collection section, else None."""
    config=matrix.repository_experiment_config();interface=config['interface']
    section=config.get('offline_collection')
    if section is None:
        if args.group:raise ValueError(f'接口 {interface} 没有 offline_collection，不能指定 --group')
        return None
    if not args.group:raise ValueError('请用 --group 指定 train、calibration 或 validation')
    depths=config['trajectory']['profiles']['spiral_collection_experiment']['spiral']['episode_depths']
    count=args.episodes or section['episodes'][args.stage][args.group]
    if count<=0 or args.start<0 or args.start%len(depths):raise ValueError(f'段数须为正，--start 须为 {len(depths)} 的倍数')
    seed_base=section['pilot_seed_base' if args.stage=='pilot' else 'seed_base']
    import yaml
    robot=yaml.safe_load((matrix.SCRIPT_DIRECTORY.parent/'src/space_assembly_bringup/config/interfaces'/interface/'robot.yaml').read_text(encoding='utf-8'))['docking_interface']
    rotation,position=robot['rotation_attachment_male'],robot['position_attachment_male']
    if len(position)!=3:raise ValueError(f'interfaces/{interface}/robot.yaml 尚未填写 position_attachment_male')
    mount=[[*rotation[3*r:3*r+3],position[r]] for r in range(3)]+[[0.0,0.0,0.0,1.0]]
    episodes=[]
    for position_in_run in range(count):
        index=args.start+position_in_run;seed=seed_base+OFFSETS[args.group]+index
        phase,rx,ry,rz,scale=episode_parameters(seed)
        episodes.append(dict(position=position_in_run,index=index,episode_id=OFFSETS[args.group]+index,seed=seed,depth_m=depths[index%len(depths)],
                             spiral_phase=phase,rotation_phase=[rx,ry,rz],radius_scale=scale))
    return dict(interface=interface,stage=args.stage,group=args.group,seed_base=seed_base,episode_id_offset=OFFSETS[args.group],
                transform_attachment_male=mount,episodes=episodes)


def main():
    parser=argparse.ArgumentParser(description=__doc__,formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--run-id',help='默认 <接口>_<stage>_<group>，无 offline_collection 的接口为 offline_collection')
    parser.add_argument('--stage',choices=['pilot','offline'],default='offline')
    parser.add_argument('--group',choices=list(OFFSETS))
    parser.add_argument('--episodes',type=int,help='默认取 offline_collection.episodes 中该 stage/group 的段数')
    parser.add_argument('--start',type=int,default=0,help='续采的起始段号（深度轮换周期的倍数）')
    parser.add_argument('--timeout',type=float,help='默认按段数估计')
    args=parser.parse_args()
    try:
        plan=collection_plan(args)
    except (OSError,KeyError,ValueError) as error:
        parser.error(str(error))
    run_id=args.run_id or (f"{plan['interface']}_{args.stage}_{args.group}" if plan else 'offline_collection')
    timeout=args.timeout or (600+60*len(plan['episodes']) if plan else 3600)
    if not math.isfinite(timeout) or timeout<=0:parser.error('timeout must be positive')
    if plan:print(f"{plan['interface']} {args.stage}/{args.group}：段 {plan['episodes'][0]['index']}–{plan['episodes'][-1]['index']}，"
                  f"种子 {plan['episodes'][0]['seed']} 起，记录 {run_id}",flush=True)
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
