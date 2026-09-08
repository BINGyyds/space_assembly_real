#!/usr/bin/env python3
"""Own the recorder and collection sender for one offline acquisition."""
import argparse
import math
import os
from pathlib import Path
import signal
import subprocess
import time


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


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run-id',default='offline_collection')
    parser.add_argument('--timeout',type=float,default=1200)
    args=parser.parse_args()
    if not math.isfinite(args.timeout) or args.timeout<=0:parser.error('timeout must be positive')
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
        recorder=subprocess.Popen(['roslaunch','space_assembly_bringup','experiment.launch','recording:=experiment','contact_manifold_collection:=true','run_id:='+args.run_id],start_new_session=True)
        deadline=time.monotonic()+30
        while True:
            if recorder.poll() is not None:raise RuntimeError('记录进程提前退出')
            states=subscribers()
            topics={topic for topic,nodes in states[1] if '/experiment_recorder' in nodes}
            if '/space_assembly/control/trajectory' in topics and len(topics)>=4:break
            if time.monotonic()>deadline:raise RuntimeError('记录器30秒内未就绪；未发送轨迹')
            time.sleep(.1)
        # Reuse the recorder's loaded experiment snapshot. The existing sender
        # handles controller readiness and waits for each segmented episode.
        sender=subprocess.Popen(['rosrun','space_assembly_runtime','planner_command_sender','_trajectory:=spiral_collection_experiment','_interface_namespace:=/space_assembly','_experiment_config_root:=/space_assembly/recording_config/experiment'],start_new_session=True)
        motion_started=True
        deadline=time.monotonic()+args.timeout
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
