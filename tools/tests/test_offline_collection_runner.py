import importlib.util
from pathlib import Path
from types import SimpleNamespace
import sys
import unittest
from unittest.mock import Mock,patch

spec=importlib.util.spec_from_file_location('runner',Path(__file__).resolve().parents[1]/'run_offline_collection.py')
runner=importlib.util.module_from_spec(spec);spec.loader.exec_module(runner)

class RunnerLifecycle(unittest.TestCase):
    def run_case(self,mode):
        recorder=Mock();recorder.poll.return_value=None
        sender=Mock();sender.returncode=0
        sender.poll.side_effect=KeyboardInterrupt() if mode=='interrupt' else [None,0]
        processes=[];cancel=Mock();stopped=[]
        def launch(cmd,**kwargs):
            processes.append(cmd)
            return recorder if len(processes)==1 else sender
        def state():
            if not processes:return (1,'',[[],[],[]])
            nodes=[] if mode=='recorder_lost' and len(processes)>1 else ['/experiment_recorder']
            return (1,'',[[],[(t,nodes) for t in ['/space_assembly/control/trajectory','wrench','state','franka']],[]])
        master=SimpleNamespace(getSystemState=state)
        rospy=SimpleNamespace(init_node=Mock(),get_name=lambda:'/offline_collection_runner_test',get_master=lambda:master,Publisher=lambda *a,**k:cancel,signal_shutdown=Mock())
        modules={'rospy':rospy,'std_msgs':SimpleNamespace(),'std_msgs.msg':SimpleNamespace(Empty=type('Empty',(),{}))}
        with patch.dict(sys.modules,modules),patch.object(sys,'argv',['runner']),patch.object(runner.subprocess,'Popen',side_effect=launch),patch.object(runner,'stop',side_effect=lambda p:stopped.append(p)),patch.object(runner.time,'sleep'),patch.object(runner.signal,'signal'):
            if mode=='interrupt':
                with self.assertRaises(KeyboardInterrupt):runner.main()
            elif mode=='recorder_lost':
                with self.assertRaises(RuntimeError):runner.main()
            else:runner.main()
        self.assertEqual(len(processes),2)
        self.assertEqual(stopped,[sender,recorder])
        self.assertEqual(cancel.publish.call_count,0 if mode=='normal' else 1)
        self.assertIn('_experiment_config_root:=/space_assembly/recording_config/experiment',processes[1])
    def test_normal_cleanup(self):self.run_case('normal')
    def test_interrupt_cancels_and_closes(self):self.run_case('interrupt')
    def test_recorder_loss_cancels_and_closes(self):self.run_case('recorder_lost')

if __name__=='__main__':unittest.main()
