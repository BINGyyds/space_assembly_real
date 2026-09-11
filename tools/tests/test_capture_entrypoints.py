"""Entry validation uses a fake launcher; no ROS nodes or robot commands."""
import importlib.util,os,json,subprocess,tempfile,unittest
from unittest.mock import patch
from pathlib import Path
TREE=Path(__file__).resolve().parents[2]
spec=importlib.util.spec_from_file_location('matrix_entry',TREE/'tools/run_target_matrix.py');matrix=importlib.util.module_from_spec(spec);spec.loader.exec_module(matrix)
class EntryTests(unittest.TestCase):
    def setUp(self):
        self.env_patch=patch.dict(os.environ,{"CONTACT_FIELD_INSTALLATION_ID":"","CONTACT_FIELD_PYTHON":"/opt/contact_field_env/bin/python"})
        self.env_patch.start();self.addCleanup(self.env_patch.stop)
    def test_container_defaults_and_explicit_override(self):
        with patch.dict(os.environ,{"CONTACT_FIELD_INSTALLATION_ID":"hardware_20260909"}):
            args=['experiment_variant:=rac_only','bias_set:=target_matrix','bias_id:=B00']
            result=self.invoke(*args)
            self.assertEqual(result.returncode,0,result.stderr)
            self.assertIn('contact_field_installation_id:=hardware_20260909',result.stdout)
            self.assertIn('contact_field_python:=/opt/contact_field_env/bin/python',result.stdout)
            override=self.invoke(*args,'contact_field_python:=/custom/python')
            self.assertEqual(override.stdout.count('contact_field_python:='),1)
            self.assertIn('contact_field_python:=/custom/python',override.stdout)
            self.assertNotEqual(self.invoke(*args,'contact_field_installation_id:=wrong').returncode,0)
            opts=matrix.parse_arguments(['experiment_variant:=rac_only','dry_run:=true'])
            self.assertIn('contact_field_installation_id:=hardware_20260909',opts['research_arguments'])
            self.assertIn('contact_field_python:=/opt/contact_field_env/bin/python',opts['research_arguments'])
    def invoke(self,*args):
        with tempfile.TemporaryDirectory() as td:
            fake=Path(td)/'roslaunch';fake.write_text('#!/bin/sh\nprintf "%s\\n" "$@"\n');fake.chmod(0o755)
            return subprocess.run(['bash',str(TREE/'tools/run_experiment.sh'),*args],env=dict(os.environ,PATH=td+os.pathsep+os.environ['PATH']),capture_output=True,text=True)
    def test_roles_bind_algorithms_and_require_model_identity(self):
        for role in ['compliance','pcf_compliance','rac_only','pcf_rac']:
            args=['experiment_variant:='+role,'bias_set:=target_matrix','bias_id:=B00']
            if role!='compliance':
                self.assertNotEqual(self.invoke(*args).returncode,0)
                args+=['contact_field_installation_id:=hardware_20260909']
            self.assertEqual(self.invoke(*args).returncode,0)
            for extra in ['capture_controller:=wgra','contact_field_k60:=false','registration_knn_neighbors:=20']:
                self.assertNotEqual(self.invoke(*args,extra).returncode,0)
    def test_old_names_and_duplicate_parameters_rejected(self):
        for role in ['benchmark','nr_cmr','wgra_only','nr_cmr_wgc']:
            self.assertNotEqual(self.invoke('experiment_variant:='+role,'bias_set:=target_matrix','bias_id:=B00').returncode,0)
        self.assertNotEqual(self.invoke('experiment_variant:=compliance','bias_set:=target_matrix','bias_id:=B00','bias_id:=B01').returncode,0)
    def test_matrix_uses_same_four_system_identity(self):
        for role in ['compliance','pcf_compliance','rac_only','pcf_rac']:
            args=['experiment_variant:='+role,'dry_run:=true']
            if role!='compliance':args+=['contact_field_installation_id:=hardware_20260909']
            o=matrix.parse_arguments(args)
            self.assertEqual(o['contact_field_k60'],role!='compliance')
            self.assertEqual(o['capture_controller'],'registration_anchor' if role in ['rac_only','pcf_rac'] else 'none')
            self.assertEqual(o['run_suffix'],'')
            self.assertGreaterEqual(o['post_terminal_duration'],2.2)
            with self.assertRaises(ValueError):matrix.parse_arguments(args+['capture_controller:=wgra'])
    def test_old_run_directory_cannot_be_mistaken_for_new(self):
        with tempfile.TemporaryDirectory() as td:
            root=Path(td);old=root/'date_nr_cmr_wgc_target_matrix_B00';old.mkdir()
            (old/'metadata.yaml').write_text('experiment_variant: nr_cmr_wgc\nbias_set: target_matrix\nbias_id: B00\n')
            self.assertIsNone(matrix.find_run_directory(root,'pcf_rac','B00',str(old),0))
if __name__=='__main__':unittest.main()
