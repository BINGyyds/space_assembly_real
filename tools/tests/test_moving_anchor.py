"""Compile the actual numerical kernel/generator without launching ROS or hardware.

Only ROS-independent Lie and interpolation definitions are extracted verbatim
from geometry.cpp. This does not replace a catkin build of the ROS task node.
Set EIGEN3_INCLUDE when Eigen is installed outside /usr/include/eigen3.
"""
from pathlib import Path
import os,shutil,subprocess,tempfile,unittest
ROOT=Path(__file__).resolve().parents[2]

def lie_subset(text):
    end=text.index('} // namespace lie_group')+len('} // namespace lie_group')
    return text[:text.index('}',end)+1]+'\n'

def function(text,name):
    start=text.index(name);brace=text.index('{',start);depth=0
    for i in range(brace,len(text)):
        depth+=(text[i]=='{')-(text[i]=='}')
        if depth==0:return text[start:i+1]
    raise ValueError('unclosed source function')

class MovingAnchor(unittest.TestCase):
    def test_native_kernel_and_generator(self):
        compiler=shutil.which(os.environ.get('CXX','g++'))
        eigen=Path(os.environ.get('EIGEN3_INCLUDE','/usr/include/eigen3'))
        if not compiler or not (eigen/'Eigen/Core').exists():
            self.skipTest('C++ compiler/Eigen unavailable; set CXX and EIGEN3_INCLUDE')
        common=ROOT/'src/space_assembly_common';est=ROOT/'src/space_assembly_estimation'
        with tempfile.TemporaryDirectory() as tmp:
            p=Path(tmp);inc=p/'include/space_assembly_common';inc.mkdir(parents=True)
            h=lie_subset((common/'include/space_assembly_common/geometry.h').read_text())
            h+='namespace space_assembly_common { namespace transformations { Eigen::Matrix4d interpolateTransform(const Eigen::Matrix4d&,const Eigen::Matrix4d&,double); }}\n'
            (inc/'geometry.h').write_text(h)
            full=(common/'src/geometry.cpp').read_text()
            (p/'geometry.cpp').write_text(lie_subset(full)+'namespace space_assembly_common { namespace transformations {\n'+function(full,'Eigen::Matrix4d interpolateTransform(')+'\n}}\n')
            command=[compiler,'-std=c++17','-O2','-Wall','-Wextra','-I'+str(eigen),'-I'+str(p/'include'),'-I'+str(est/'include'),str(p/'geometry.cpp'),str(est/'src/research_anchored_step.cpp'),str(est/'src/wrench_reference.cpp'),str(est/'tests/test_moving_anchor.cpp'),'-o',str(p/'test')]
            build=subprocess.run(command,capture_output=True,text=True)
            self.assertEqual(build.returncode,0,build.stderr)
            result=subprocess.run([str(p/'test')],capture_output=True,text=True)
            self.assertEqual(result.returncode,0,result.stdout+result.stderr)
            self.assertIn('10+2 hold passed',result.stdout)

if __name__=='__main__':unittest.main()
