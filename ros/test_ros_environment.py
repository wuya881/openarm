import os
from pathlib import Path
import shutil
import subprocess
import unittest


class RosEnvironmentTests(unittest.TestCase):
    def shell(self, script, values):
        bash = shutil.which('bash') or 'C:/Program Files/Git/bin/bash.exe'
        if not Path(bash).exists():self.skipTest('Bash unavailable')
        env=dict(os.environ,MSYS2_ENV_CONV_EXCL='*',**values)
        helper=str(Path(__file__).with_name('ros_environment.sh').resolve()).replace('\\','/')
        return subprocess.run([bash,'--noprofile','--norc','-c','source "$1"; '+script,'environment-test',helper],
                              env=env,stdout=subprocess.PIPE,stderr=subprocess.PIPE,universal_newlines=True)

    def test_existing_overlay_does_not_lose_priority_when_workspaces_are_resourced(self):
        script='''
openarm_clear_ros_paths /task/ros /task/ros2_ws/install /task/official/install
prepend_unique(){ case ":${AMENT_PREFIX_PATH-}:" in *":$1:"*) ;; *) export AMENT_PREFIX_PATH="$1${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}";; esac; }
prepend_unique /task/ros
prepend_unique /task/ros2_ws/install/openarm_hardware
prepend_unique /task/official/install/openarm_hardware
printf '%s' "$AMENT_PREFIX_PATH"
'''
        result=self.shell(script,{'AMENT_PREFIX_PATH':'/task/official/install/openarm_hardware:/task/ros2_ws/install/openarm_hardware:/keep/vendor'})
        self.assertEqual(result.returncode,0,result.stderr)
        self.assertEqual(result.stdout.split(':')[0],'/task/official/install/openarm_hardware')
        self.assertIn('/keep/vendor',result.stdout)

    def test_paths_are_cleared_consistently_but_unrelated_entries_are_preserved(self):
        result=self.shell('''openarm_clear_ros_paths /task/ros /task/ros2_ws/install /task/official/install
printf '%s\\n' "$PYTHONPATH" "$LD_LIBRARY_PATH" "$AMENT_PREFIX_PATH"
''',{'PYTHONPATH':'/keep/sdk:/task/official/install/driver/lib/python3.10/site-packages',
     'LD_LIBRARY_PATH':'/task/ros/lib:/keep/cuda','AMENT_PREFIX_PATH':'/task/ros2_ws/install/pkg:/keep/vendor'})
        self.assertEqual(result.returncode,0,result.stderr)
        self.assertEqual(result.stdout.strip().splitlines(),['/keep/sdk','/keep/cuda','/keep/vendor'])

    def test_prefix_lookalikes_are_not_removed(self):
        result=self.shell('''openarm_clear_ros_paths /task/ros
printf '%s' "$AMENT_PREFIX_PATH"
''',{'AMENT_PREFIX_PATH':'/task/ros-extra:/task/ros/lib:/task/ros'})
        self.assertEqual(result.stdout,'/task/ros-extra')


if __name__=='__main__':unittest.main()
