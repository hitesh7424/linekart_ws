import importlib.util
import subprocess
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

WS_SRC = Path(__file__).resolve().parents[2]


class TestWorkspaceIntegration(unittest.TestCase):
    def test_python_scripts_compile(self):
        scripts = [
            WS_SRC / 'robo_control' / 'scripts' / 'safety_controller.py',
            WS_SRC / 'robo_mapping' / 'scripts' / 'slam_map_sync.py',
            WS_SRC / 'robo_perception' / 'scripts' / 'stereo_depth.py',
            WS_SRC / 'robo_teleop' / 'scripts' / 'teach_pendant.py',
            WS_SRC / 'robo_web_bridge' / 'scripts' / 'web_control.py',
            WS_SRC / 'robo_navigation' / 'scripts' / 'nav_safety_bridge.py',
        ]
        for script in scripts:
            self.assertTrue(script.is_file(), f'Missing script: {script}')
            res = subprocess.run(['python3', '-m', 'py_compile', str(script)], capture_output=True, text=True)
            self.assertEqual(res.returncode, 0, f'py_compile failed for {script}: {res.stderr}')

    def test_yaml_configs_valid(self):
        yamls = [
            WS_SRC / 'robo_control' / 'config' / 'control.yaml',
            WS_SRC / 'robo_localization' / 'config' / 'ekf.yaml',
            WS_SRC / 'robo_mapping' / 'config' / 'mapper_params_online_async.yaml',
            WS_SRC / 'robo_mapping' / 'maps' / 'room.yaml',
            WS_SRC / 'robo_mapping' / 'maps' / 'empty.yaml',
            WS_SRC / 'robo_mapping' / 'maps' / 'room_map.yaml',
            WS_SRC / 'robo_navigation' / 'config' / 'nav2_params.yaml',
            WS_SRC / 'robo_perception' / 'config' / 'stereo_depth.yaml',
            WS_SRC / 'robo_teleop' / 'config' / 'teleop.yaml',
        ]
        for yml in yamls:
            self.assertTrue(yml.is_file(), f'Missing YAML: {yml}')
            data = yaml.safe_load(yml.read_text(encoding='utf-8'))
            self.assertIsInstance(data, dict)
            self.assertGreater(len(data), 0, f'Empty YAML: {yml}')

    def test_xacro_and_urdf_valid(self):
        xacro_file = WS_SRC / 'robo_description' / 'urdf' / 'robo.urdf.xacro'
        res = subprocess.run(['/opt/ros/lyrical/bin/xacro', str(xacro_file)], capture_output=True, text=True)
        self.assertEqual(res.returncode, 0, f'xacro failed: {res.stderr}')
        self.assertIn('<robot name="robo"', res.stdout)
        self.assertIn('camera_left_optical_frame', res.stdout)
        self.assertIn('camera_right_optical_frame', res.stdout)

    def test_launch_files_loadable(self):
        launches = [
            WS_SRC / 'robo_bringup' / 'launch' / 'bringup.launch.py',
            WS_SRC / 'robo_control' / 'launch' / 'control.launch.py',
            WS_SRC / 'robo_description' / 'launch' / 'display.launch.py',
            WS_SRC / 'robo_gazebo' / 'launch' / 'gazebo.launch.py',
            WS_SRC / 'robo_localization' / 'launch' / 'localization.launch.py',
            WS_SRC / 'robo_mapping' / 'launch' / 'mapping.launch.py',
            WS_SRC / 'robo_navigation' / 'launch' / 'navigation.launch.py',
            WS_SRC / 'robo_perception' / 'launch' / 'perception.launch.py',
            WS_SRC / 'robo_teleop' / 'launch' / 'teach_pendant.launch.py',
            WS_SRC / 'robo_web_bridge' / 'launch' / 'web_control.launch.py',
        ]
        for lf in launches:
            self.assertTrue(lf.is_file(), f'Missing launch file: {lf}')
            spec = importlib.util.spec_from_file_location(lf.stem, lf)
            mod = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(mod)
            ld = mod.generate_launch_description()
            self.assertIsNotNone(ld)

    def test_no_gazebo_control_dependency_or_cycles(self):
        gz_pkg = ET.parse(WS_SRC / 'robo_gazebo' / 'package.xml').getroot()
        gz_deps = {el.text.strip() for el in gz_pkg.findall('exec_depend') if el.text}
        self.assertNotIn('robo_control', gz_deps)

        graph = {}
        for pkg_xml in WS_SRC.glob('*/package.xml'):
            root = ET.parse(pkg_xml).getroot()
            name = root.findtext('name').strip()
            deps = {el.text.strip() for el in root.findall('exec_depend') if el.text and el.text.strip().startswith('robo_')}
            graph[name] = deps

        visiting, visited = set(), set()

        def dfs(node):
            self.assertNotIn(node, visiting, f'Circular dependency involving {node}')
            if node in visited:
                return
            visiting.add(node)
            for dep in graph.get(node, ()):
                dfs(dep)
            visiting.remove(node)
            visited.add(node)

        for pkg in graph:
            dfs(pkg)


if __name__ == '__main__':
    unittest.main()
