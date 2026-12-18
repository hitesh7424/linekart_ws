import importlib.util
import subprocess
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

WS_SRC = Path(__file__).resolve().parents[3]
COMMON_SRC = WS_SRC / 'common'
ROBOTS_SRC = WS_SRC / 'robots'
DIFF_SRC = ROBOTS_SRC / 'robo_diff'


class TestWorkspaceIntegration(unittest.TestCase):
    def test_python_scripts_compile(self):
        scripts = [
            DIFF_SRC / 'robo_diff_control' / 'scripts' / 'safety_controller.py',
            DIFF_SRC / 'robo_diff_docking' / 'scripts' / 'docking_server.py',
            COMMON_SRC / 'robo_mapping' / 'scripts' / 'slam_map_sync.py',
            DIFF_SRC / 'robo_diff_perception' / 'scripts' / 'aruco_detector.py',
            DIFF_SRC / 'robo_diff_perception' / 'scripts' / 'line_detector.py',
            DIFF_SRC / 'robo_diff_perception' / 'scripts' / 'stereo_depth.py',
            DIFF_SRC / 'robo_diff_teleop' / 'scripts' / 'teach_pendant.py',
            DIFF_SRC / 'robo_diff_web_bridge' / 'scripts' / 'web_control.py',
            DIFF_SRC / 'robo_diff_navigation' / 'scripts' / 'nav_safety_bridge.py',
        ]
        for script in scripts:
            self.assertTrue(script.is_file(), f'Missing script: {script}')
            res = subprocess.run(['python3', '-m', 'py_compile', str(script)], capture_output=True, text=True)
            self.assertEqual(res.returncode, 0, f'py_compile failed for {script}: {res.stderr}')

    def test_yaml_configs_valid(self):
        yamls = [
            DIFF_SRC / 'robo_diff_control' / 'config' / 'control.yaml',
            DIFF_SRC / 'robo_diff_description' / 'config' / 'robot_modules.yaml',
            DIFF_SRC / 'robo_diff_docking' / 'config' / 'docking_stations.yaml',
            DIFF_SRC / 'robo_diff_localization' / 'config' / 'ekf.yaml',
            COMMON_SRC / 'robo_mapping' / 'config' / 'mapper_params_online_async.yaml',
            COMMON_SRC / 'robo_mapping' / 'maps' / 'room.yaml',
            COMMON_SRC / 'robo_mapping' / 'maps' / 'empty.yaml',
            COMMON_SRC / 'robo_mapping' / 'maps' / 'room_map.yaml',
            DIFF_SRC / 'robo_diff_navigation' / 'config' / 'nav2_params.yaml',
            DIFF_SRC / 'robo_diff_perception' / 'config' / 'aruco_detector.yaml',
            DIFF_SRC / 'robo_diff_perception' / 'config' / 'line_detector.yaml',
            DIFF_SRC / 'robo_diff_perception' / 'config' / 'stereo_depth.yaml',
            DIFF_SRC / 'robo_diff_teleop' / 'config' / 'teleop.yaml',
        ]
        for yml in yamls:
            self.assertTrue(yml.is_file(), f'Missing YAML: {yml}')
            data = yaml.safe_load(yml.read_text(encoding='utf-8'))
            self.assertIsInstance(data, dict)
            self.assertGreater(len(data), 0, f'Empty YAML: {yml}')

    def test_xacro_and_urdf_valid(self):
        xacro_file = DIFF_SRC / 'robo_diff_description' / 'urdf' / 'robo.urdf.xacro'
        res = subprocess.run(['/opt/ros/lyrical/bin/xacro', str(xacro_file)], capture_output=True, text=True)
        self.assertEqual(res.returncode, 0, f'xacro failed: {res.stderr}')
        self.assertIn('<robot name="robo_diff"', res.stdout)
        self.assertIn('camera_left_optical_frame', res.stdout)
        self.assertIn('camera_right_optical_frame', res.stdout)
        self.assertIn('top_plate_link', res.stdout)
        self.assertIn('ir_sensor_link', res.stdout)

        res_bare = subprocess.run(
            ['/opt/ros/lyrical/bin/xacro', str(xacro_file), 'enable_top_plate:=false', 'enable_ir_module:=false'],
            capture_output=True, text=True,
        )
        self.assertEqual(res_bare.returncode, 0, f'xacro bare failed: {res_bare.stderr}')
        self.assertNotIn('top_plate_link', res_bare.stdout)
        self.assertNotIn('ir_sensor_link', res_bare.stdout)

    def test_launch_files_loadable(self):
        launches = [
            COMMON_SRC / 'robo_bringup' / 'launch' / 'bringup.launch.py',
            COMMON_SRC / 'robo_bringup' / 'launch' / 'diff.launch.py',
            DIFF_SRC / 'robo_diff_control' / 'launch' / 'control.launch.py',
            DIFF_SRC / 'robo_diff_description' / 'launch' / 'display.launch.py',
            DIFF_SRC / 'robo_diff_docking' / 'launch' / 'docking.launch.py',
            COMMON_SRC / 'robo_gazebo' / 'launch' / 'gazebo.launch.py',
            DIFF_SRC / 'robo_diff_localization' / 'launch' / 'localization.launch.py',
            COMMON_SRC / 'robo_mapping' / 'launch' / 'mapping.launch.py',
            DIFF_SRC / 'robo_diff_navigation' / 'launch' / 'navigation.launch.py',
            DIFF_SRC / 'robo_diff_perception' / 'launch' / 'perception.launch.py',
            DIFF_SRC / 'robo_diff_teleop' / 'launch' / 'teach_pendant.launch.py',
            DIFF_SRC / 'robo_diff_web_bridge' / 'launch' / 'web_control.launch.py',
        ]
        for lf in launches:
            self.assertTrue(lf.is_file(), f'Missing launch file: {lf}')
            spec = importlib.util.spec_from_file_location(lf.stem, lf)
            mod = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(mod)
            ld = mod.generate_launch_description()
            self.assertIsNotNone(ld)

    def test_no_gazebo_control_dependency_or_cycles(self):
        gz_pkg = ET.parse(COMMON_SRC / 'robo_gazebo' / 'package.xml').getroot()
        gz_deps = {el.text.strip() for el in gz_pkg.findall('exec_depend') if el.text}
        self.assertNotIn('robo_diff_control', gz_deps)

        graph = {}
        for pkg_xml in WS_SRC.rglob('package.xml'):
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

    def test_unknown_world_map_selection_rejected(self):
        res = subprocess.run(
            [
                'bash', '-c',
                'source /opt/ros/lyrical/setup.bash && source /home/hitesh/robo_ws/install/setup.bash && '
                'python3 -c "'
                'import importlib.util; '
                'from launch import LaunchContext; '
                'spec = importlib.util.spec_from_file_location(\\"b\\", \\"' + str(COMMON_SRC / 'robo_bringup' / 'launch' / 'diff.launch.py') + '\\"); '
                'm = importlib.util.module_from_spec(spec); spec.loader.exec_module(m); '
                'ld = m.generate_launch_description(); '
                'ctx = LaunchContext(); '
                'ctx.launch_configurations[\\"mode\\"] = \\"navigation\\"; '
                'ctx.launch_configurations[\\"world\\"] = \\"/tmp/nonexistent_custom_world.sdf\\"; '
                '[a.execute(ctx) for a in ld.entities]"',
            ],
            capture_output=True,
            text=True,
        )
        self.assertNotEqual(res.returncode, 0, 'Expected RuntimeError for unknown world without map')
        self.assertIn('nonexistent_custom_world', res.stderr + res.stdout)

    def test_safety_controller_runtime_guards(self):
        res = subprocess.run(
            [
                'bash', '-c',
                'source /opt/ros/lyrical/setup.bash && source /home/hitesh/robo_ws/install/setup.bash && '
                'python3 -c "'
                'import importlib.util, math, time, rclpy; '
                'from geometry_msgs.msg import Twist; '
                'from nav_msgs.msg import Odometry; '
                'from sensor_msgs.msg import Imu, JointState, LaserScan; '
                'from std_msgs.msg import String; '
                'spec = importlib.util.spec_from_file_location(\\"sc\\", \\"' + str(DIFF_SRC / 'robo_diff_control' / 'scripts' / 'safety_controller.py') + '\\"); '
                'm = importlib.util.module_from_spec(spec); spec.loader.exec_module(m); '
                'rclpy.init(); '
                'node = m.SafetyController(); '
                'od = Odometry(); node._on_odom(od); '
                'js = JointState(); js.name = [\\"top_plate_joint\\"]; js.position = [0.0]; node._on_joints(js); '
                'node._tick(); '
                'assert node.mode == m.OperatingMode.MANUAL, f\\"expected MANUAL got {node.mode}\\"; '
                'node._on_mode_req(String(data=\\"AUTONOMOUS\\")); '
                'assert node.mode == m.OperatingMode.MANUAL, \\"AUTONOMOUS must be rejected without scan/imu/loc\\"; '
                'node._on_scan(LaserScan()); node._on_imu(Imu()); node._on_localization(od); '
                'node._on_mode_req(String(data=\\"AUTONOMOUS\\")); '
                'assert node.mode == m.OperatingMode.AUTONOMOUS; '
                'node.scan_at = -math.inf; node._tick(); '
                'assert node.mode == m.OperatingMode.FAULT and node.fault_latched; '
                'tw = Twist(); tw.linear.x = 0.2; node._on_cmd(\\"teleop\\", tw); '
                'assert node.cmd_sources[\\"teleop\\"][2] == -math.inf, \\"stale cmd buffered during FAULT\\"; '
                'ok, _ = node._reset_fault(); assert ok; '
                'assert node.mode == m.OperatingMode.MANUAL; '
                'node._on_mode_req(String(data=\\"IDLE\\")); node._tick(); '
                'assert node.mode == m.OperatingMode.IDLE, \\"IDLE must persist\\"; '
                'node._on_mode_req(String(data=\\"MANUAL\\")); '
                'sc = LaserScan(); sc.angle_min = -0.1; sc.angle_increment = 0.1; sc.range_min = 0.05; sc.range_max = 8.0; sc.ranges = [0.18, 0.18, 0.18]; '
                'node._on_scan(sc); '
                'tw.linear.x = 0.2; tw.angular.z = 0.4; node._on_cmd(\\"teleop\\", tw); node._tick(); '
                'assert node.out_vx == 0.0 and node.out_wz > 0.0, f\\"expected forward stop + turn allowed, got vx={node.out_vx} wz={node.out_wz}\\"; '
                'node.destroy_node(); rclpy.shutdown()"',
            ],
            capture_output=True,
            text=True,
        )
        self.assertEqual(res.returncode, 0, f'SafetyController runtime test failed: {res.stdout}\n{res.stderr}')


if __name__ == '__main__':
    unittest.main()
