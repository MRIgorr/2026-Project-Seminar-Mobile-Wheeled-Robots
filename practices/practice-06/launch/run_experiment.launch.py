import argparse
import csv
import json
import math
import os
import shutil
import signal
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path


ROUTE = (
    (2.20, -0.85, 0.0),
    (0.0, 1.62, 0.0),
    (-2.20, -0.85, 0.0),
    (0.0, -1.65, 0.0),
)
NS_PER_SEC = 1_000_000_000
ACTION = '/navigate_through_poses'
RECORDER = 'rosbag2_recorder'


def generate_launch_description():
    from launch import LaunchDescription
    from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, RegisterEventHandler
    from launch.event_handlers import OnProcessExit
    from launch.events import Shutdown
    from launch.substitutions import LaunchConfiguration

    settings = (
        ('runs', '--runs', '1', 'Number of fresh simulations'),
        ('simulation_mode', '--simulation-mode', 'realtime', 'Webots mode'),
        ('use_rviz', '--use-rviz', 'true', 'Start RViz for each simulation'),
        ('limit', '--limit', '180.0', 'Simulation seconds per run'),
        ('wall_timeout', '--wall-timeout', '300.0', 'Wall-clock seconds per navigation task'),
        ('startup_timeout', '--startup-timeout', '60.0', 'Wall-clock seconds per startup stage'),
        ('radius', '--radius', '0.30', 'GT waypoint radius in meters'),
        ('results_dir', '--results', 'results', 'Directory for result files'),
        ('gt_frame', '--gt-frame', 'base_link_gt', 'GT child frame on /tf'),
        ('gt_parent', '--gt-parent', 'map', 'GT parent frame aligned with map'),
        ('gt_topic', '--gt-topic', '', 'Optional GT PoseStamped or Odometry topic'),
        ('collision_topic', '--collision-topic', '/ground_truth/collision', 'Ground-truth Bool topic'),
    )
    arguments = [DeclareLaunchArgument(
        'simulation_launch', description='Filename of the main simulation launch in practice_06',
    )]
    command = [sys.executable, '-u', str(Path(__file__).resolve()),
               '--launch', LaunchConfiguration('simulation_launch')]
    for name, flag, default, description in settings:
        arguments.append(DeclareLaunchArgument(name, default_value=default, description=description))
        command.append([flag + '=', LaunchConfiguration(name)])

    experiment = ExecuteProcess(
        cmd=command,
        name='practice_06_experiment',
        output='screen',
        sigterm_timeout='45',
        sigkill_timeout='5',
    )

    def finish_experiment(event, _context):
        return [EmitEvent(event=Shutdown(reason=f'Experiment finished with exit code {event.returncode}'))]

    return LaunchDescription([
        *arguments,
        RegisterEventHandler(OnProcessExit(target_action=experiment, on_exit=finish_experiment)),
        experiment,
    ])


def parse_args():
    parser = argparse.ArgumentParser(
        description='Run repeatable Webots/Nav2 experiments and save a bag, GT CSV and verdict.'
    )
    parser.add_argument('--launch', required=True, help='Main launch filename in practice_06')
    parser.add_argument('--runs', type=int, default=1)
    parser.add_argument('--simulation-mode', choices=('realtime', 'fast'), default='realtime')
    parser.add_argument('--use-rviz', choices=('true', 'false'), default='true')
    parser.add_argument('--limit', type=float, default=180.0, help='Simulation seconds per run')
    parser.add_argument('--wall-timeout', type=float, default=300.0,
                        help='Wall-clock seconds allowed for the action')
    parser.add_argument('--startup-timeout', type=float, default=60.0,
                        help='Wall-clock seconds allowed per startup stage')
    parser.add_argument('--radius', type=float, default=0.30, help='GT waypoint radius in meters')
    parser.add_argument('--results', type=Path, default=Path('results'))
    parser.add_argument('--gt-frame', default='base_link_gt', help='GT child frame on /tf')
    parser.add_argument('--gt-parent', default='map', help='GT frame aligned with the route in map')
    parser.add_argument('--gt-topic', help='Use a GT PoseStamped or Odometry topic instead of /tf')
    parser.add_argument('--collision-topic', default='/ground_truth/collision',
                        help='std_msgs/Bool, published regularly including when clear')
    args = parser.parse_args()
    args.gt_topic = args.gt_topic or None
    if Path(args.launch).name == Path(__file__).name:
        parser.error('Choose the main simulation launch, not run_experiment.launch.py')
    timeouts = (args.limit, args.wall_timeout, args.startup_timeout)
    if args.runs < 1 or any(not math.isfinite(value) or value <= 0 for value in timeouts):
        parser.error('Run count and timeouts must be positive')
    if not math.isfinite(args.radius) or args.radius < 0.25:
        parser.error('GT radius must be at least 0.25 m')
    for topic in (args.gt_topic, args.collision_topic):
        if topic is not None and not topic.startswith('/'):
            parser.error('Topic names must start with /')
    return args


def stamp_ns(stamp):
    return stamp.sec * NS_PER_SEC + stamp.nanosec


def start_process(command, log_path):
    with log_path.open('w', encoding='utf-8') as log:
        return subprocess.Popen(
            command, stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
            start_new_session=True,
        )


def stop_process(process):
    if process is None:
        return
    try:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            process.wait(timeout=12)
    except subprocess.TimeoutExpired:
        pass

    # The Webots controller wrappers can exit before their driver processes.
    try:
        os.killpg(process.pid, signal.SIGTERM)
        deadline = time.monotonic() + 4
        while time.monotonic() < deadline:
            process.poll()
            os.killpg(process.pid, 0)
            time.sleep(0.1)
        os.killpg(process.pid, signal.SIGKILL)
    except ProcessLookupError:
        pass

    try:
        process.wait(timeout=2)
    except subprocess.TimeoutExpired as exc:
        raise RuntimeError(f'Could not stop process group {process.pid}') from exc


def score_trajectory(samples, start_ns, end_ns, radius):
    reached = [None] * len(ROUTE)
    trajectory = []
    next_goal = 0
    if start_ns is None or end_ns is None:
        return trajectory, reached, False
    for timestamp, x, y in sorted(samples):
        if not start_ns <= timestamp <= end_ns:
            continue
        elapsed = (timestamp - start_ns) / NS_PER_SEC
        trajectory.append((elapsed, x, y))
        if next_goal < len(ROUTE):
            goal_x, goal_y, _ = ROUTE[next_goal]
            if math.hypot(x - goal_x, y - goal_y) <= radius:
                reached[next_goal] = elapsed
                next_goal += 1
    if not trajectory:
        return trajectory, reached, False
    elapsed, x, y = trajectory[-1]
    goal_x, goal_y, _ = ROUTE[-1]
    sample_age = (end_ns - start_ns) / NS_PER_SEC - elapsed
    return trajectory, reached, sample_age <= 0.5 and math.hypot(x - goal_x, y - goal_y) <= radius


def run_experiments(args, output_dir):
    import rclpy
    from action_msgs.msg import GoalStatus
    from geometry_msgs.msg import PoseStamped
    from lifecycle_msgs.msg import State
    from lifecycle_msgs.srv import GetState
    from nav2_msgs.action import NavigateThroughPoses
    from nav_msgs.msg import Odometry
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rclpy.signals import SignalHandlerOptions
    from rosgraph_msgs.msg import Clock
    from std_msgs.msg import Bool
    from tf2_msgs.msg import TFMessage

    class RunMonitor(Node):
        def __init__(self):
            super().__init__('practice_06_experiment')
            self.clock_ns = None
            self.clock_reset = False
            self.start_ns = None
            self.samples = []
            self.contact_samples = []
            self.last_contact = None
            self.gt_subscription = None
            self.active_requests = {}
            self.qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.create_subscription(Clock, '/clock', self.on_clock, self.qos)
            self.create_subscription(Bool, args.collision_topic, self.on_contact, 100)
            if not args.gt_topic:
                self.gt_subscription = self.create_subscription(TFMessage, '/tf', self.on_tf, self.qos)
            self.action = ActionClient(self, NavigateThroughPoses, ACTION)
            self.state_clients = [self.create_client(GetState, f'/{name}/get_state')
                                  for name in ('amcl', 'bt_navigator')]

        def on_clock(self, message):
            now = stamp_ns(message.clock)
            if self.start_ns is not None and self.clock_ns is not None and now < self.clock_ns:
                self.clock_reset = True
            self.clock_ns = now

        def on_contact(self, message):
            self.last_contact = message.data
            if self.start_ns is not None and self.clock_ns is not None:
                self.contact_samples.append((self.clock_ns, message.data))

        def save_pose(self, header, position):
            if header.frame_id.lstrip('/') != args.gt_parent.lstrip('/'):
                return
            timestamp = stamp_ns(header.stamp) or self.clock_ns
            if timestamp is not None and math.isfinite(position.x) and math.isfinite(position.y):
                self.samples.append((timestamp, position.x, position.y))

        def on_tf(self, message):
            for transform in message.transforms:
                if transform.child_frame_id.lstrip('/') == args.gt_frame.lstrip('/'):
                    self.save_pose(transform.header, transform.transform.translation)

        def on_pose(self, message):
            pose = message.pose.pose if isinstance(message, Odometry) else message.pose
            self.save_pose(message.header, pose.position)

        def prepare_gt_subscription(self):
            if self.gt_subscription is not None:
                return
            types = dict(self.get_topic_names_and_types()).get(args.gt_topic, [])
            if not types:
                return
            supported = {'geometry_msgs/msg/PoseStamped': PoseStamped, 'nav_msgs/msg/Odometry': Odometry}
            if len(types) != 1 or types[0] not in supported:
                raise RuntimeError(f'Unsupported GT type on {args.gt_topic}: {types}')
            self.gt_subscription = self.create_subscription(
                supported[types[0]], args.gt_topic, self.on_pose, self.qos,
            )

        def nav_ready(self):
            if not self.action.server_is_ready():
                return False
            for client in self.state_clients:
                if not client.service_is_ready():
                    return False
                request = self.active_requests.get(client)
                if request is None:
                    self.active_requests[client] = client.call_async(GetState.Request())
                    return False
                if not request.done():
                    return False
                if request.result().current_state.id != State.PRIMARY_STATE_ACTIVE:
                    del self.active_requests[client]
                    return False
            return True

        def ready(self):
            self.prepare_gt_subscription()
            return (self.clock_ns is not None and self.clock_ns > 0 and bool(self.samples)
                    and self.last_contact is not None and self.nav_ready())

        def close(self):
            self.action.destroy()
            self.destroy_node()

    def wait_for(monitor, predicate, timeout, message, processes=(), sim_limit=False):
        deadline = time.monotonic() + timeout
        while True:
            for name, process in processes:
                if process.poll() is not None:
                    raise RuntimeError(f'{name} exited with code {process.returncode}')
            if monitor.clock_reset:
                raise RuntimeError('The simulation clock reset during the run')
            if predicate():
                return
            if sim_limit and (monitor.clock_ns - monitor.start_ns) / NS_PER_SEC >= args.limit:
                raise RuntimeError('Simulation time limit exceeded')
            if time.monotonic() >= deadline:
                raise RuntimeError(message)
            rclpy.spin_once(monitor, timeout_sec=0.05)

    def make_goal():
        goal = NavigateThroughPoses.Goal()
        for x, y, yaw in ROUTE:
            pose = PoseStamped()
            pose.header.frame_id = 'map'
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.orientation.z = math.sin(yaw / 2)
            pose.pose.orientation.w = math.cos(yaw / 2)
            goal.poses.append(pose)
        return goal

    def run_one(run_dir):
        run_dir.mkdir()
        monitor = RunMonitor()
        launch = bag = goal_handle = None
        end_ns = status = error_code = None
        failure = None
        interrupted = False
        gt_source = args.gt_topic or f'/tf {args.gt_parent} -> {args.gt_frame}'
        bag_dir = run_dir / 'bag'
        try:
            launch = start_process(
                ['ros2', 'launch', 'practice_06', args.launch,
                 f'mode:={args.simulation_mode}', f'use_rviz:={args.use_rviz}'],
                run_dir / 'launch.log',
            )
            processes = [('Launch', launch)]
            wait_for(monitor, monitor.ready, args.startup_timeout,
                     f'Startup timeout: need /clock, active AMCL/Nav2, GT ({gt_source}) '
                     f'and Bool messages on {args.collision_topic}', processes)
            topics = list(dict.fromkeys([
                '/clock', '/tf', '/tf_static', '/map', args.collision_topic,
                args.gt_topic or '/tf',
            ]))
            bag = start_process(
                ['ros2', 'bag', 'record', '--use-sim-time', '--output', str(bag_dir), *topics],
                run_dir / 'bag.log',
            )
            processes.append(('Recorder', bag))

            def recorder_ready():
                return all(any(endpoint.node_name == RECORDER for endpoint in
                               monitor.get_subscriptions_info_by_topic(topic)) for topic in topics)

            wait_for(monitor, recorder_ready, args.startup_timeout,
                     'Rosbag did not subscribe to the requested topics. See bag.log', processes)
            previous_clock = monitor.clock_ns
            wait_for(monitor, lambda: monitor.clock_ns > previous_clock, 5,
                     'No new /clock ticks after recorder startup', processes)
            if monitor.last_contact:
                raise RuntimeError('The robot is already in contact at startup')

            monitor.start_ns = monitor.clock_ns
            sent = monitor.action.send_goal_async(make_goal())
            wait_for(monitor, sent.done, 10, 'Nav2 did not answer the goal', processes, sim_limit=True)
            goal_handle = sent.result()
            if not goal_handle.accepted:
                raise RuntimeError('Nav2 rejected the goal')
            result = goal_handle.get_result_async()
            wait_for(monitor, result.done, args.wall_timeout,
                     'Wall-clock timeout waiting for the result', processes, sim_limit=True)
            end_ns = monitor.clock_ns
            status = result.result().status
            error_code = getattr(result.result().result, 'error_code', None)
            drain_until = time.monotonic() + 0.25
            while time.monotonic() < drain_until:
                rclpy.spin_once(monitor, timeout_sec=0.05)
        except (RuntimeError, OSError) as exc:
            failure = str(exc)
        except KeyboardInterrupt:
            failure = 'Interrupted by user'
            interrupted = True
        finally:
            if end_ns is None and monitor.start_ns is not None:
                end_ns = monitor.clock_ns
            if goal_handle is not None and goal_handle.accepted and status is None:
                try:
                    goal_handle.cancel_goal_async()
                except RuntimeError:
                    pass
            for process in (bag, launch):
                try:
                    stop_process(process)
                except (RuntimeError, OSError) as exc:
                    failure = f'{failure}; {exc}' if failure else str(exc)
            monitor.close()

        trajectory, reached, final_reached = score_trajectory(
            monitor.samples, monitor.start_ns, end_ns, args.radius,
        )
        contacts = [(timestamp - monitor.start_ns, contact)
                    for timestamp, contact in monitor.contact_samples
                    if monitor.start_ns is not None and end_ns is not None
                    and monitor.start_ns <= timestamp <= end_ns]
        elapsed = ((end_ns - monitor.start_ns) / NS_PER_SEC
                   if monitor.start_ns is not None and end_ns is not None else None)
        contact_times = [0.0, *(t / NS_PER_SEC for t, _ in contacts), elapsed or 0.0]
        contacts_covered = bool(contacts) and all(
            after - before <= 1.0 for before, after in zip(contact_times, contact_times[1:])
        )
        collision = True if any(contact for _, contact in contacts) else (False if contacts_covered else None)
        bag_saved = (bag_dir / 'metadata.yaml').is_file()
        checks = {
            'nav2_succeeded': status == GoalStatus.STATUS_SUCCEEDED and error_code in (None, 0),
            'all_points_in_order': all(value is not None for value in reached),
            'inside_final_radius': final_reached,
            'within_sim_time_limit': elapsed is not None and 0 <= elapsed <= args.limit,
            'contact_data_available': contacts_covered,
            'collision_free': collision is False,
            'bag_saved': bag_saved,
        }
        report = {
            'run': run_dir.name, 'success': failure is None and all(checks.values()),
            'failure': failure, 'nav2_status': status, 'nav2_error_code': error_code,
            'sim_start_ns': monitor.start_ns, 'sim_end_ns': end_ns, 'sim_elapsed_s': elapsed,
            'sim_limit_s': args.limit, 'goal_radius_m': args.radius,
            'goals': [{'x': x, 'y': y, 'yaw': yaw} for x, y, yaw in ROUTE],
            'goal_times_s': reached, 'collision': collision, 'contact_samples': len(contacts),
            'first_collision_s': next((t / NS_PER_SEC for t, contact in contacts if contact), None),
            'gt_source': gt_source, 'checks': checks,
        }
        with (run_dir / 'trajectory.csv').open('w', encoding='utf-8', newline='') as file:
            writer = csv.writer(file)
            writer.writerow(('t_s', 'x_m', 'y_m'))
            writer.writerows(trajectory)
        (run_dir / 'result.json').write_text(json.dumps(report, indent=2) + '\n', encoding='utf-8')
        if interrupted:
            raise KeyboardInterrupt
        return report

    reports = []
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    try:
        probe = Node('practice_06_domain_check')
        try:
            deadline = time.monotonic() + 1.0
            while time.monotonic() < deadline:
                rclpy.spin_once(probe, timeout_sec=0.1)
            if probe.count_publishers('/clock'):
                raise RuntimeError('Stop the previous simulation before running the experiment')
        finally:
            probe.destroy_node()
        for index in range(1, args.runs + 1):
            run_dir = output_dir / f'run_{index:02d}'
            print(f'[{index}/{args.runs}] {run_dir}', flush=True)
            report = run_one(run_dir)
            reports.append(report)
            failed_checks = ', '.join(name for name, ok in report['checks'].items() if not ok)
            print('PASS' if report['success'] else f"FAIL: {report['failure'] or failed_checks}", flush=True)
            (output_dir / 'summary.json').write_text(json.dumps(reports, indent=2) + '\n', encoding='utf-8')
            if report['sim_start_ns'] is None:
                break
    finally:
        rclpy.shutdown()
    return 0 if all(report['success'] for report in reports) else 1


def main():
    args = parse_args()
    if not shutil.which('ros2'):
        raise SystemExit('ros2 was not found. Source ROS 2 Jazzy and install/setup.bash first.')
    output_dir = args.results.resolve() / datetime.now().strftime('series_%Y%m%d_%H%M%S_%f')
    output_dir.mkdir(parents=True)
    try:
        return run_experiments(args, output_dir)
    except KeyboardInterrupt:
        return 130
    except (RuntimeError, OSError, ImportError) as exc:
        print(f'Experiment error: {exc}', flush=True)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
