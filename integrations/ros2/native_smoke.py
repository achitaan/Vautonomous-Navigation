"""Exercise control paths on an isolated ROS domain without driving the real car."""
from pathlib import Path
import json
import os
import socket
import tempfile
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Int32, String
from visualization_msgs.msg import MarkerArray, InteractiveMarkerFeedback
from nav_msgs.msg import Odometry, OccupancyGrid
from native import Native


def run(directory):
    world = json.loads(Path('/ws/active-world.json').read_text())
    # Cover the largest map's indexing and rolling occupancy grid as well.
    world['bounds'] = [-450,-340,450,340]
    for i in range(len(world['destinations']),12):
        world['destinations'].append(dict(name='Test '+str(i),point=[325,42*(i-6),0]))
    (directory/'active-world.json').write_text(json.dumps(world))
    control = Native(directory)
    test = rclpy.create_node('native_driver_check')
    executor = SingleThreadedExecutor()
    executor.add_node(control)
    executor.add_node(test)
    goals = test.create_publisher(PoseStamped,'/goal_pose',5)
    keys = test.create_publisher(Int32,'/keyboard/keypress',5)
    feedback = test.create_publisher(InteractiveMarkerFeedback,'/cedar/controls/feedback',5)
    maps, statuses, odoms = [], [], []
    grids = []
    test.create_subscription(OccupancyGrid,'/map',grids.append,1)
    test.create_subscription(MarkerArray,'/cedar/roads',maps.append,1)
    test.create_subscription(String,'/cedar/state',statuses.append,1)
    test.create_subscription(Odometry,'/slam/odometry',odoms.append,1)

    def wait(predicate):
        deadline = time.monotonic()+6
        while not predicate():
            assert time.monotonic()<deadline, 'timed out waiting for native ROS event'
            executor.spin_once(timeout_sec=.02)

    with socket.socket(socket.AF_UNIX) as client:
        client.connect(str(directory/'control.sock'))
        client.setblocking(False)
        wait(lambda: maps and control.client and keys.get_subscription_count() and
             goals.get_subscription_count() and test.count_publishers('/cedar/state'))
        assert len(maps[-1].markers) == len(control.world['roads'])*2
        state = dict(goal=0,paused=True,manual=False,tracking=True,
                     estimate=dict(x=397.,y=-315.,z=0.,yaw=0.,speed=0.),
                     occupied=[[395,-309,0]],camera_ns=1_800_000_000)
        data = json.dumps(state).encode()
        client.sendall(data[:20])
        client.sendall(data[20:]+b'\n')
        wait(lambda:statuses and odoms and grids)
        assert json.loads(statuses[-1].data)==state
        assert odoms[-1].pose.pose.position.x==397
        assert odoms[-1].header.stamp.nanosec==800_000_000
        assert grids[-1].info.origin.position.x==110 and 100 in grids[-1].data
        received = bytearray()

        def expect(line):
            def ready():
                try:
                    received.extend(client.recv(1024))
                except BlockingIOError:
                    pass
                return b'\n' in received
            wait(ready)
            actual,_,rest = received.partition(b'\n')
            received[:] = rest
            assert actual.decode()==line,(line,actual)
            print('received',line)

        for i,stop in enumerate(control.stops):
            pose = PoseStamped()
            pose.header.frame_id = 'map'
            pose.pose.position.x = float(stop['point'][0])+.4
            pose.pose.position.y = float(stop['point'][1])-.7
            goals.publish(pose)
            expect('goal '+str(i))
        for key,command in [(32,'start'),(77,'manual'),(87,'keys 1 0'),
                            (65,'keys 1 1'),(88,'stop'),(82,'reset'),(78,'step')]:
            keys.publish(Int32(data=key))
            expect(command)
        if hasattr(control,'buttons_server'):
            wait(lambda:feedback.get_subscription_count())
            event = InteractiveMarkerFeedback(marker_name='auto')
            event.event_type = event.BUTTON_CLICK
            feedback.publish(event)
            expect('auto')
        print('Native ROS goals, keys, markers, state and socket passed with paused time.')
    wait(lambda:control.client is None)
    control.listener.close()
    executor.shutdown()
    test.destroy_node()
    control.destroy_node()


if __name__=='__main__':
    if os.environ.get('ROS_DOMAIN_ID')!='83':
        raise RuntimeError('use docker/drive.sh test-controls for an isolated domain')
    rclpy.init()
    with tempfile.TemporaryDirectory() as d:
        run(Path(d))
    rclpy.shutdown()
