#!/usr/bin/env python2
from __future__ import absolute_import, print_function

import argparse
import json
import math
import threading
import time
import uuid
import zlib

try:
    import urllib2
except ImportError:
    import urllib.request as urllib2

import rospy
import tf
import yaml
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import String

from protocol import dumps_grid, unpack_grid


class SharedMapAgent(object):
    def __init__(self, config):
        self.config = config
        self.robot_id = config['robot_id']
        self.session_id = uuid.uuid4().hex
        self.latest = None
        self.latest_lock = threading.Lock()
        self.last_crc = None
        self.last_shared_revision = -1
        self.tf_broadcaster = tf.TransformBroadcaster()
        with open(config['token_file'], 'r') as stream:
            self.token = stream.read().strip()
        if len(self.token) < 24:
            raise ValueError('shared-map token is missing or too short')
        self.shared_pub = rospy.Publisher(config.get('shared_topic', '/shared_map'), OccupancyGrid,
                                          queue_size=1, latch=True)
        self.status_pub = rospy.Publisher(config.get('status_topic', '/shared_map/status'), String,
                                          queue_size=1, latch=True)
        self.subscriber = rospy.Subscriber(config.get('map_topic', '/map'), OccupancyGrid,
                                           self.on_map, queue_size=1)

    def on_map(self, message):
        with self.latest_lock:
            self.latest = message

    def _request(self, path, body=None):
        url = self.config['coordinator'].rstrip('/') + path
        headers = {'X-Shared-Map-Token': self.token}
        if body is not None:
            headers['Content-Type'] = 'application/json'
        request = urllib2.Request(url, data=body, headers=headers)
        response = urllib2.urlopen(request, timeout=float(self.config.get('timeout', 5.0)))
        return json.loads(response.read().decode('utf-8'))

    def _grid_payload(self, message, revision):
        yaw = 2.0 * math.atan2(message.info.origin.orientation.z, message.info.origin.orientation.w)
        return {'robot_id': self.robot_id, 'session_id': self.session_id, 'revision': revision,
                'stamp': message.header.stamp.to_sec(), 'frame_id': message.header.frame_id,
                'width': message.info.width, 'height': message.info.height,
                'resolution': message.info.resolution, 'origin_x': message.info.origin.position.x,
                'origin_y': message.info.origin.position.y, 'origin_yaw': yaw,
                'data': list(message.data)}

    def _publish_shared(self, packed):
        revision = int(packed['revision'])
        if revision == self.last_shared_revision:
            return
        grid = unpack_grid(packed)
        message = OccupancyGrid()
        message.header.stamp = rospy.Time.now()
        message.header.frame_id = grid.get('frame_id', 'shared_map')
        message.info.resolution = float(grid['resolution'])
        message.info.width = int(grid['width'])
        message.info.height = int(grid['height'])
        message.info.origin.position.x = float(grid['origin_x'])
        message.info.origin.position.y = float(grid['origin_y'])
        message.info.origin.orientation.w = 1.0
        message.data = grid['data']
        self.shared_pub.publish(message)
        self.last_shared_revision = revision

    def _publish_transform(self, status):
        robot = (status.get('robots') or {}).get(self.robot_id) or {}
        transform = robot.get('transform') or {}
        matrix = transform.get('matrix')
        if transform.get('status') not in ('anchor', 'aligned', 'manual') or not matrix:
            return
        yaw = math.atan2(float(matrix[1][0]), float(matrix[0][0]))
        quaternion = tf.transformations.quaternion_from_euler(0.0, 0.0, yaw)
        self.tf_broadcaster.sendTransform(
            (float(matrix[0][2]), float(matrix[1][2]), 0.0), quaternion, rospy.Time.now(),
            self.config.get('local_map_frame', 'map'), self.config.get('shared_frame', 'shared_map'))

    def loop(self):
        rate = rospy.Rate(1.0 / max(0.5, float(self.config.get('poll_period', 2.0))))
        revision = 0
        last_upload = 0.0
        while not rospy.is_shutdown():
            try:
                with self.latest_lock:
                    message = self.latest
                now = time.time()
                if message is not None and now - last_upload >= float(self.config.get('upload_period', 5.0)):
                    raw = bytearray((int(value) & 0xff) for value in message.data)
                    checksum = zlib.crc32(bytes(raw)) & 0xffffffff
                    if checksum != self.last_crc:
                        revision += 1
                        self._request('/v1/map', dumps_grid(self._grid_payload(message, revision)))
                        self.last_crc = checksum
                    last_upload = now
                status = self._request('/v1/status')
                if int(status.get('revision', -1)) != self.last_shared_revision:
                    try:
                        self._publish_shared(self._request('/v1/shared_map'))
                    except urllib2.HTTPError as exc:
                        if exc.code != 404:
                            raise
                self._publish_transform(status)
                self.status_pub.publish(String(data=json.dumps(status, separators=(',', ':'))))
            except Exception as exc:
                self.status_pub.publish(String(data=json.dumps({'error': str(exc), 'robot_id': self.robot_id})))
                rospy.logwarn_throttle(15.0, 'shared-map agent: %s', exc)
            rate.sleep()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--config', required=True)
    args, _ = parser.parse_known_args()
    with open(args.config, 'r') as stream:
        config = yaml.safe_load(stream)
    rospy.init_node('shared_map_agent', anonymous=False)
    agent = SharedMapAgent(config)
    agent.loop()


if __name__ == '__main__':
    main()
