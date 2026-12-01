import os
import unittest


ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


class SafetyContractTests(unittest.TestCase):
    def test_agent_has_no_motion_interfaces(self):
        with open(os.path.join(ROOT, 'agent.py'), 'r') as stream:
            source = stream.read()
        forbidden = ('/cmd_vel', 'MoveBase', 'move_base_msgs', 'Traveling', 'SetPose', '/goal')
        for value in forbidden:
            self.assertNotIn(value, source)

    def test_agents_publish_shared_topics_without_replacing_local_map(self):
        for name in ('robot1.yaml', 'robot2.yaml'):
            with open(os.path.join(ROOT, 'config', name), 'r') as stream:
                config = stream.read()
            self.assertIn('map_topic: /map', config)
            self.assertIn('shared_topic: /shared_map', config)
            self.assertNotIn('shared_topic: /map\n', config)

    def test_web_ui_is_read_only(self):
        web_root = os.path.join(ROOT, 'web')
        source = ''
        for name in ('index.html', 'app.js'):
            with open(os.path.join(web_root, name), 'r') as stream:
                source += stream.read()
        forbidden = ('cmd_vel', 'move_base', '/goal', 'pause', 'resume', 'reset')
        for value in forbidden:
            self.assertNotIn(value, source.lower())


if __name__ == '__main__':
    unittest.main()
