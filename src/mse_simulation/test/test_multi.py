from xml.etree import ElementTree as ET

from ament_index_python.packages import get_package_share_path
import pytest

from mse_simulation.robot import rgba, robot_sdf, robot_urdf, robots
from mse_simulation.simulation import bridge_topics


TB3 = get_package_share_path('turtlebot3_gazebo')
MODEL = TB3 / 'models' / 'turtlebot3_waffle_pi' / 'model.sdf'
URDF = (TB3 / 'urdf' / 'turtlebot3_waffle_pi.urdf').read_text()


@pytest.mark.parametrize('count', [0, -1, len(robots()) + 1])
def test_invalid_count(count):
    with pytest.raises(ValueError):
        robots(count)


def test_isolated_models():
    seen = set()
    for name, pose in robots().items():
        source = robot_sdf(MODEL, name, 30.0, pose['rgb'])
        model = ET.fromstring(source).find('model')
        assert model.get('name') == name
        topics = {tag.text for tag in model.iter() if tag.tag in ('topic', 'odom_topic', 'tf_topic')}
        assert all(t.startswith(f'/{name}/') for t in topics)
        assert seen.isdisjoint(topics)
        seen.update(topics)
        bridged = {t.split('@')[0] for t in bridge_topics(name)}
        assert bridged <= topics
        assert bridged == {f'/{name}/{t}' for t in ('scan', 'odom', 'joint_states', 'imu', 'cmd_vel')}
        drive = model.find("plugin[@name='gz::sim::systems::DiffDrive']")
        assert drive.findtext('frame_id') == name + '/odom'
        assert drive.findtext('child_frame_id') == name + '/base_footprint'
        assert model.findtext(".//sensor[@type='gpu_lidar']/gz_frame_id") == name + '/base_scan'
        assert model.findtext("link[@name='base_link']/visual/material/diffuse") == rgba(pose['rgb'])
        robot = ET.fromstring(robot_urdf(URDF, pose['rgb']))
        assert robot.find("material[@name='body_color']/color").get('rgba') == rgba(pose['rgb'])


def test_exploration_imu_and_unique_tf_source():
    from mse_simulation.simulation import ekf_parameters

    for name in robots():
        model = ET.fromstring(robot_sdf(MODEL, name, 30.)).find('model')
        assert model.findtext(".//sensor[@type='imu']/gz_frame_id") == name + '/imu_link'
        topics = {t.split('@')[0] for t in bridge_topics(name)}
        assert f'/{name}/imu' in topics and f'/{name}/odom' in topics
        assert f'/{name}/tf' not in topics
        params = ekf_parameters(name)
        assert params['world_frame'] == params['odom_frame'] == name + '/odom'
        assert params['base_link_frame'] == name + '/base_footprint'
        assert params['imu0_relative'] and params['odom0'] == 'wheel_odom'
        assert [i for i, use in enumerate(params['imu0_config']) if use] == [5, 11]
        assert [i for i, use in enumerate(params['odom0_config']) if use] == [6, 7]
