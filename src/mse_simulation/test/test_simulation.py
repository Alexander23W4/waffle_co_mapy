from xml.etree import ElementTree as ET

from ament_index_python.packages import get_package_share_path
import pytest

from mse_simulation.robot import robot_sdf, robots


MODEL = (get_package_share_path('turtlebot3_gazebo')
         / 'models' / 'turtlebot3_waffle_pi' / 'model.sdf')


@pytest.mark.parametrize('limit', [3.5, 30.0])
def test_robot(limit):
    model = ET.fromstring(robot_sdf(MODEL, 'robot_0', limit)).find('model')
    assert model.get('name') == 'robot_0'
    drive = model.find("plugin[@name='gz::sim::systems::DiffDrive']")
    assert drive.findtext('frame_id') == 'robot_0/odom'
    assert drive.findtext('child_frame_id') == 'robot_0/base_footprint'
    assert drive.findtext('topic') == '/robot_0/cmd_vel'
    assert drive.findtext('odom_topic') == '/robot_0/odom'
    assert drive.findtext('tf_topic') == '/robot_0/tf'
    laser = model.find(".//sensor[@type='gpu_lidar']")
    assert laser.findtext('topic') == '/robot_0/scan'
    assert laser.findtext('gz_frame_id') == 'robot_0/base_scan'
    assert float(laser.findtext('ray/range/max')) == limit
    assert laser.findtext('update_rate') == '5'
    assert model.find(".//sensor[@type='camera']") is None


@pytest.mark.parametrize('limit', [0.12, -1.0, float('nan'), float('inf')])
def test_invalid_range(limit):
    with pytest.raises(ValueError):
        robot_sdf(MODEL, 'robot_0', limit)


def test_lidar_ignores_ground_but_sees_walls():
    file = get_package_share_path('mse_simulation') / 'worlds' / 'maze.sdf'
    world = ET.parse(file).find('world')
    ground = world.find("model[@name='ground_plane']/link")
    assert ground.find('collision/geometry/plane') is not None
    assert ground.find('visual/geometry/plane') is not None
    ground_flags = int(ground.findtext('visual/visibility_flags'))
    assert ground_flags != 0
    walls = world.findall("model[@name='mazetest']/link/visual")
    assert walls
    for name in robots():
        model = ET.fromstring(robot_sdf(MODEL, name, 30.0))
        mask, = model.findall(".//sensor[@type='gpu_lidar']/ray/visibility_mask")
        bits = int(mask.text)
        assert bits & ground_flags == 0
        for wall in walls:
            assert bits & int(wall.findtext('visibility_flags', '4294967295'))


def test_maze():
    file = get_package_share_path('mse_simulation') / 'worlds' / 'maze.sdf'
    world = ET.parse(file).find('world')
    assert world.get('name') == 'maze'
    assert world.find("plugin[@name='gz::sim::systems::Sensors']") is not None
    walls = world.findall("model[@name='mazetest']/link")
    assert len(walls) == 41
    for wall in walls:
        assert wall.findtext('collision/geometry/box/size') == wall.findtext(
            'visual/geometry/box/size')
        assert wall.findtext('collision/pose') == wall.findtext('visual/pose')
