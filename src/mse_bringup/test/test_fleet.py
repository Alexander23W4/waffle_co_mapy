from ament_index_python.packages import get_package_share_path
import pytest
import yaml

from mse_bringup.fleet import for_robot, navigation_view, write_parameters
from mse_simulation.robot import robots


SHARE = get_package_share_path('mse_bringup')


def test_namespace_segments():
    config = {'robot_0': ['/robot_0/scan', 'robot_0/odom', 'robot_00', True, 0.05]}
    assert for_robot(config, 'robot_2') == {
        'robot_2': ['/robot_2/scan', 'robot_2/odom', 'robot_00', True, 0.05]}
    assert 'robot_0' in config


@pytest.mark.parametrize('count', [1, 2, 3])
def test_rviz_topics(count):
    fleet = robots(count)
    manager = navigation_view(SHARE / 'rviz/navigation.rviz', fleet)['Visualization Manager']
    assert manager['Global Options']['Fixed Frame'] == 'world'
    assert not any('Goal' in t['Class'] for t in manager['Tools'])
    targets = {view['Target Frame'] for view in manager['Views']['Saved']}
    displays = {d['Name']: d for d in manager['Displays']}
    assert displays['Merged Map']['Topic']['Value'] == '/map'
    assert displays['Merged Map']['Topic']['Durability Policy'] == 'Transient Local'
    assert displays['Exploration']['Topic']['Value'] == '/exploration/markers'
    assert set(fleet) == {name for name, display in displays.items() if 'Displays' in display}
    for name in fleet:
        assert f'{name}/base_link' in targets
        group = {d['Name']: d for d in displays[name]['Displays']}
        assert group['Waffle Pi']['TF Prefix'] == name
        assert not group['SLAM Map']['Enabled']
        assert group['SLAM Map']['Topic']['Value'] == f'/{name}/map'
        assert group['Filtered laser']['Topic']['Value'] == f'/{name}/scan_filtered'
        assert group['Raw laser']['Topic']['Value'] == f'/{name}/scan'
        assert group['Filtered laser']['Enabled'] and not group['Raw laser']['Enabled']
        for item in group.values():
            for key in ('Topic', 'Update Topic', 'Description Topic'):
                if key in item:
                    assert item[key]['Value'].startswith(f'/{name}/')


@pytest.mark.parametrize('count', [1, 2, 3])
def test_exploration_settings(tmp_path, count):
    fleet = robots(count)
    write_parameters(SHARE, tmp_path, fleet)
    for name in fleet:
        slam = yaml.safe_load((tmp_path / f'{name}_slam.yaml').read_text())
        params = slam[f'/{name}/slam_toolbox']['ros__parameters']
        assert params['use_scan_matching'] and params['do_loop_closing']
        assert params['scan_topic'] == 'scan_filtered'
        assert params['map_frame'] == f'{name}/map'
        assert params['odom_frame'] == f'{name}/odom'
        assert params['base_frame'] == f'{name}/base_footprint'
        assert params['restamp_tf'] and not params['use_response_expansion']
        assert params['coarse_search_angle_offset'] < 0.1
        assert params['loop_search_maximum_distance'] <= 1.0
        nav = yaml.safe_load((tmp_path / f'{name}_nav2.yaml').read_text())[name]
        global_cost = nav['global_costmap']['global_costmap']['ros__parameters']
        local_cost = nav['local_costmap']['local_costmap']['ros__parameters']
        assert global_cost['global_frame'] == 'map'
        assert global_cost['static_layer']['map_topic'] == '/map'
        for server in ('behavior_server', 'bt_navigator'):
            assert nav[server]['ros__parameters']['global_frame'] == 'map'
        assert local_cost['global_frame'] == f'{name}/odom'
        for cost in [global_cost, local_cost]:
            assert cost['obstacle_layer']['scan']['topic'] == f'/{name}/scan'
            assert cost['obstacle_layer']['scan']['max_obstacle_height'] > 0.132
            assert cost['robot_radius'] == 0.24
            if count == 1:
                assert 'peer_layer' not in cost['plugins']
            else:
                assert cost['plugins'][-2:] == ['peer_layer', 'inflation_layer']
                assert cost['peer_layer']['plugin'] == 'mse_traffic::PeerLayer'
                assert cost['peer_layer']['peer_frames'] == [
                    f'{other}/base_footprint' for other in fleet if other != name]
        control = nav['controller_server']['ros__parameters']
        goal = control['goal_checker']
        path = control['FollowPath']
        assert 0 < path['angular_disengage_threshold'] < path['angular_dist_threshold'] < 0.90
        assert not path['rotate_to_heading_once'] and path['shorten_transformed_plan']
        assert 0 < path['prune_distance'] < path['forward_prune_distance'] < 1.0
        assert goal['plugin'] == 'nav2_controller::PositionGoalChecker'
        assert goal['xy_goal_tolerance'] == 0.24
