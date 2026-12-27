"""按命名空间展开单机配置，保留相对话题、插件名及 YAML 参数类型。"""
from copy import deepcopy

import yaml


def for_robot(config, name):
    if isinstance(config, dict):
        return {for_robot(k, name): for_robot(v, name) for k, v in config.items()}
    if isinstance(config, list):
        return [for_robot(item, name) for item in config]
    if isinstance(config, str):
        # 只替换路径中完整的 robot_0 段，例如 /robot_0/map 和 robot_0/odom。
        return '/'.join(name if part == 'robot_0' else part for part in config.split('/'))
    return config


def write_parameters(share, folder, fleet):
    for stem in ('slam', 'nav2'):
        template = yaml.safe_load((share / 'config' / f'{stem}.yaml').read_text())
        for name in fleet:
            path = folder / f'{name}_{stem}.yaml'
            config = for_robot(template, name)
            if stem == 'nav2':
                for key in ('local_costmap', 'global_costmap'):
                    cost = config[name][key][key]['ros__parameters']
                    if len(fleet) > 1:
                        cost['peer_layer']['peer_frames'] = [
                            f'{other}/base_footprint' for other in fleet if other != name]
                    else:
                        cost['plugins'].remove('peer_layer')
                        del cost['peer_layer']
            path.write_text(yaml.safe_dump(config, sort_keys=False))


def navigation_view(template, fleet):
    config = yaml.safe_load(template.read_text())
    manager = config['Visualization Manager']
    displays = {item['Name']: item for item in manager['Displays']}
    tf = displays.pop('TF')
    merged = deepcopy(displays['SLAM Map'])
    merged['Name'] = 'Merged Map'
    merged['Topic']['Value'] = '/map'
    merged['Update Topic']['Value'] = '/map_updates'
    manager['Displays'] = [displays.pop('Grid'), merged, {
        'Name': 'Exploration', 'Class': 'rviz_default_plugins/MarkerArray', 'Enabled': True,
        'Topic': {'Value': '/exploration/markers', 'Depth': 1, 'Reliability Policy': 'Reliable',
                  'Durability Policy': 'Transient Local'},
    }]
    views = manager['Views']
    views['Saved'].insert(0, dict(views['Current'], Name='All robots'))

    for name, pose in fleet.items():
        color = '; '.join(map(str, pose['rgb']))
        group = for_robot(displays, name)
        group['SLAM Map']['Enabled'] = False
        group['Laser']['Color'] = color
        group['Laser']['Size (m)'] = 0.035
        raw = deepcopy(group['Laser'])
        raw.update({'Name': 'Raw laser', 'Enabled': False, 'Color': '255; 72; 91'})
        group['Raw laser'] = raw
        group['Laser']['Name'] = 'Filtered laser'
        group['Laser']['Topic']['Value'] = f'/{name}/scan_filtered'
        group['NavFn path']['Color'] = color
        group['DWB trajectory']['Color'] = '233; 75; 138'
        manager['Displays'].append({
            'Class': 'rviz_common/Group', 'Name': name, 'Enabled': True,
            'Displays': list(group.values()),
        })
        views['Saved'].append({
            **views['Current'], 'Name': f'Follow {name}', 'Target Frame': f'{name}/base_link',
        })
    manager['Displays'].append(tf)
    return config
