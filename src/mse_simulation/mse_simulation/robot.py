"""从已安装的 TurtleBot3 模型生成实例，不改动系统文件。"""

from math import isfinite
from xml.etree import ElementTree as ET

from ament_index_python.packages import get_package_share_path
import yaml


def robots(count=None):
    path = get_package_share_path('mse_simulation') / 'config' / 'robots.yaml'
    entries = yaml.safe_load(path.read_text())['robots']
    if count is not None and not 1 <= count <= len(entries):
        raise ValueError(f'robot_count 必须在 1 到 {len(entries)} 之间')
    return {f'robot_{i}': entry for i, entry in enumerate(entries[:count])}


def rgba(rgb):
    return ' '.join(str(v / 255) for v in rgb) + ' 1'


def robot_urdf(source, rgb):
    root = ET.fromstring(source)
    material = ET.SubElement(root, 'material', name='body_color')
    ET.SubElement(material, 'color', rgba=rgba(rgb))
    root.find("link[@name='base_link']/visual/material").set('name', 'body_color')
    return ET.tostring(root, encoding='unicode')


def robot_sdf(model_path, name, laser_range, rgb=None):
    if not isfinite(laser_range) or laser_range <= 0.12:
        raise ValueError('laser_range 必须是大于 0.12 的有限值，单位为米')

    root = ET.parse(model_path).getroot()
    model = root.find('model')
    model.set('name', name)
    if rgb is not None:
        material = model.find("link[@name='base_link']/visual/material")
        for tag in ('ambient', 'diffuse'):
            material.find(tag).text = rgba(rgb)

    # Gazebo Transport 的话题独立于 ROS 命名空间，必须在模型中单独指定。
    for tag in ('topic', 'odom_topic', 'tf_topic'):
        for topic in model.iter(tag):
            topic.text = f'/{name}/{topic.text.lstrip("/")}'

    drive = model.find("plugin[@name='gz::sim::systems::DiffDrive']")
    drive.find('frame_id').text = f'{name}/odom'
    drive.find('child_frame_id').text = f'{name}/base_footprint'

    imu = model.find(".//sensor[@type='imu']")
    ET.SubElement(imu, 'gz_frame_id').text = f'{name}/imu_link'

    lidar = model.find(".//sensor[@type='gpu_lidar']")
    lidar.find('gz_frame_id').text = f'{name}/base_scan'
    ray = lidar.find('ray')
    ray.find('range/max').text = str(laser_range)
    # maze.sdf 的地面只用最低位，屏蔽该位以免长距离扫描误把地面标成障碍。
    mask = ray.find('visibility_mask')
    if mask is None:
        mask = ET.SubElement(ray, 'visibility_mask')
    mask.text = str(0xFFFFFFFE)
    lidar.find('update_rate').text = '5'
    lidar.find('visualize').text = 'false'

    # 仅使用二维雷达，关闭不需要的相机渲染。
    for link in model.findall('link'):
        for camera in link.findall("sensor[@type='camera']"):
            link.remove(camera)
    return ET.tostring(root, encoding='unicode')
