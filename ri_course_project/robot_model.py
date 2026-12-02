import xml.etree.ElementTree as ET


def set_robot_cmd_vel_topic(model_sdf: str, robot_name: str) -> str:
    root = ET.fromstring(model_sdf)
    diff_drive_plugins = [
        plugin
        for plugin in root.iter('plugin')
        if plugin.get('name') == 'gz::sim::systems::DiffDrive'
    ]
    if len(diff_drive_plugins) != 1:
        raise ValueError(
            'Expected exactly one Gazebo Sim DiffDrive plugin in the robot model'
        )

    topic = diff_drive_plugins[0].find('topic')
    if topic is None:
        raise ValueError('The Gazebo Sim DiffDrive plugin has no command topic')

    topic.text = f'/model/{robot_name}/cmd_vel'
    return ET.tostring(root, encoding='unicode')
