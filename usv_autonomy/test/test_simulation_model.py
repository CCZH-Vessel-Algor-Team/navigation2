"""Managed berthing compensation follows the selected Gazebo vessel."""
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest
import yaml

from usv_berthing_support.model_parameters import berthing_damping_from_manifest


@pytest.fixture
def model(tmp_path):
    root = ET.Element('robot', name='boat')
    plugin = ET.SubElement(ET.SubElement(root, 'gazebo'), 'plugin',
                           name='gz::sim::systems::Hydrodynamics')
    ET.SubElement(plugin, 'link_name').text = 'boat/base_link'
    for key, value in {'xU': -100., 'xUabsU': -150., 'yV': -100.,
                       'yVabsV': -100., 'nR': -800., 'nRabsR': -800.}.items():
        ET.SubElement(plugin, key).text = str(value)
    urdf = tmp_path / 'boat.urdf'
    ET.ElementTree(root).write(urdf)
    manifest = tmp_path / 'model.yaml'
    manifest.write_text(yaml.safe_dump(dict(schema_version=1, kind='robot_model_manifest',
        robots=[dict(name='boat', urdf_path=str(urdf))])))
    return manifest, urdf, root, plugin


def test_current_scene_damping_overrides_the_standalone_demo_values(model):
    from usv_autonomy.berthing_launch import backend_parameters
    manifest, _, _, _ = model
    damping = berthing_damping_from_manifest(manifest, 'boat')
    for package in ('usv_docking', 'usv_undocking'):
        algorithm = backend_parameters(package, 'boat', False, damping=damping)[2]
        assert algorithm['model_damping_yaw_linear'] == 800.
        assert algorithm['model_damping_surge_linear'] == 100.
        assert algorithm['model_damping_surge_quadratic'] == 150.
        assert algorithm['model_damping_sway_linear'] == 100.


@pytest.mark.parametrize('value', ['nan', '100.0', None])
def test_invalid_or_missing_signed_damping_cannot_silently_use_demo_defaults(model, value):
    manifest, urdf, root, plugin = model
    if value is None:
        plugin.remove(plugin.find('nR'))
    else:
        plugin.find('nR').text = value
    ET.ElementTree(root).write(urdf)
    with pytest.raises(ValueError, match='damping'):
        berthing_damping_from_manifest(manifest, 'boat')


def test_wrong_vessel_does_not_supply_another_boats_dynamics(model):
    with pytest.raises(ValueError, match='matching vessel'):
        berthing_damping_from_manifest(model[0], 'other')


def test_neutral_vessel_inertia_and_tilt_limits_reach_docking(model):
    from usv_autonomy.berthing_launch import backend_parameters
    manifest, urdf, root, plugin = model
    ET.SubElement(plugin, 'disable_added_mass').text = 'true'
    ET.SubElement(root.find('gazebo'), 'plugin', name='usv_vessel_devices::ThrusterTilt')
    root.extend(ET.fromstring('''<robot>
        <link name="boat/base_link"><inertial><mass value="3"/>
          <inertia ixx="1" iyy="2" izz="3"/></inertial></link>
        <joint name="mount" type="fixed"><parent link="boat/base_link"/>
          <child link="boat/motor"/><origin xyz="1 0 0" rpy="0 0 1.5707963267948966"/></joint>
        <link name="boat/motor"><inertial><mass value="1"/>
          <origin xyz="1 0 0" rpy="1.5707963267948966 0 0"/>
          <inertia ixx="4" iyy="5" izz="6"/></inertial></link>
    </robot>'''))
    ET.ElementTree(root).write(urdf)
    params = berthing_damping_from_manifest(manifest, 'boat')
    _, _, control, arbiter, orchestrator, _ = backend_parameters(
        'usv_docking', 'boat', True, damping=params)
    assert control['model_mass_surge'] == control['model_mass_sway'] == 4.
    # Rotated motor at (1, 1), reduced mass 3/4, local y points up.
    assert control['model_yaw_inertia'] == pytest.approx(3 + 5 + .75 * 2)
    assert control['thruster_force_min'] == -1000.
    assert arbiter['managed_command_topic'] == '/boat/autonomy/docking/command'
    assert control['velocity_loop_kp'] == [10., 10., 10.]
