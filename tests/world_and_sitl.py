"""Exercise the built C++ tools. Usage: python3 tests/world_and_sitl.py PATH_TO_TOOL"""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

tool = Path(sys.argv[1]).resolve()


def run(*args, ok=True):
    result = subprocess.run([tool, *args], text=True, capture_output=True)
    assert (result.returncode == 0) == ok, (args, result.stderr, result.stdout)
    return json.loads(result.stdout)


with tempfile.TemporaryDirectory() as folder:
    tmp = Path(folder)
    source, output = tmp / 'source.sdf', tmp / 'output.sdf'
    xml = """<sdf version="1.9"><world name="airfield">
    <model name="pad"><static>true</static><pose>2 3 4 0 0 0</pose></model>
    <model name="relative"><pose relative_to="pad">0 0 1 0 0 0</pose></model>
    <plugin name="Custom" filename="custom"><extra>preserved</extra></plugin>
    </world></sdf>"""
    source.write_text(xml)
    settings = run('world', source)
    assert set(settings['models']) == {'pad'}
    settings.update(latitude=52.12345678, longitude=-3.4, elevation=56, heading=27, factor=2, step=.002)
    settings['models']['pad'][0] = -12
    config = tmp / 'settings.json'
    config.write_text(json.dumps(settings))
    run('world', source, '--settings', config, '--output', output)
    assert source.read_text() == xml
    assert run('world', output) == settings
    world = ET.parse(output).find('world')
    assert world.findtext('plugin/extra') == 'preserved'
    assert world.find("model[@name='relative']/pose").get('relative_to') == 'pad'
    run('world', source, '--settings', config, '--output', output, ok=False)
    for field, value in [('latitude', -91), ('heading', 400), ('step', 0), ('factor', 'fast')]:
        config.write_text(json.dumps({**settings, field: value}))
        run('world', source, '--settings', config, '--output', tmp / 'bad.sdf', ok=False)
        assert not (tmp / 'bad.sdf').exists()
    source.write_text('<sdf><world name="a"/><world name="b"/></sdf>')
    run('world', source, ok=False)
    source.write_text('''<sdf version="1.9"><model name="plane"><link name="base_link">
    <sensor name="imu_sensor" type="imu"><update_rate>250</update_rate></sensor>
    <sensor name="gps" type="navsat"><update_rate>10</update_rate></sensor>
    </link></model></sdf>''')
    workspace = tmp / 'working'
    run('import', source, '--workspace', workspace)
    path = workspace / 'project.json'
    document = json.loads(path.read_text())
    imu = document['sensors'][0]
    for invalid in [0, 256, 1.5, True]:
        document['ardupilot'] = dict(system_id=invalid, imu_id='')
        path.write_text(json.dumps(document))
        run('validate', '--workspace', workspace, ok=False)
    document['ardupilot'] = dict(system_id=42, imu_id=imu['id'])
    imu['enabled'] = False
    path.write_text(json.dumps(document))
    run('validate', '--workspace', workspace, ok=False)
    imu.update(enabled=True, name='renamed_imu')
    path.write_text(json.dumps(document))
    run('save', '--workspace', workspace, '--output', tmp / 'test.xovmodel')
    run('import', tmp / 'test.xovmodel', '--workspace', tmp / 'reopened')
    assert json.loads((tmp / 'reopened/project.json').read_text())['ardupilot'] == document['ardupilot']
    run('export', '--workspace', tmp / 'reopened', '--target', 'gazebo', '--output', tmp / 'gazebo')
    assert 'gz-sim-navsat-system' in (tmp / 'gazebo/world-systems.sdf').read_text()
print('World and ArduPilot project round trips passed')
