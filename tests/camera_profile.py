"""Exercise the headless camera profile. Usage: python3 tests/camera_profile.py PATH_TO_TOOL"""
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile

tool = Path(sys.argv[1]).resolve()


def run(*args, ok=True):
    p = subprocess.run([tool, *args], capture_output=True, text=True)
    assert (p.returncode == 0) == ok, (args, p.stderr, p.stdout)
    result = json.loads(p.stdout)
    assert result['ok'] is ok
    return result


def sensor(name, *, kind='camera', fmt='R8G8B8', extra=''):
    return f'''<sensor type="{kind}" name="{name}"><pose>1 2 3 .1 .2 .3</pose>
      <update_rate>24.5</update_rate><camera><horizontal_fov>{math.pi / 2}</horizontal_fov>
      <image><width>800</width><height>600</height><format>{fmt}</format></image>
      {extra}</camera></sensor>'''


with tempfile.TemporaryDirectory() as folder:
    root = Path(folder)
    workspace = root / 'model'
    project = workspace / 'project.json'
    command = ('camera-profile', '--workspace', workspace)
    run('new', '--workspace', workspace)
    assert run(*command)['cameras'] == []
    run('camera-profile', ok=False)
    run(*command, '--output', root / 'unexpected', ok=False)
    assert not (root / 'unexpected').exists()

    cameras = [
        sensor('front'), sensor('off'), sensor('depth', kind='depth_camera'),
        sensor('mono', fmt='L8'), sensor('fish', extra='<lens><type>equidistant</type></lens>'),
        sensor('calibrated', extra='<lens><intrinsics><fx>344</fx></intrinsics></lens>'),
        sensor('distorted', extra='<distortion><k1>.03</k1></distortion>'),
        sensor('thermal', kind='thermal_camera'),
    ]
    source = root / 'source.sdf'
    source.write_text('<sdf version="1.9"><model name="rig"><link name="base_link">'
                      + ''.join(cameras) + '</link><link name="pod">'
                      + sensor('front', fmt='RGB_INT8') + '</link></model></sdf>')
    run('import', source, '--workspace', workspace)
    model = json.loads(project.read_text())
    front, disabled, *others = model['sensors']
    disabled['enabled'] = False
    front['parameters']['width'] = 1200
    front['name'] = 'renamed'
    project.write_text(json.dumps(model))
    before = {p: p.read_bytes() for p in workspace.rglob('*') if p.is_file()}
    profile = run(*command)
    assert profile == run(*command)
    assert before == {p: p.read_bytes() for p in workspace.rglob('*') if p.is_file()}
    assert profile['schema'] == 'xovium.camera.v1' and profile['nominal'] is True
    left, right = profile['cameras']
    assert left['name'] == 'renamed' and left['sensor_id'] == front['id']
    assert left['parent_link'] == 'base_link' and right['parent_link'] == 'pod'
    assert right['sensor_id'] == others[-1]['id'] != left['sensor_id']
    assert left['format'] == 'RGB8' and left['projection'] == 'pinhole'
    assert left['width'] == 1200 and left['height'] == 600 and left['rate_hz'] == 24.5
    assert math.isclose(left['horizontal_fov_rad'], math.pi / 2)
    assert math.isclose(left['focal_px'], 600) and math.isclose(right['focal_px'], 400)
    assert left['pose']['frame'] == 'FLU' and left['pose']['position_m'] == [1, 2, 3]
    assert all(math.isclose(a, b) for a, b in zip(left['pose']['rpy_rad'], [.1, .2, .3], strict=True))
    assert {s['name']: s['reason'] for s in profile['skipped']} == {
        'off': 'disabled', 'depth': 'depth_camera', 'mono': 'unsupported_pixel_format',
        'fish': 'unsupported_lens', 'calibrated': 'custom_intrinsics_or_projection',
        'distorted': 'distortion',
    }
    assert any('thermal_camera' in warning for warning in profile['warnings'])
    run('save', '--workspace', workspace, '--output', root / 'rig.xovmodel')
    run('import', root / 'rig.xovmodel', '--workspace', root / 'reopened')
    assert run('camera-profile', '--workspace', root / 'reopened') == profile

    for obj, key, value in [(front, 'id', others[-1]['id']), (front, 'id', ' padded '),
                            (front, 'rate_hz', 0), (front, 'pose', [0, 0, 0]),
                            (front['parameters'], 'width', 2.5), (front['parameters'], 'height', 0),
                            (front['parameters'], 'horizontal_fov', math.pi),
                            (front['parameters'], 'horizontal_fov', None)]:
        original = obj.pop(key)
        if value is not None:
            obj[key] = value
        project.write_text(json.dumps(model))
        assert run(*command, ok=False)['error']
        obj[key] = original

print('Nominal camera profiles passed')
