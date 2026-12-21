import math

from service_bot_navigation import locations


def test_save_load_roundtrip(tmp_path):
    f = str(tmp_path / 'sub' / 'locations.yaml')
    assert locations.set_location(f, 'office', 1.23456, -2.5, math.pi / 2,
                                  map_name='real_map2') is False
    assert locations.set_location(f, 'gate', 0, 0, 7.0) is False
    assert locations.set_location(f, 'office', 1.0, 2.0, 0.0) is True
    data = locations.load(f)
    assert data['map'] == 'real_map2'
    assert list(data['locations']) == ['office', 'gate']
    assert locations.get(data, 'office') == (1.0, 2.0, 0.0)
    # yaw is wrapped to [-pi, pi]
    assert -math.pi <= data['locations']['gate']['yaw'] <= math.pi


def test_unknown_name_lists_known(tmp_path):
    f = str(tmp_path / 'l.yaml')
    locations.set_location(f, 'library', 1, 1, 0)
    try:
        locations.get(locations.load(f), 'cafe')
    except KeyError as e:
        assert 'library' in e.args[0]
    else:
        raise AssertionError('expected KeyError')


def test_remove(tmp_path):
    f = str(tmp_path / 'l.yaml')
    locations.set_location(f, 'a', 1, 1, 0)
    assert locations.remove_location(f, 'a') is True
    assert locations.remove_location(f, 'a') is False


def test_missing_file_is_empty(tmp_path):
    assert locations.load(str(tmp_path / 'nope.yaml')) == {'locations': {}}


def test_quaternion_roundtrip():
    for yaw in (-3.0, -1.0, 0.0, 0.5, 3.0):
        q = locations.yaw_to_quaternion(yaw)
        assert abs(locations.quaternion_to_yaw(*q) - yaw) < 1e-9


def test_example_config_parses():
    import os
    here = os.path.dirname(__file__)
    data = locations.load(os.path.join(here, '..', 'config', 'locations_example.yaml'))
    assert 'office' in data['locations']


def test_pixel_to_map(tmp_path):
    (tmp_path / 'm.pgm').write_bytes(b'P5\n# c\n846 1619\n255\n' + bytes(846 * 1619))
    (tmp_path / 'm.yaml').write_text(
        'image: m.pgm\nresolution: 0.05\norigin: [-10.0, -20.0, 0]\n')
    x, y = locations.pixel_to_map(str(tmp_path / 'm.yaml'), 433, 1199)
    assert abs(x - (-10.0 + 433.5 * 0.05)) < 1e-9
    assert abs(y - (-20.0 + (1619 - 1199 - 0.5) * 0.05)) < 1e-9


def test_web_location_list(tmp_path):
    from service_bot_navigation import web_control
    f = str(tmp_path / 'locations.yaml')
    locations.set_location(f, 'home', 0, 0, 0, map_name='real_map2')
    locations.set_location(f, 'gym', 6.5, -35.0, 1.0)
    map_name, locs = web_control.location_list(f)
    assert map_name == 'real_map2'
    assert [l['name'] for l in locs] == ['home', 'gym']
    assert locs[0]['unset'] is True and locs[1]['unset'] is False
    assert web_control.location_list(str(tmp_path / 'missing.yaml')) == (None, [])
