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
