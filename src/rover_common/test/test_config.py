from rover_common.config import flatten


def test_flatten_drops_none_and_nests():
    out = flatten({'a': 1, 'b': {'c': None, 'd': [1, 2]}, 'e': None})
    assert out == {'a': 1, 'b.d': [1, 2]}


def test_footprint_polygon():
    from rover_common.config import footprint_polygon
    s = footprint_polygon({'footprint': {'min_x': -1, 'max_x': 1, 'min_y': -0.5,
                                         'max_y': 0.5, 'padding': 0.1}})
    assert s == '[[1.100, 0.600], [1.100, -0.600], [-1.100, -0.600], [-1.100, 0.600]]'


def test_deep_merge_and_replace():
    from rover_common.config import deep_merge
    base = {'a': {'x': 1, 'y': 2}, 'p': {'dwb': 1, 'keep': 2}, 'l': [1]}
    out = deep_merge(base, {'a': {'y': 3}, 'p': {'__replace__': True, 'rpp': 5}, 'l': [2]})
    assert out == {'a': {'x': 1, 'y': 3}, 'p': {'rpp': 5}, 'l': [2]}


def test_iter_ros_parameters():
    from rover_common.config import iter_ros_parameters
    p = {'n1': {'ros__parameters': {'a': 1}},
         'cm': {'cm': {'ros__parameters': {'b': 2}}}}
    assert [d for d in iter_ros_parameters(p)] == [{'a': 1}, {'b': 2}]
