from pathlib import Path
from xml.etree import ElementTree

import pytest
from ament_index_python.packages import get_package_share_directory


@pytest.mark.parametrize('world,expected', [
    ('task1_lane_following.sdf', [-0.2, 0.2]),
    ('task2_obstacle_avoidance.sdf', [-0.2, 0.2, 0.6]),
])
def test_installed_world_tape_dimensions(world, expected):
    share = Path(get_package_share_directory('mct443_gazebo'))
    models = ElementTree.parse(share / 'worlds' / world).findall('world/model')
    tape = [model for model in models if model.get('name').startswith('lane_')]
    centers = []
    for model in tape:
        x, y, *_ = map(float, model.findtext('pose').split())
        length, _, _ = map(float, model.findtext('link/visual/geometry/box/size').split())
        assert x == 5.0
        assert length == 10.0
        assert model.find('link/collision') is None
        centers.append(y)
    assert sorted(centers) == expected
