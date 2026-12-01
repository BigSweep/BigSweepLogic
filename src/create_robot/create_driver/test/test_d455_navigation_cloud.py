# Copyright 2026 jjhollad
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Validate metric projection and conservative block reduction without hardware."""
import importlib.util
from pathlib import Path
import time

import numpy as np
import pytest
from sensor_msgs.msg import Image, CameraInfo

spec = importlib.util.spec_from_file_location(
    'navigation_cloud', Path(__file__).parents[1] / 'scripts/d455_navigation_cloud.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def inputs(values, encoding='16UC1', bigendian=False, pad=0):
    dtype = ('>' if bigendian else '<') + ('u2' if encoding == '16UC1' else 'f4')
    arr = np.array(values, dtype=dtype)
    height, width = arr.shape
    rows = [row.tobytes() + bytes(pad) for row in arr]
    image = Image(height=height, width=width, encoding=encoding,
                  is_bigendian=int(bigendian), step=width*arr.itemsize+pad,
                  data=b''.join(rows))
    image.header.frame_id = 'depth_optical'
    info = CameraInfo(height=height, width=width)
    info.header.frame_id = 'depth_optical'
    info.p = [2., 0., 0., 0., 0., 2., 0., 0., 0., 0., 1., 0.]
    return image, info


@pytest.mark.parametrize('encoding,bigendian,pad', [
    ('16UC1', False, 0), ('16UC1', True, 4), ('32FC1', False, 8), ('32FC1', True, 0)])
def test_projection_units_byte_order_and_row_padding(encoding, bigendian, pad):
    values = [[1000, 2000], [0, 3000]] if encoding == '16UC1' else [[1., 2.], [0., 3.]]
    image, info = inputs(values, encoding, bigendian, pad)
    before = bytes(image.data)
    xyz = module.depth_xyz(image, info, stride=1)
    np.testing.assert_allclose(xyz, [[0., 0., 1.], [1., 0., 2.], [1.5, 1.5, 3.]], atol=1e-6)
    assert bytes(image.data) == before  # recorded native depth is never modified


def test_block_keeps_nearest_return_at_its_original_pixel():
    image, info = inputs([[3000, 3000, 2000], [3000, 500, 2000], [0, 0, 1000]])
    xyz = module.depth_xyz(image, info, stride=2)
    np.testing.assert_allclose(xyz, [[.25, .25, .5], [2., 0., 2.], [1., 1., 1.]], atol=1e-6)


def test_invalid_depths_do_not_become_obstacles():
    image, info = inputs([[float('nan'), float('inf')], [-1., 4.1]], '32FC1')
    assert module.depth_xyz(image, info).shape == (0, 3)


@pytest.mark.parametrize('fault', ['dimensions', 'frame', 'encoding', 'truncated', 'intrinsics', 'roi'])
def test_rejects_inconsistent_calibration_or_payload(fault):
    image, info = inputs([[1000, 2000]])
    if fault == 'dimensions': info.width += 1
    if fault == 'frame': info.header.frame_id = 'color_optical'
    if fault == 'encoding': image.encoding = 'rgb8'
    if fault == 'truncated': image.data = b''
    if fault == 'intrinsics': info.p[0] = 0.
    if fault == 'roi': info.roi.x_offset = 1
    with pytest.raises(ValueError):
        module.depth_xyz(image, info)


def test_cloud_work_is_skipped_without_demand_or_for_stale_frames():
    from types import SimpleNamespace
    image, info = inputs([[1000]])
    published = []
    publisher = SimpleNamespace(get_subscription_count=lambda: 0, publish=published.append)
    node = SimpleNamespace(image=image, info=info, publisher=publisher,
                           received=time.monotonic(), config={'max_receipt_age_s': .4},
                           get_logger=lambda: SimpleNamespace(warning=lambda *a, **k: None))
    module.NavigationCloud.publish_cloud(node)
    assert node.image is image and not published
    publisher.get_subscription_count = lambda: 1
    node.received = time.monotonic() - 1
    module.NavigationCloud.publish_cloud(node)
    assert node.image is None and not published
