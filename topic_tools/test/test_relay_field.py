# Copyright 2026 Rahul-cs50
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

import pytest
from std_msgs.msg import String
from topic_tools.relay_field import RelayField


def evaluate(expression, m):
    # _eval_in_dict_impl does not use the node, so no ROS context is needed.
    relay = RelayField.__new__(RelayField)
    return relay._eval_in_dict_impl(expression, None, {'m': m})


@pytest.mark.parametrize('frame_id', ['map', 'copy', 'os', 'id', 'base_link', 'odom'])
def test_literal_string_is_kept(frame_id):
    assert evaluate({'frame_id': frame_id}, String(data='x')) == {'frame_id': frame_id}


@pytest.mark.parametrize('value, expected', [
    ('False', False), ('None', None), ('1e3', 1000.0), ('0o17', 15), ("'map'", 'map'),
])
def test_python_literal_is_evaluated(value, expected):
    assert evaluate({'data': value}, String(data='x')) == {'data': expected}


def test_expression_on_input_is_evaluated():
    result = evaluate(
        {'stamp': {'sec': 'len(m.data)'}, 'frame_id': 'm.data'}, String(data='map'))
    assert result == {'stamp': {'sec': 3}, 'frame_id': 'map'}


def test_expression_with_leading_space_is_evaluated():
    assert evaluate({'frame_id': '  m.data'}, String(data='x')) == {'frame_id': 'x'}


def test_expression_with_unknown_name_is_kept():
    expression = {'frame_id': 'm.data + unknown'}
    assert evaluate(expression, String(data='x')) == expression
