# Copyright 2026 ROBOTIS CO., LTD.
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
#
# Author: Hyunwoo Nam

"""Resolve hand models before any launch action can open the hardware port."""

from launch.actions import SetLaunchConfiguration
from launch.conditions import IfCondition
from launch.logging import get_logger
from launch.substitutions import LaunchConfiguration

from robotis_hand_bringup.hand_detection import detect_hand_models


def resolve_hand_models(context, *, model_argument, controllers):
    """Select one revision for the supplied controller IDs before starting nodes."""
    requested = LaunchConfiguration(model_argument).perform(context)
    if requested not in ('auto', 'hx5_d20_rev1', 'hx5_d20_rev2', 'hx5_d20_rev3'):
        raise RuntimeError(f'Unsupported hand model: {requested}')
    simulated = any(
        IfCondition(LaunchConfiguration(name, default='false')).evaluate(context)
        for name in ('use_sim', 'use_mock_hardware'))

    if requested == 'auto' and not simulated:
        port_name = LaunchConfiguration('port_name').perform(context)
        models = detect_hand_models(port_name, controllers)
        detected = ', '.join(
            f'ID {controller_id} -> {models[controller_id]}' for controller_id in controllers)
        if len(set(models.values())) != 1:
            raise RuntimeError(
                'Both hands must use the same fingertip revision; detected ' + detected)
        model = next(iter(models.values()))
        message = f'Hand detection on {port_name}: {detected}'
    else:
        model = 'hx5_d20_rev2' if requested == 'auto' else requested
        message = f'Using {model}' + (' for simulation/mock hardware' if simulated else '')

    get_logger('hand_detection').info(message)
    return [SetLaunchConfiguration(model_argument, model)]
