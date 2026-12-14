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

"""Read the HX5 fingertip version before ros2_control opens the serial port."""

import argparse
import importlib
import sys
import warnings


FINGERTIP_VERSION_ADDRESS = 113
HAND_MODELS = {0: 'hx5_d20_rev2', 1: 'hx5_d20_rev3'}
BAUD_RATE = 4_000_000
ALERT_BIT = 0x80
INSTRUCTION_ERROR_MASK = 0x7F


class HandDetectionError(RuntimeError):
    """Report a failed or unsupported fingertip-version read."""


def detect_hand_models(port_name, controller_ids, *, baud_rate=BAUD_RATE, sdk=None):
    """Read one byte per controller and release the port before returning model names."""
    controller_ids = tuple(dict.fromkeys(controller_ids))
    if not port_name or not controller_ids or baud_rate <= 0:
        raise ValueError('A serial port, at least one controller ID, and a baud rate are required')
    if sdk is None:
        try:
            sdk = importlib.import_module('dynamixel_sdk')
        except ImportError as exc:
            if exc.name == 'serial':
                hint = 'Install python3-serial (pyserial) in the environment running ros2 launch.'
            else:
                hint = ('Install/source dynamixel_sdk and its Python dependencies '
                        'in the environment running ros2 launch.')
            raise HandDetectionError(
                f'Cannot import dynamixel_sdk using {sys.executable}: {exc}. {hint}'
            ) from exc

    port = sdk.PortHandler(port_name)
    opened = False
    try:
        opened = port.openPort()
        if not opened:
            raise HandDetectionError(f'Cannot open hand detection port {port_name}')
        if not port.setBaudRate(baud_rate):
            raise HandDetectionError(f'Cannot set {port_name} to {baud_rate} baud')
        packet = sdk.PacketHandler(2.0)
        models = {}
        for controller_id in controller_ids:
            for _ in range(3):
                version, result, error = packet.read1ByteTxRx(
                    port, controller_id, FINGERTIP_VERSION_ADDRESS)
                if result == sdk.COMM_SUCCESS:
                    break
            if result != sdk.COMM_SUCCESS:
                raise HandDetectionError(
                    f'Cannot read Finger Tip Version at address {FINGERTIP_VERSION_ADDRESS} '
                    f'from controller {controller_id} on {port_name}: '
                    f'{packet.getTxRxResult(result)}')
            # Protocol 2.0 separates the hardware Alert bit from instruction errors.
            # A watchdog fault can set Alert while this read still returns valid data.
            if error & INSTRUCTION_ERROR_MASK:
                raise HandDetectionError(
                    f'Controller {controller_id} on {port_name} rejected the fingertip read: '
                    f'{packet.getRxPacketError(error)}')
            if error & ALERT_BIT:
                warnings.warn(
                    f'Controller {controller_id} on {port_name} reports a hardware alert, '
                    'but the fingertip-version read succeeded. Detection does not clear '
                    'the hardware fault.', RuntimeWarning, stacklevel=2)
            if version not in HAND_MODELS:
                raise HandDetectionError(
                    f'Unsupported Finger Tip Version {version} from controller {controller_id} '
                    f'on {port_name}; expected 0 (rev2) or 1 (rev3)')
            models[controller_id] = HAND_MODELS[version]
        return models
    except OSError as exc:
        raise HandDetectionError(f'Hand detection failed on {port_name}: {exc}') from exc
    finally:
        if opened:
            port.closePort()


def main(args=None):
    """Read fingertip revisions from the command line without starting any robot nodes."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', required=True, help='USB port used by the hand launch file')
    parser.add_argument('--controller-id', type=int, choices=(110, 140), action='append',
                        required=True, help='110 for right, 140 for left; repeat for both hands')
    parser.add_argument('--baud-rate', type=int, default=BAUD_RATE)
    options = parser.parse_args(args)
    try:
        models = detect_hand_models(
            options.port, options.controller_id, baud_rate=options.baud_rate)
    except (HandDetectionError, ValueError) as exc:
        print(str(exc), file=sys.stderr)
        return 1
    for controller_id, model in models.items():
        print(f'{controller_id}: {model}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
