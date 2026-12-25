# Copyright 2026 Eduardo Carvalho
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

import os
import subprocess
import sys

from rclpy.utilities import remove_ros_args


def main():
    app_path = os.path.join(os.path.dirname(__file__), 'app.py')
    extra_args = remove_ros_args(sys.argv)[1:]
    cmd = [
        sys.executable,
        '-m',
        'streamlit',
        'run',
        app_path,
        '--server.address=0.0.0.0',
        '--server.port=8501',
        '--server.headless=true',
        *extra_args,
    ]
    raise SystemExit(subprocess.call(cmd))
