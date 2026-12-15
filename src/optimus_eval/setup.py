# Copyright 2026 Optimus Team
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
# THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
# THE SOFTWARE.

from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'optimus_eval'

setup(
    name=package_name,
    version='0.2.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*')),
        (os.path.join('share', package_name, 'plotjuggler'), glob('plotjuggler/*')),
        (os.path.join('share', package_name, 'benchmarks'), ['benchmarks/README.md']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Optimus Team',
    maintainer_email='team@example.com',
    description=(
        'Centralized evaluation, HUDs, benchmarking, and debug visualization '
        'for Optimus AMR.'
    ),
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'sim_evaluator_node = optimus_eval.sim_evaluator_node:main',
            'sim_hud_node = optimus_eval.sim_hud_node:main',
            'hw_evaluator_node = optimus_eval.hw_evaluator_node:main',
            'hw_hud_node = optimus_eval.hw_hud_node:main',
            'debug_viz_node = optimus_eval.debug_viz_node:main',
        ],
    },
)
