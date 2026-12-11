from glob import glob
from setuptools import setup

NAME = 'rby1_perception'

setup(
    name=NAME, version='0.3.0', packages=[NAME],
    py_modules=[f'{NAME}.backend.{module}' for module in ['two_camera_detection', 'rgbd_geometry', 'ros_rgbd_input', 'detection_instances', 'render_detected_map', 'freeze_topdown_candidate']] + [f'{NAME}.clock_backend.sim_json'],
    package_dir={f'{NAME}.backend': '../../../tools',
                 f'{NAME}.clock_backend': '../rby1_mobile_manipulation/rby1_mobile_manipulation/adapters'},
    data_files=[
        ('share/rby1_perception/licenses', ['../../../LICENSE', '../../../LICENSING.md', '../../../THIRD_PARTY_NOTICES.md']),
        ('share/rby1_perception/licenses/LICENSES', glob('../../../LICENSES/*')),

        ('share/ament_index/resource_index/packages', ['resource/' + NAME]),
        ('share/' + NAME, ['package.xml']),
    ],
    install_requires=['setuptools'], zip_safe=False,
    maintainer='RBY1 research', maintainer_email='hyunwookoo13@users.noreply.github.com',
    description='Existing table1 RGB-D detector and target freeze.', license='AGPL-3.0-only',
    entry_points={'console_scripts': [f'perception = {NAME}.node:main',f'capture_server = {NAME}.capture:main']},
)
