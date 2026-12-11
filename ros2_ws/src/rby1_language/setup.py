from glob import glob
from setuptools import setup

NAME = 'rby1_language'

setup(
    name=NAME, version='0.1.0', packages=[NAME],
    py_modules=[f'{NAME}.backend.{module}' for module in ['natural_language_task_parser']],
    package_dir={f'{NAME}.backend': '../../../integrations/legacy_ros2/sm_natural_language_task/sm_natural_language_task'},
    data_files=[
        ('share/rby1_language/licenses', ['../../../LICENSE', '../../../LICENSING.md', '../../../THIRD_PARTY_NOTICES.md']),
        ('share/rby1_language/licenses/LICENSES', glob('../../../LICENSES/*')),

        ('share/ament_index/resource_index/packages', ['resource/' + NAME]),
        ('share/' + NAME, ['package.xml']),
    ],
    install_requires=['setuptools'], zip_safe=False,
    maintainer='RBY1 research', maintainer_email='hyunwookoo13@users.noreply.github.com',
    description='Bounded ROS 2 instruction parsing.', license='AGPL-3.0-only AND MIT',
    entry_points={'console_scripts': [f'language = {NAME}.node:main']},
)
