from glob import glob
from setuptools import find_packages, setup


PACKAGE_NAME = 'rby1_mobile_manipulation'

setup(
    name=PACKAGE_NAME,
    version='0.3.0',
    packages=find_packages(exclude=['tests']),
    data_files=[
        ('share/rby1_mobile_manipulation/licenses', ['../../../LICENSE', '../../../LICENSING.md', '../../../THIRD_PARTY_NOTICES.md']),
        ('share/rby1_mobile_manipulation/licenses/LICENSES', glob('../../../LICENSES/*')),

        ('share/ament_index/resource_index/packages', ['resource/' + PACKAGE_NAME]),
        ('share/' + PACKAGE_NAME, ['package.xml']),
        ('share/' + PACKAGE_NAME + '/launch', glob('launch/*.launch.py')),
        ('share/' + PACKAGE_NAME + '/config', glob('config/*.json') + ['config/thor_skill.yaml', 'config/thor_wired_cyclonedds.xml']),
    ],
    install_requires=['setuptools', 'numpy', 'scipy'],
    zip_safe=False,
    maintainer='RBY1 research',
    maintainer_email='hyunwookoo13@users.noreply.github.com',
    description='Single-loop RBY1 SDK mobile manipulation controller and ROS 2 interface.',
    license='AGPL-3.0-only',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'rby1_skill_coordinator = rby1_mobile_manipulation.skill_coordinator:main',
            'rby1_plan_coordinator = rby1_mobile_manipulation.plan_coordinator:main',
            'rby1_controller = rby1_mobile_manipulation.ros_node:main',
            'rby1_stage1 = rby1_mobile_manipulation.cli:main',
        ],
    },
)
