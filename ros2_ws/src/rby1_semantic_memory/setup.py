from glob import glob
from setuptools import setup

NAME = 'rby1_semantic_memory'

setup(
    name=NAME, version='0.1.0', packages=[NAME],
    py_modules=[f'{NAME}.backend.{module}' for module in ['semantic_db']],
    package_dir={f'{NAME}.backend': '../../../integrations/legacy_ros2/sm_semantic_map/sm_semantic_map'},
    data_files=[
        ('share/rby1_semantic_memory/licenses', ['../../../LICENSE', '../../../LICENSING.md', '../../../THIRD_PARTY_NOTICES.md']),
        ('share/rby1_semantic_memory/licenses/LICENSES', glob('../../../LICENSES/*')),

        ('share/ament_index/resource_index/packages', ['resource/' + NAME]),
        ('share/' + NAME, ['package.xml']), ('share/rby1_semantic_memory/config', ['../rby1_mobile_manipulation/config/base_navigation.json']),
    ],
    install_requires=['setuptools'], zip_safe=False,
    maintainer='RBY1 research', maintainer_email='hyunwookoo13@users.noreply.github.com',
    description='SemanticMapDB ingestion and read-only queries.', license='AGPL-3.0-only AND MIT',
    entry_points={'console_scripts': [f'semantic_memory = {NAME}.node:main']},
)
