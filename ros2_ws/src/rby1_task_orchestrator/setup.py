from glob import glob
from setuptools import setup,find_packages
setup(name='rby1_task_orchestrator',version='0.3.0',packages=find_packages(),
 data_files=[
        ('share/rby1_task_orchestrator/licenses', ['../../../LICENSE', '../../../LICENSING.md', '../../../THIRD_PARTY_NOTICES.md']),
        ('share/rby1_task_orchestrator/licenses/LICENSES', glob('../../../LICENSES/*')),
        ('share/ament_index/resource_index/packages',['resource/rby1_task_orchestrator']),
 ('share/rby1_task_orchestrator',['package.xml']),('share/rby1_task_orchestrator/launch',glob('launch/*.launch.py'))],
 install_requires=['setuptools'],zip_safe=False,maintainer='RBY1 research',
 maintainer_email='hyunwookoo13@users.noreply.github.com',license='AGPL-3.0-only',
 description='Natural-language orchestration with one continuous SDK owner',
 entry_points={'console_scripts':['task_orchestrator = rby1_task_orchestrator.node:main',
                                 'task_client = rby1_task_orchestrator.client:main']})
