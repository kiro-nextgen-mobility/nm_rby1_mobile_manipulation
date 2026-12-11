from glob import glob
from setuptools import setup
setup(name='rby1_bringup',version='0.3.0',packages=['rby1_bringup'],
 data_files=[
        ('share/rby1_bringup/licenses', ['../../../LICENSE', '../../../LICENSING.md', '../../../THIRD_PARTY_NOTICES.md']),
        ('share/rby1_bringup/licenses/LICENSES', glob('../../../LICENSES/*')),
        ('share/ament_index/resource_index/packages',['resource/rby1_bringup']),
 ('share/rby1_bringup',['package.xml']),
 ('share/rby1_bringup/config',glob('config/*')),
 ('share/rby1_bringup/launch',glob('launch/*.launch.py'))],
 install_requires=['setuptools'],zip_safe=False,maintainer='RBY1 research',
 maintainer_email='hyunwookoo13@users.noreply.github.com',license='AGPL-3.0-only',
 description='Host profiles and staged modular bringup.',
 entry_points={'console_scripts':['contract_check = rby1_bringup.contract_check:main']})
