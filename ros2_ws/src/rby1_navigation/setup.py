from glob import glob
from setuptools import find_packages, setup

setup(name='rby1_navigation', version='0.1.0', packages=find_packages(),
      data_files=[
        ('share/rby1_navigation/licenses', ['../../../LICENSE', '../../../LICENSING.md', '../../../THIRD_PARTY_NOTICES.md']),
        ('share/rby1_navigation/licenses/LICENSES', glob('../../../LICENSES/*')),
        ('share/ament_index/resource_index/packages', ['resource/rby1_navigation']),
                  ('share/rby1_navigation', ['package.xml']),
                  ('share/rby1_navigation/launch', glob('launch/*.launch.py')),
                  ('share/rby1_navigation/config', glob('config/*'))],
      install_requires=['setuptools'], zip_safe=False,
      maintainer='RBY1 research', maintainer_email='hyunwookoo13@users.noreply.github.com',
      license='AGPL-3.0-only',
      description='Read-only localization and Nav2 velocity-reference servers.',
      entry_points={'console_scripts': ['localization_bridge = rby1_navigation.bridge:main']})
