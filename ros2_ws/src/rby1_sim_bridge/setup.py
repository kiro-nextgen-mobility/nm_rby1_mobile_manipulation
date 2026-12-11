from glob import glob
from setuptools import setup
setup(name='rby1_sim_bridge', version='0.1.0', packages=['rby1_sim_bridge'],
    data_files=[
        ('share/rby1_sim_bridge/licenses', ['../../../LICENSE', '../../../LICENSING.md', '../../../THIRD_PARTY_NOTICES.md']),
        ('share/rby1_sim_bridge/licenses/LICENSES', glob('../../../LICENSES/*')),
        ('share/ament_index/resource_index/packages',['resource/rby1_sim_bridge']),
                ('share/rby1_sim_bridge',['package.xml','../../../assets/grippers/rgbd_transport.py']),
                ('share/rby1_sim_bridge/config',['config/3090_wired_cyclonedds.xml'])],
    install_requires=['setuptools','numpy'], zip_safe=False,
    maintainer='RBY1 research', maintainer_email='hyunwookoo13@users.noreply.github.com',
    description='Packaged existing Isaac RGB-D and simulator JSON gateway.',
    license='AGPL-3.0-only',
    entry_points={'console_scripts':[
        'rgbd_bridge = rby1_sim_bridge.rgbd:main',
        'sim_gateway = rby1_sim_bridge.gateway:main']})
