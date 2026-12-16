from setuptools import setup
from glob import glob
setup(name='crazyflie_aruco_drop_test',version='0.1.0',packages=['crazyflie_aruco_drop_test','crazyflie_aruco_drop_test.m3_host'],
 data_files=[('share/ament_index/resource_index/packages',['resource/crazyflie_aruco_drop_test']),
 ('share/crazyflie_aruco_drop_test',['package.xml','README.md']),
 ('share/crazyflie_aruco_drop_test/config',glob('config/*')),
 ('share/crazyflie_aruco_drop_test/launch',glob('launch/*launch.py')),
 ('share/crazyflie_aruco_drop_test/docs',glob('docs/*.md')+glob('docs/*.json'))],
 install_requires=['setuptools','numpy','PyYAML'],tests_require=['pytest'],entry_points={'console_scripts':[
 'experiment = crazyflie_aruco_drop_test.experiment_node:main',
 'analyze = crazyflie_aruco_drop_test.analysis:main',
 'replay = crazyflie_aruco_drop_test.replay:main']})
