from setuptools import setup
setup(name='cf_mission3',version='0.1.0',packages=['cf_mission3'],data_files=[
 ('share/ament_index/resource_index/packages',['resource/cf_mission3']),
 ('share/cf_mission3',['package.xml']),('share/cf_mission3/launch',['launch/m1_m2_m3.launch.py'])],
 install_requires=['numpy','PyYAML'],entry_points={'console_scripts':['mission3_node=cf_mission3.ros_node:main']})
