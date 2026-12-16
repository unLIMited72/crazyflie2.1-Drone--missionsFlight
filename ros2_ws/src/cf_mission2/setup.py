from setuptools import setup
setup(name='cf_mission2',version='0.1.0',packages=['cf_mission2'],data_files=[
 ('share/ament_index/resource_index/packages',['resource/cf_mission2']),
 ('share/cf_mission2',['package.xml']),('share/cf_mission2/launch',['launch/m1_m2.launch.py'])],
 install_requires=['numpy'],entry_points={'console_scripts':[
 'mission2_node=cf_mission2.ros_node:main','mission_coordinator=cf_mission2.coordinator_node:main']})
