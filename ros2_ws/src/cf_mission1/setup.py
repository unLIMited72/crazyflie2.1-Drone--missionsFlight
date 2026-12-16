from setuptools import setup
setup(name='cf_mission1', version='0.1.0', packages=['cf_mission1'],
      data_files=[('share/ament_index/resource_index/packages', ['resource/cf_mission1']),
                  ('share/cf_mission1', ['package.xml']),
                  ('share/cf_mission1/launch',['launch/m1.launch.py','launch/marker0_trial.launch.py'])],
      install_requires=['numpy'], entry_points={'console_scripts':[
          'mission1 = cf_mission1.cli:main', 'mission1_node = cf_mission1.ros_node:main',
          'cf_io_bridge = cf_mission1.ros_bridge:main']})
