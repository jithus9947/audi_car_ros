from glob import glob
from setuptools import find_packages, setup
package_name = 'audi_car_ros'
setup(name=package_name, version='0.1.0', packages=find_packages(), zip_safe=False,
      package_data={package_name: ['web/index.html']},
      install_requires=['setuptools', 'pyserial>=3.3,<4'],
      tests_require=['pytest'],  # lets colcon test run test/ with pytest (ament_python convention)
      data_files=[('share/ament_index/resource_index/packages', ['resource/' + package_name]),
                  ('share/' + package_name, ['package.xml']),
                  ('share/' + package_name + '/config', glob('config/*.yaml')),
                  ('share/' + package_name + '/description', glob('description/*')),
                  ('share/' + package_name + '/rviz', glob('rviz/*')),
                  ('share/' + package_name + '/launch', glob('launch/*.launch.py'))],
      entry_points={'console_scripts': [
          'actuation_node = audi_car_ros.actuation_node:main',
          'teleop_node = audi_car_ros.teleop_node:main',
          'identification_node = audi_car_ros.identification_node:main',
          'ultrasonic_node = audi_car_ros.ultrasonic_node:main',
          'ego_motion_node = audi_car_ros.ego_motion_node:main',
          'battery_node = audi_car_ros.battery_node:main',
          'dashboard = audi_car_ros.dashboard:main',
      ]})
