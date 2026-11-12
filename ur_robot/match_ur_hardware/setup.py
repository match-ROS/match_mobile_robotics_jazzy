from glob import glob
from setuptools import setup, find_packages

setup(name='match_ur_hardware',version='0.1.0',packages=find_packages(),
      data_files=[('share/ament_index/resource_index/packages',['resource/match_ur_hardware']),
                  ('share/match_ur_hardware',['package.xml','README.md']),
                  ('share/match_ur_hardware/launch',glob('launch/*.launch.py'))],
      install_requires=['setuptools'],zip_safe=True,
      maintainer='rosmatch',maintainer_email='rosmatch@example.com',license='MIT',
      description='Local multi-UR hardware adapter',
      entry_points={'console_scripts':['ur_operation = match_ur_hardware.operations:main']})
