import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'amr_aruco_tracker'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        # ament 인덱스 등록 파일 (ros2 run / ros2 pkg list에서 패키지를 인식하게 함)
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # launch/*.launch.py 파일 설치 (ros2 launch amr_aruco_tracker ... 사용 가능)
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='장태원',
    maintainer_email='hv-04@example.com',
    description='정지 후 5장×ROI를 수신해 ArUco ID를 판독하고 aruco/result로 응답하는 ROS 2 노드',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            # ros2 run amr_aruco_tracker amr_aruco_tracker_node 로 실행할 수 있게 등록
            'amr_aruco_tracker_node = amr_aruco_tracker.amr_aruco_tracker_node:main',
        ],
    },
)
