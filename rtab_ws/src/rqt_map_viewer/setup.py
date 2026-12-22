from setuptools import find_packages, setup

package_name = 'rqt_map_viewer'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        # ⬇️ 這裡改成這樣（去掉多餘的 share）
         ('share/rqt_map_viewer', ['package.xml', 'plugin.xml']),
    ],
    install_requires=[
        'setuptools',
        'rclpy',
        'nav_msgs',
        'geometry_msgs',
        'rqt_gui_py',
        'python_qt_binding',
        'opencv-python',
    ],
    zip_safe=True,
    maintainer='robotic',
    maintainer_email='robotic@todo.todo',
    description='RQt plugin for viewing /map, /amcl_pose, and /path',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'rqt_gui_py.plugin': [
            'rqt_map_viewer = rqt_map_viewer.map_plugin:MapViewerPlugin'
        ],
    },
)
