from setuptools import find_packages, setup

package_name = 'camera_py'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='zsz',
    maintainer_email='zsz@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'camera_bringup = camera_py.camera_bringup:main',
            'camera_bringup_old = camera_py.camera_bringup_old:main',
            'size_correct = camera_py.size_correct:main',
            'view_correct = camera_py.view_correct:main',
        ],
    },
)
