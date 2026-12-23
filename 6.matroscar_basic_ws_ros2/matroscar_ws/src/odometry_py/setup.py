from setuptools import find_packages, setup

package_name = 'odometry_py'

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
            'odom_twowheel = odometry_py.odom_twowheel:main',
            'odom2tf = odometry_py.odom2tf:main',
            'odom_mec = odometry_py.odom_mec:main'
        ],
    },
)
