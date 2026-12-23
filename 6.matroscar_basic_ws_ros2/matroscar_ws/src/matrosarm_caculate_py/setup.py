from setuptools import find_packages, setup

package_name = 'matrosarm_caculate_py'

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
            'matrosarm_caculate = matrosarm_caculate_py.matrosarm_caculate:main',
            'matrosarm_caculate_test = matrosarm_caculate_py.matrosarm_caculate_test:main'
        ],
    },
)
