from setuptools import find_packages, setup

package_name = 'matroscar_inspection_py'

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
            'matroscar_inspection = matroscar_inspection_py.inspection_test:main',
            'inspection_car = matroscar_inspection_py.inspection_car:main',
            'image_safety_evaluation = matroscar_inspection_py.image_safety_evaluation:main'
        ],
    },
)
