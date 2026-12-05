from setuptools import find_packages, setup

package_name = 'drone_flight'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test', 'bayesian_optimization', 'bayesian_optimization.*']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='abdal',
    maintainer_email='axs2099@student.bham.ac.uk',
    description='TODO: Package description',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'drone_flight = drone_flight.flight_publisher:main',
            'drone_flight_2 = drone_flight.flight_publisher_2:main',
            'drone_flight_3 = drone_flight.flight_publisher_3:main',
            'drone_flight_4 = drone_flight.flight_publisher_4:main',
            'drone_flight_5 = drone_flight.flight_publisher_5:main',
            'grid_navigator = drone_flight.grid_navigator:main',
        ],
    },
)
