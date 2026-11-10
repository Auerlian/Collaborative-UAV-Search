from setuptools import find_packages, setup

package_name = 'drone_frontend'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=[
        'setuptools',
        'numpy',
        'scipy',
        'open3d',
    ],
    zip_safe=True,
    maintainer='ahmadsulaiman',
    maintainer_email='axs2100@student.bham.ac.uk',
    description='Keyframe processor node for drone measurements',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'keyframe_processor = drone_frontend.keyframe_processor:main',
        ],
    },
)