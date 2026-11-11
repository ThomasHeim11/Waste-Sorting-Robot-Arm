from setuptools import find_packages, setup

package_name = 'sorter_control'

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
    maintainer='thomas',
    maintainer_email='wearedreamin@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'perception = sorter_control.perception:main',
            'gripper = sorter_control.helpers.gripper:main',
            'pick_place = sorter_control.pick_place:main',
            'spawner = sorter_control.spawner:main',
            'stopgo_pick = sorter_control.stopgo_pick:main',
            'stopgo_tracker = sorter_control.stopgo_tracker:main',
            'tracker = sorter_control.tracker:main',
        ],
    },
)
