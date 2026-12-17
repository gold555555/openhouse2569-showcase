from setuptools import find_packages, setup

package_name = 'vr_bridge'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    package_data={'vr_bridge': ['arena_config.json']},
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Open House Robot Team',
    maintainer_email='robot@example.invalid',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'vr_bridge_node = vr_bridge.vr_bridge_node:main',
        ],
    },
)
