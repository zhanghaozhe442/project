from setuptools import setup
package_name = 'laser_to_pcl'
setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={
        'console_scripts': [
            'scan_to_pcl = laser_to_pcl.scan_to_pcl:main',
        ],
    },
)
