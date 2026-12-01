from setuptools import setup

package_name = 'theta_x_fake'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Legged Robotics Lab',
    maintainer_email='maintainers@leggedrobotics-usp.org',
    description='Fake THETA X capture service for simulation',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'fake_capture = theta_x_fake.fake_node:main',
    ]},
)
