from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'lab5_pincher'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Grupo de laboratorio',
    maintainer_email='pendiente@ejemplo.invalid',
    description='Código base del Laboratorio 5 (Phantom X Pincher X100, ROS 2 Lyrical).',
    license='BSD-3-Clause',
    entry_points={
        'console_scripts': [
            'act02_identificar = lab5_pincher.act02_identificar:main',
            'act04_individual = lab5_pincher.act04_individual:main',
            'act05_calibracion = lab5_pincher.act05_calibracion:main',
            'act06_limites = lab5_pincher.act06_limites:main',
            'act06_web = lab5_pincher.act06_web:main',
            'act07_simultaneo = lab5_pincher.act07_simultaneo:main',
            'act08_secuencial = lab5_pincher.act08_secuencial:main',
            'act09_interpolacion = lab5_pincher.act09_interpolacion:main',
            'act10_sinusoide = lab5_pincher.act10_sinusoide:main',
            'act11_fk = lab5_pincher.act11_fk:main',
            'act12_ik = lab5_pincher.act12_ik:main',
            'act13_ensenanza = lab5_pincher.act13_ensenanza:main',
            'act13_web = lab5_pincher.act13_web:main',
            'act14_trazado = lab5_pincher.act14_trazado:main',
            'act15_coreografia = lab5_pincher.act15_coreografia:main',
            'kit_joint_states = lab5_pincher.kit_joint_states:main',
        ],
    },
)
