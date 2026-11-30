import os
from glob import glob

from setuptools import setup

package_name = 'muralistas_web'


def web_files():
    """web/ con sus subcarpetas, para share/muralistas_web/web."""
    out = []
    for folder in sorted({os.path.dirname(f) for f in glob('web/**/*', recursive=True) if os.path.isfile(f)}):
        out.append((os.path.join('share', package_name, folder),
                    [f for f in glob(os.path.join(folder, '*')) if os.path.isfile(f)]))
    return out


setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ] + web_files(),
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Robotics for Inclusion Workshop',
    maintainer_email='jorgelolpez07@gmail.com',
    description='Estación web: vista operador y vista niño, robot en 3D en vivo, dibujo y sesiones.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'estacion = muralistas_web.estacion_node:main',
        ],
    },
)
