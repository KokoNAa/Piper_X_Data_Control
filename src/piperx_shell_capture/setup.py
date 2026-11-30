from glob import glob
from setuptools import setup

setup(
    name='piperx_shell_capture', version='0.2.0',
    packages=['piperx_shell_capture'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/piperx_shell_capture']),
        ('share/piperx_shell_capture', ['package.xml']),
        ('share/piperx_shell_capture/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    entry_points={'console_scripts': ['shell_capture = piperx_shell_capture.cli:main',
                                     'rc3_capture = piperx_shell_capture.cli:rc3_main',
                                     'pea_capture = piperx_shell_capture.pea_cli:main']},
)
