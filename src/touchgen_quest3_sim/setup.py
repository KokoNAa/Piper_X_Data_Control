from setuptools import setup, find_packages
from glob import glob
setup(
    name='touchgen_quest3_sim', version='0.3.0', packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/touchgen_quest3_sim']),
        ('share/touchgen_quest3_sim', ['package.xml']),
        ('share/touchgen_quest3_sim/web', glob('web/*')),
        ('share/touchgen_quest3_sim/launch', glob('launch/*')),
    ],
    install_requires=['setuptools'],
    entry_points={'console_scripts': ['quest_bridge = touchgen_quest3_sim.bridge:main']},
)
