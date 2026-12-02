from setuptools import setup

package_name = 'forklift_control'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='TEKNOFEST Otonom Forklift Takımı',
    maintainer_email='team@teknofestforklift.org',
    description='Otonom Forklift Görev Durum Makinesi, PLC Sunucu ve Operatör GUI Paketi',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'plc_server_sim_node = forklift_control.plc_server_sim_node:main',
            'hybrid_mission_node = forklift_control.hybrid_mission_node:main',
            'operator_gui_node = forklift_control.operator_gui_node:main',
            'dashboard_web_node = forklift_control.dashboard_web_node:main',
        ],
    },
)
