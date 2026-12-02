from setuptools import setup

package_name = 'forklift_perception'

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
    description='QR Kod Okuma, Konum Hesaplama, Renkli Şerit Takibi ve Engel Algılama Paketi',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'qr_and_line_node = forklift_perception.qr_and_line_node:main',
            'obstacle_monitor_node = forklift_perception.obstacle_monitor_node:main',
            'live_map_builder_node = forklift_perception.live_map_builder_node:main',
            'rfid_mapper_node = forklift_perception.rfid_mapper_node:main',
            'safety_auditor_node = forklift_perception.safety_auditor_node:main',
        ],
    },
)
