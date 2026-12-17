from setuptools import setup
package_name = 'vlm_bridge'
setup(name=package_name,version='0.1.0',packages=[package_name],data_files=[
    ('share/ament_index/resource_index/packages',['resource/'+package_name]),
    ('share/'+package_name,['package.xml','demo_camera.jpg']),
],install_requires=['setuptools'],zip_safe=True,maintainer='robot-team',maintainer_email='robot@example.invalid',description='ROS2 camera to Tailscale WebSocket to Windows cloud VLM, with ROS2 results',license='Apache-2.0',entry_points={'console_scripts':['vlm_bridge_node = vlm_bridge.bridge_node:main','vlm_mock_camera = vlm_bridge.mock_camera:main']})
