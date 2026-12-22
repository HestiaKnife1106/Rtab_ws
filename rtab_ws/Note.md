# Dev Notes  

## Run *"Navigate through poses"*  
1. launch *sensor*  
2. launch *navigation.launch.py* from path_planner_server pkg  
3. launch *navigatethroughposes* from navigaethroighposes pkg  

## Configs  
- [local cost map](src/path_planner_server/config/controller.yaml)

## Install Dependent Packages with `rosdep`  
```bash
rosdep install --from-paths src/${PKG_NAME} --ignore-src -r -y
```  

## Replace text with `sed`  
- [stack overflow](https://stackoverflow.com/a/525612)  
```bash
sed -i -e 's/#force_color_prompt=yes/force_color_prompt=yes/' ~/.bashrc
```
## ros2bag_editor-1.1.0-Linux  
- [Download release from](https://github.com/alesof/rosbag2_editor)  

## Fixed Issues  

### Image Build stuck at `RUN rosdep update`  
```
[ 8/15] RUN rosdep update:
6.744 ERROR: unable to process source [https://raw.githubusercontent.com/ros/rosdistro/master/rosdep/python.yaml]:
...
```  
- prune the builder  
```bash
 docker buildx prune
```  

## Packages  
- [ros2_aruco](https://github.com/JMU-ROBOTICS-VIVA/ros2_aruco/tree/humble)  
    - [another aruco package I found](https://github.com/pal-robotics/aruco_ros)  

## Reference  
- [ros2 humble realsense d435i in gazebo for RTAB-Map](https://github.com/introlab/rtabmap_ros/issues/1070)   
- [ros2 realsense gazebo classic plugin](https://github.com/pal-robotics/realsense_gazebo_plugin/tree/foxy-devel)  
- [Docking Tutorial](https://ros.ncnynl.com/en/nav2/tutorials/docs/using_docking.html)  
- [Edit 2D map in](https://docs.nav2.org/tutorials/docs/navigation2_with_keepout_filter.html)  