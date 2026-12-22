# RTAB_Nav2_ArUco  

## Usage  

- Build  
    ```bash
    colcon build
    ```
    - Source in each terminal  
        ```bash
        source install/setup.bash
        ```

### Navigation  

- Bringup tracer and sensors  
    ```bash
    ros2 launch tracer_base sensor.xml
    ```

- Launch Map server  
    ```bash
    ros2 launch path_planner_server navigation.launch.py
    ```

- Start Navigation
    ```bash
    ros2 run navigatethroughposes my_navigatethroughposes
    ```

- Connect to can0

    ```bash
    bash src/ugv_sdk/scripts/bringup_can2usb_500k.bash
    ```

### RTAB Mapping

- Bringup tracer and sensors  
    ```bash
    ros2 launch tracer_base sensor.xml
    ```

- Launch rtab
    located at...
    ```bash
    ros2 launch tracer_base rtb.xml
    ```
    
- db viewer

    ```bash
    rtabmap-databaseViewer {DB_FILE}
    ```
    file -> export optimized 2D map
    naviation.launch.py