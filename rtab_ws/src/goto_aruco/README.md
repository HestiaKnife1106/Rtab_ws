# goto_aruco  

## Launch indivifual test  

Launch ArUco detection w/ sensor and rviz  

```bash
ros2 launch ros2_aruco aruco_test.launch.py
```

Run Action Server Node  

```bash
ros2 run goto_aruco goto_aruco_action_server
```

Run Action Service Node  

```bash
python3 src/goto_aruco/goto_aruco/GoToArucoActionClient.py
```
