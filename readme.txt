#Run the Gazebo Simulation
#launch the robot in the simulation
#map the area using 3d lidar
#start the Nav2 using the map

After launching the Nav2 with map
run python3 final.py

Run the following commands for different scenarios

------- Scenario-1 -------------
ros2 topic pub --once /scenario std_msgs/msg/String "data: 'S1'"
ros2 topic pub --once /order std_msgs/msg/String "data: 'table1'"   # change the table whatever you want



------- Scenario-2 -------------
ros2 topic pub --once /scenario std_msgs/msg/String "data: 'S2'"
ros2 topic pub --once /order std_msgs/msg/String "data: 'table1'"   # change the table whatever you want
ros2 topic pub --once /confirm std_msgs/msg/Bool "data: true"   # kitchen
ros2 topic pub --once /confirm std_msgs/msg/Bool "data: true"   # table



------- Scenario-3 -------------
ros2 topic pub --once /scenario std_msgs/msg/String "data: 'S3'"
ros2 topic pub --once /order std_msgs/msg/String "data: 'table1'"   # change the table whatever you want
ros2 topic pub --once /confirm std_msgs/msg/Bool "data: true"   # confirm kitchen only



------- Scenario-4 -------------
ros2 topic pub --once /scenario std_msgs/msg/String "data: 'S4'"
ros2 topic pub --once /order std_msgs/msg/String "data: 'table1'"   # change the table whatever you want
ros2 topic pub --once /cancel std_msgs/msg/Bool "data: true"    # cancel anytime



------- Scenario-5 -------------
ros2 topic pub --once /scenario std_msgs/msg/String "data: 'S5'"
ros2 topic pub --once /order std_msgs/msg/String "data: 'table1,table2,table3'"
ros2 topic pub --once /confirm std_msgs/msg/Bool "data: true"   # kitchen
ros2 topic pub --once /confirm std_msgs/msg/Bool "data: true"   # each table



------- Scenario-6 -------------
ros2 topic pub --once /scenario std_msgs/msg/String "data: 'S6'"
ros2 topic pub --once /order std_msgs/msg/String "data: 'table1,table2,table3'"
ros2 topic pub --once /confirm std_msgs/msg/Bool "data: true"   # kitchen
# skip table1 (timeout), confirm table2, confirm table3



------- Scenario-7 -------------
ros2 topic pub --once /scenario std_msgs/msg/String "data: 'S7'"
ros2 topic pub --once /order std_msgs/msg/String "data: 'table1,table2,table3'"
ros2 topic pub --once /confirm std_msgs/msg/Bool "data: true"            # kitchen
ros2 topic pub --once /cancel_table std_msgs/msg/String "data: 'table2'" # cancel table2
ros2 topic pub --once /confirm std_msgs/msg/Bool "data: true"            # table1
ros2 topic pub --once /confirm std_msgs/msg/Bool "data: true"            # table3
