#  French Door Café Robot (ROS 2)

## 🚀 Overview

This project simulates a café service robot using ROS 2.
The robot navigates between **home, kitchen, and tables** using Nav2 and executes different delivery scenarios such as confirmation, cancellation, and multi-table servicing.

---

## 🛠️ Setup & Execution

### 1. Launch Simulation

* Run Gazebo simulation
* Spawn the robot
* Map the environment using 3D LiDAR
* Launch Nav2 with the generated map

### 2. Start Main Node

```bash
python3 final.py
```

---

## 🎯 Scenarios

### 🔹 Scenario 1 — Basic Delivery

```bash
ros2 topic pub --once /scenario std_msgs/msg/String "data: 'S1'"
ros2 topic pub --once /order std_msgs/msg/String "data: 'table1'"
```

---

### 🔹 Scenario 2 — Full Confirmation Flow

```bash
ros2 topic pub --once /scenario std_msgs/msg/String "data: 'S2'"
ros2 topic pub --once /order std_msgs/msg/String "data: 'table1'"
ros2 topic pub --once /confirm std_msgs/msg/Bool "data: true"   # kitchen
ros2 topic pub --once /confirm std_msgs/msg/Bool "data: true"   # table
```

---

### 🔹 Scenario 3 — Kitchen Confirmation Only

```bash
ros2 topic pub --once /scenario std_msgs/msg/String "data: 'S3'"
ros2 topic pub --once /order std_msgs/msg/String "data: 'table1'"
ros2 topic pub --once /confirm std_msgs/msg/Bool "data: true"
```

---

### 🔹 Scenario 4 — Cancel Anytime

```bash
ros2 topic pub --once /scenario std_msgs/msg/String "data: 'S4'"
ros2 topic pub --once /order std_msgs/msg/String "data: 'table1'"
ros2 topic pub --once /cancel std_msgs/msg/Bool "data: true"
```

---

### 🔹 Scenario 5 — Multi-Table Delivery

```bash
ros2 topic pub --once /scenario std_msgs/msg/String "data: 'S5'"
ros2 topic pub --once /order std_msgs/msg/String "data: 'table1,table2,table3'"
ros2 topic pub --once /confirm std_msgs/msg/Bool "data: true"   # kitchen
ros2 topic pub --once /confirm std_msgs/msg/Bool "data: true"   # each table
```

---

### 🔹 Scenario 6 — Skip Table (Timeout)

```bash
ros2 topic pub --once /scenario std_msgs/msg/String "data: 'S6'"
ros2 topic pub --once /order std_msgs/msg/String "data: 'table1,table2,table3'"
ros2 topic pub --once /confirm std_msgs/msg/Bool "data: true"   # kitchen
# skip table1 (timeout), confirm table2, confirm table3
```

---

### 🔹 Scenario 7 — Cancel Specific Table

```bash
ros2 topic pub --once /scenario std_msgs/msg/String "data: 'S7'"
ros2 topic pub --once /order std_msgs/msg/String "data: 'table1,table2,table3'"
ros2 topic pub --once /confirm std_msgs/msg/Bool "data: true"            # kitchen
ros2 topic pub --once /cancel_table std_msgs/msg/String "data: 'table2'" # cancel table2
ros2 topic pub --once /confirm std_msgs/msg/Bool "data: true"            # table1
ros2 topic pub --once /confirm std_msgs/msg/Bool "data: true"            # table3
```

---

## 📌 Notes

* Replace `table1`, `table2`, etc., based on your setup
* Ensure Nav2 is fully running before executing scenarios
* Scenario 4 allows cancellation at any stage
* Scenario 6 demonstrates timeout handling
* Scenario 7 supports selective table cancellation

---

## 🧠 Features

* Autonomous navigation using Nav2
* Multi-goal task execution
* Real-time command handling via ROS topics
* Flexible scenario-based workflow


## 📸 Screenshots

### 🌍 Gazebo Simulation
![Gazebo](images/gazebo.png)
