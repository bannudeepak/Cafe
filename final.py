#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import String, Bool
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from action_msgs.msg import GoalStatus
import threading
import time

CONFIRMATION_TIMEOUT = 15.0


class Mode:
    S1 = "S1_NO_CONFIRM"
    S2 = "S2_TIMEOUT_BOTH"
    S3 = "S3_TIMEOUT_LOGIC"
    S4 = "S4_CANCEL"
    S5 = "S5_MULTI"
    S6 = "S6_MULTI_TIMEOUT_SKIP"
    S7 = "S7_MULTI_CANCEL_SKIP"

class RobotState:
    IDLE           = "IDLE"
    TO_KITCHEN     = "TO_KITCHEN"
    AT_KITCHEN     = "AT_KITCHEN"
    TO_TABLE       = "TO_TABLE"
    AT_TABLE       = "AT_TABLE"
    RETURNING_HOME = "RETURNING_HOME"

class ButlerRobotAll(Node):
    def __init__(self):
        super().__init__('butler_robot_all')

        self.cb_group = ReentrantCallbackGroup()


        self._nav_client = ActionClient(
            self,
            NavigateToPose,
            'navigate_to_pose',
            callback_group=self.cb_group
        )


        self._initial_pose_pub = self.create_publisher(
            PoseWithCovarianceStamped,
            '/initialpose',
            10
        )


        self.home_pose    = self.create_pose(0.0,  0.0)
        self.kitchen_pose = self.create_pose(4.02, 1.55)
        self.tables = {
            "table1": self.create_pose(4.83, -4.24),
            "table2": self.create_pose(2.97, -7.26),
            "table3": self.create_pose(0.5,  -5.38),
        }


        self.current_state   = RobotState.IDLE
        self.current_mode    = None
        self.is_busy         = False
        self.current_table   = None
        self.food_collected  = False
        self.cancel_flag     = False
        self.canceled_tables = set()


        self._current_goal_handle = None
        self._goal_handle_lock    = threading.Lock()

        
        self._confirm_event = threading.Event()
        self._cancel_event  = threading.Event()


        self.create_subscription(
            String, '/scenario',
            self._scenario_callback,
            10, callback_group=self.cb_group
        )
        self.create_subscription(
            String, '/order',
            self.order_callback,
            10, callback_group=self.cb_group
        )
        self.create_subscription(
            Bool, '/confirm',
            self._confirm_callback,
            10, callback_group=self.cb_group
        )
        self.create_subscription(
            Bool, '/cancel',
            self._cancel_callback,
            10, callback_group=self.cb_group
        )
        self.create_subscription(
            String, '/cancel_table',
            self._cancel_table_callback,
            10, callback_group=self.cb_group
        )


        self.get_logger().info("Waiting for Nav2 to start...")
        time.sleep(2.0)
        self.set_initial_pose(0.0, 0.0)
        self._print_ready()



    def _scenario_callback(self, msg):
        mode = msg.data.strip().upper()
        valid = [Mode.S1, Mode.S2, Mode.S3, Mode.S4,
                 Mode.S5, Mode.S6, Mode.S7]
        # Accept short form S1..S7
        mode_map = {
            "S1": Mode.S1, "S2": Mode.S2, "S3": Mode.S3,
            "S4": Mode.S4, "S5": Mode.S5, "S6": Mode.S6,
            "S7": Mode.S7,
        }
        if mode in mode_map:
            self.current_mode = mode_map[mode]
            self.get_logger().info(
                f"[MODE] Scenario set → {self.current_mode}"
            )
        else:
            self.get_logger().error(
                f"[MODE] Unknown scenario '{mode}'. "
                f"Valid: S1 S2 S3 S4 S5 S6 S7"
            )

    def _confirm_callback(self, msg):
        if msg.data:
            self.get_logger().info("✓ Confirmation received!")
            self._confirm_event.set()

    def _cancel_callback(self, msg):
        """Full task cancel — used in S4."""
        if msg.data and self.is_busy:
            self.get_logger().warn(
                f"[CANCEL] Task cancel received! "
                f"State: {self.current_state}"
            )
            self.cancel_flag = True
            self._cancel_event.set()
            with self._goal_handle_lock:
                if self._current_goal_handle is not None:
                    self._current_goal_handle.cancel_goal_async()

    def _cancel_table_callback(self, msg):
        """Cancel a specific table — used in S7."""
        table = msg.data.strip().lower()
        if table not in self.tables:
            self.get_logger().error(
                f"[CANCEL_TABLE] Unknown table '{table}'"
            )
            return
        if not self.is_busy:
            self.get_logger().warn(
                "[CANCEL_TABLE] No active delivery. Ignoring."
            )
            return

        self.canceled_tables.add(table)
        self.get_logger().warn(
            f"[CANCEL_TABLE] ⚠ '{table.upper()}' canceled! "
            f"Canceled set: {[t.upper() for t in self.canceled_tables]}"
        )


        if self.current_table == table and \
                self.current_state == RobotState.TO_TABLE:
            self.get_logger().warn(
                f"[CANCEL_TABLE] En-route to {table.upper()} "
                "→ Canceling Nav2 goal!"
            )
            with self._goal_handle_lock:
                if self._current_goal_handle is not None:
                    self._current_goal_handle.cancel_goal_async()


        elif self.current_table == table and \
                self.current_state == RobotState.AT_TABLE:
            self._confirm_event.set()


    def order_callback(self, msg):
        if self.is_busy:
            self.get_logger().warn("Robot busy! Ignoring order.")
            return

        if self.current_mode is None:
            self.get_logger().error(
                "[ORDER] No scenario selected! "
                "Publish to /scenario first. (S1..S7)"
            )
            return

        raw    = msg.data.strip()
        tables = [t.strip().lower() for t in raw.split(',')]

        invalid = [t for t in tables if t not in self.tables]
        if invalid:
            self.get_logger().error(
                f"Unknown tables: {invalid}. "
                "Valid: table1, table2, table3"
            )
            return


        seen   = set()
        tables = [t for t in tables if not (t in seen or seen.add(t))]

        self.get_logger().info(
            f"[ORDER] Tables={[t.upper() for t in tables]} "
            f"Mode={self.current_mode}"
        )


        self.is_busy         = True
        self.cancel_flag     = False
        self.food_collected  = False
        self.canceled_tables.clear()
        self._cancel_event.clear()
        self._confirm_event.clear()

        threading.Thread(
            target=self._run_scenario,
            args=(tables,),
            daemon=True
        ).start()


    def _run_scenario(self, tables):
        mode = self.current_mode

        self.get_logger().info("=" * 55)
        self.get_logger().info(f"  STARTING {mode}")
        self.get_logger().info(
            f"  Tables : {[t.upper() for t in tables]}"
        )
        self.get_logger().info("=" * 55)

        if   mode == Mode.S1: self._scenario_1(tables)
        elif mode == Mode.S2: self._scenario_2(tables)
        elif mode == Mode.S3: self._scenario_3(tables)
        elif mode == Mode.S4: self._scenario_4(tables)
        elif mode == Mode.S5: self._scenario_5(tables)
        elif mode == Mode.S6: self._scenario_6(tables)
        elif mode == Mode.S7: self._scenario_7(tables)

        self.is_busy       = False
        self.current_table = None
        self.get_logger().info(f"[DONE] {mode} complete. Ready for next order.")


    def _scenario_1(self, tables):
        table = tables[0]

        # Go to kitchen
        self.current_state = RobotState.TO_KITCHEN
        if not self.navigate_to("kitchen", self.kitchen_pose):
            self._go_home(); return

        self.get_logger().info("[S1] ✓ At KITCHEN. Food collected.")

        # Go to table
        self.current_state = RobotState.TO_TABLE
        self.current_table = table
        if not self.navigate_to(table, self.tables[table]):
            self._go_home(); return

        self.get_logger().info(f"[S1] ✓ Food delivered to {table.upper()}!")

        # Return home
        self._go_home()


    def _scenario_2(self, tables):
        table = tables[0]

        # Go to kitchen
        self.current_state = RobotState.TO_KITCHEN
        if not self.navigate_to("kitchen", self.kitchen_pose):
            self._go_home(); return

        # Wait kitchen confirm
        self.current_state = RobotState.AT_KITCHEN
        if self.wait_for_confirmation("kitchen") == 'timeout':
            self.get_logger().warn("[S2] Kitchen timeout → HOME")
            self._go_home(); return

        # Go to table
        self.current_state = RobotState.TO_TABLE
        self.current_table = table
        if not self.navigate_to(table, self.tables[table]):
            self._go_home(); return

        # Wait table confirm
        self.current_state = RobotState.AT_TABLE
        if self.wait_for_confirmation(table) == 'timeout':
            self.get_logger().warn("[S2] Table timeout → HOME")
            self._go_home(); return

        self.get_logger().info(f"[S2] ✓ Delivered to {table.upper()}!")
        self._go_home()


    def _scenario_3(self, tables):
        table = tables[0]

        # Go to kitchen
        self.current_state = RobotState.TO_KITCHEN
        if not self.navigate_to("kitchen", self.kitchen_pose):
            self._go_home(); return

        # Wait kitchen confirm — 3a
        self.current_state = RobotState.AT_KITCHEN
        if self.wait_for_confirmation("kitchen") == 'timeout':
            self.get_logger().warn("[S3a] Kitchen timeout → HOME directly")
            self._go_home(via_kitchen=False); return

        self.food_collected = True
        self.get_logger().info("[S3] ✓ Food collected!")

        # Go to table
        self.current_state = RobotState.TO_TABLE
        self.current_table = table
        if not self.navigate_to(table, self.tables[table]):
            self._go_home(via_kitchen=True); return

        # Wait table confirm — 3b
        self.current_state = RobotState.AT_TABLE
        if self.wait_for_confirmation(table) == 'timeout':
            self.get_logger().warn(
                "[S3b] Table timeout + food on board → KITCHEN → HOME"
            )
            self._go_home(via_kitchen=True); return

        self.get_logger().info(f"[S3] ✓ Delivered to {table.upper()}!")
        self._go_home()


    def _scenario_4(self, tables):
        table = tables[0]

        # Go to kitchen
        self.current_state = RobotState.TO_KITCHEN
        self.navigate_to("kitchen", self.kitchen_pose)

        # Canceled going to kitchen → HOME directly
        if self.cancel_flag:
            self.get_logger().warn("[S4] Canceled to KITCHEN → HOME")
            self._go_home(via_kitchen=False); return

        # Wait kitchen confirm
        self.current_state = RobotState.AT_KITCHEN
        result = self.wait_for_confirmation_with_cancel("kitchen")
        if result in ('timeout', 'canceled'):
            self._go_home(via_kitchen=False); return

        self.food_collected = True
        self.get_logger().info("[S4] ✓ Food collected!")

        # Go to table
        self.current_state = RobotState.TO_TABLE
        self.current_table = table
        self.navigate_to(table, self.tables[table])

        # Canceled going to table → KITCHEN → HOME
        if self.cancel_flag:
            self.get_logger().warn("[S4] Canceled to TABLE → KITCHEN → HOME")
            self._go_home(via_kitchen=True); return

        # Wait table confirm
        self.current_state = RobotState.AT_TABLE
        result = self.wait_for_confirmation_with_cancel(table)
        if result in ('timeout', 'canceled'):
            self._go_home(via_kitchen=True); return

        self.get_logger().info(f"[S4] ✓ Delivered to {table.upper()}!")
        self._go_home()



    def _scenario_5(self, tables):

        # Go to kitchen
        self.current_state = RobotState.TO_KITCHEN
        if not self.navigate_to("kitchen", self.kitchen_pose):
            self._go_home(); return

        # Wait kitchen confirm
        self.current_state = RobotState.AT_KITCHEN
        if self.wait_for_confirmation("kitchen") == 'timeout':
            self._go_home(); return

        self.get_logger().info(
            f"[S5] ✓ Food collected for "
            f"{[t.upper() for t in tables]}!"
        )

        delivered = []
        skipped   = []

        for index, table in enumerate(tables):
            self.current_table = table

            self.get_logger().info(
                f"[S5] Delivery {index+1}/{len(tables)} → {table.upper()}"
            )

            self.current_state = RobotState.TO_TABLE
            if not self.navigate_to(table, self.tables[table]):
                skipped.append(table); continue

            self.current_state = RobotState.AT_TABLE
            result = self.wait_for_confirmation(table)

            if result == 'confirmed':
                delivered.append(table)
            else:
                skipped.append(table)

        self.get_logger().info(
            f"[S5] Delivered={[t.upper() for t in delivered]} "
            f"Skipped={[t.upper() for t in skipped]}"
        )

        # S5: go straight HOME after all tables
        self._go_home(via_kitchen=False)



    def _scenario_6(self, tables):

        # Go to kitchen
        self.current_state = RobotState.TO_KITCHEN
        if not self.navigate_to("kitchen", self.kitchen_pose):
            self._go_home(); return

        # Wait kitchen confirm
        self.current_state = RobotState.AT_KITCHEN
        if self.wait_for_confirmation("kitchen") == 'timeout':
            self._go_home(); return

        self.get_logger().info(
            f"[S6] ✓ Food collected for "
            f"{[t.upper() for t in tables]}!"
        )

        delivered = []
        skipped   = []

        for index, table in enumerate(tables):
            self.current_table = table

            self.get_logger().info(
                f"[S6] Delivery {index+1}/{len(tables)} → {table.upper()}"
            )

            self.current_state = RobotState.TO_TABLE
            if not self.navigate_to(table, self.tables[table]):
                skipped.append(table); continue

            self.current_state = RobotState.AT_TABLE
            result = self.wait_for_confirmation(table)

            if result == 'confirmed':
                delivered.append(table)
                self.get_logger().info(
                    f"[S6] ✓ Delivered to {table.upper()}!"
                )
            else:
                # Timeout → skip this table, continue to next
                self.get_logger().warn(
                    f"[S6] Timeout at {table.upper()} → Skipping"
                )
                skipped.append(table)

        self.get_logger().info(
            f"[S6] Delivered={[t.upper() for t in delivered]} "
            f"Skipped={[t.upper() for t in skipped]}"
        )

        # S6 rule: ALWAYS go KITCHEN → HOME after last table
        self._go_home(via_kitchen=True)



    def _scenario_7(self, tables):

        # Go to kitchen
        self.current_state = RobotState.TO_KITCHEN
        if not self.navigate_to("kitchen", self.kitchen_pose):
            self._go_home(); return

        # Wait kitchen confirm
        self.current_state = RobotState.AT_KITCHEN
        if self.wait_for_confirmation("kitchen") == 'timeout':
            self._go_home(); return

        self.get_logger().info(
            f"[S7] ✓ Food collected for "
            f"{[t.upper() for t in tables]}!"
        )

        delivered = []
        skipped   = []
        canceled  = []

        for index, table in enumerate(tables):
            self.current_table = table

            self.get_logger().info(
                f"[S7] Delivery {index+1}/{len(tables)} → {table.upper()}"
            )

            # Pre-canceled before even navigating
            if table in self.canceled_tables:
                self.get_logger().warn(
                    f"[S7] {table.upper()} pre-canceled → Skip"
                )
                canceled.append(table); continue

            self.current_state = RobotState.TO_TABLE
            self.navigate_to(table, self.tables[table])

            # Canceled while navigating
            if table in self.canceled_tables:
                self.get_logger().warn(
                    f"[S7] {table.upper()} canceled en-route → Skip"
                )
                canceled.append(table); continue

            self.current_state = RobotState.AT_TABLE
            result = self.wait_for_confirmation(table)

            if result == 'confirmed':
                delivered.append(table)
                self.get_logger().info(
                    f"[S7] ✓ Delivered to {table.upper()}!"
                )
            elif result == 'canceled':
                self.get_logger().warn(
                    f"[S7] {table.upper()} canceled at table → Skip"
                )
                canceled.append(table)
            else:
                self.get_logger().warn(
                    f"[S7] Timeout at {table.upper()} → Skip"
                )
                skipped.append(table)

        self.get_logger().info(
            f"[S7] Delivered={[t.upper() for t in delivered]} "
            f"Canceled={[t.upper() for t in canceled]} "
            f"Skipped={[t.upper() for t in skipped]}"
        )

        # S7 rule: ALWAYS go KITCHEN → HOME after last table
        self._go_home(via_kitchen=True)

    # ══════════════════════════════════════════════════════════════
    #  SHARED HELPERS
    # ══════════════════════════════════════════════════════════════

    def wait_for_confirmation(self, location_name):
        """
        Generic wait. Returns 'confirmed', 'timeout', or 'canceled'.
        Canceled only triggers if table is in canceled_tables set.
        """
        self._confirm_event.clear()

        self.get_logger().info(
            f"  Waiting at {location_name.upper()}... "
            f"({CONFIRMATION_TIMEOUT}s)"
        )

        deadline = time.time() + CONFIRMATION_TIMEOUT

        while time.time() < deadline:
            # Check table-specific cancel (S7)
            if location_name in self.canceled_tables:
                return 'canceled'

            if self._confirm_event.is_set():
                if location_name in self.canceled_tables:
                    return 'canceled'
                return 'confirmed'

            time.sleep(0.2)

        return 'timeout'

    def wait_for_confirmation_with_cancel(self, location_name):
        """
        Like wait_for_confirmation but also watches cancel_flag (S4).
        Returns 'confirmed', 'timeout', or 'canceled'.
        """
        self._confirm_event.clear()
        self._cancel_event.clear()

        self.get_logger().info(
            f"  Waiting at {location_name.upper()}... "
            f"({CONFIRMATION_TIMEOUT}s)"
        )

        deadline = time.time() + CONFIRMATION_TIMEOUT

        while time.time() < deadline:
            if self.cancel_flag:
                return 'canceled'
            if self._confirm_event.is_set():
                return 'confirmed'
            time.sleep(0.2)

        return 'timeout'

    def _go_home(self, via_kitchen=False):
        if via_kitchen:
            self.get_logger().info("[RETURN] → KITCHEN → HOME")
            self.current_state = RobotState.TO_KITCHEN
            self.navigate_to("kitchen", self.kitchen_pose)

        self.current_state = RobotState.RETURNING_HOME
        self.get_logger().info("[RETURN] → HOME")
        self.navigate_to("home", self.home_pose)
        self.get_logger().info("[RETURN] ✓ At HOME!")

    def set_initial_pose(self, x, y):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.position.z = 0.0
        msg.pose.pose.orientation.w = 1.0
        msg.pose.covariance = [
            0.25, 0.0,  0.0, 0.0, 0.0, 0.0,
            0.0,  0.25, 0.0, 0.0, 0.0, 0.0,
            0.0,  0.0,  0.0, 0.0, 0.0, 0.0,
            0.0,  0.0,  0.0, 0.0, 0.0, 0.0,
            0.0,  0.0,  0.0, 0.0, 0.0, 0.0,
            0.0,  0.0,  0.0, 0.0, 0.0, 0.06853,
        ]
        for i in range(5):
            self._initial_pose_pub.publish(msg)
            time.sleep(0.5)
        self.get_logger().info("✓ Initial pose set!")

    def create_pose(self, x, y):
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = 0.0
        pose.pose.orientation.w = 1.0
        return pose

    def navigate_to(self, name, pose):
        goal_pose = PoseStamped()
        goal_pose.header.frame_id = 'map'
        goal_pose.header.stamp    = self.get_clock().now().to_msg()
        goal_pose.pose.position.x = pose.pose.position.x
        goal_pose.pose.position.y = pose.pose.position.y
        goal_pose.pose.position.z = 0.0
        goal_pose.pose.orientation.w = 1.0

        goal_msg      = NavigateToPose.Goal()
        goal_msg.pose = goal_pose

        nav_event  = threading.Event()
        nav_result = [False]

        def goal_response_cb(future):
            goal_handle = future.result()
            if not goal_handle.accepted:
                self.get_logger().error(f"Goal '{name}' REJECTED!")
                nav_result[0] = False
                nav_event.set()
                return
            with self._goal_handle_lock:
                self._current_goal_handle = goal_handle
            self.get_logger().info(f"Moving to '{name}'...")
            result_future = goal_handle.get_result_async()
            result_future.add_done_callback(result_cb)

        def result_cb(future):
            status = future.result().status
            with self._goal_handle_lock:
                self._current_goal_handle = None
            nav_result[0] = (status == GoalStatus.STATUS_SUCCEEDED)
            if nav_result[0]:
                self.get_logger().info(f"✓ Reached '{name}'!")
            else:
                self.get_logger().warn(
                    f"Navigation '{name}' ended. Status={status}"
                )
            nav_event.set()

        self._nav_client.wait_for_server()
        send_future = self._nav_client.send_goal_async(goal_msg)
        send_future.add_done_callback(goal_response_cb)
        nav_event.wait()
        return nav_result[0]

    def _print_ready(self):
        self.get_logger().info("=" * 55)
        self.get_logger().info("  Butler Robot - ALL SCENARIOS - Ready!")
        self.get_logger().info("=" * 55)
        self.get_logger().info("  STEP 1: Set scenario")
        self.get_logger().info(
            "  ros2 topic pub --once /scenario "
            "std_msgs/msg/String \"data: 'S1'\""
        )
        self.get_logger().info("  STEP 2: Send order")
        self.get_logger().info(
            "  ros2 topic pub --once /order "
            "std_msgs/msg/String \"data: 'table1'\""
        )
        self.get_logger().info("  STEP 3: Confirm (if needed)")
        self.get_logger().info(
            "  ros2 topic pub --once /confirm "
            "std_msgs/msg/Bool \"data: true\""
        )
        self.get_logger().info("  Cancel task  → /cancel       Bool")
        self.get_logger().info("  Cancel table → /cancel_table String")
        self.get_logger().info("=" * 55)
        self.get_logger().info("  Scenarios: S1 S2 S3 S4 S5 S6 S7")
        self.get_logger().info("=" * 55)


# ── Main ───────────────────────────────────────────────────────────
def main(args=None):
    rclpy.init(args=args)
    node = ButlerRobotAll()

    executor = MultiThreadedExecutor()
    executor.add_node(node)

    try:
        executor.spin()
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
