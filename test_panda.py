import pybullet as p
import pybullet_data
import time

# Connect to PyBullet GUI
physicsClient = p.connect(p.GUI)

if physicsClient < 0:
    print("Failed to connect to PyBullet")
    exit()

print("PyBullet connected!")

# PyBullet built-in models
p.setAdditionalSearchPath(pybullet_data.getDataPath())

# Gravity
p.setGravity(0, 0, -9.81)

# Load ground
plane_id = p.loadURDF("plane.urdf")

# Load Franka Panda robot
robot_start_position = [0, 0, 0]
robot_start_orientation = p.getQuaternionFromEuler([0, 0, 0])

robot_id = p.loadURDF(
    "franka_panda/panda.urdf",
    robot_start_position,
    robot_start_orientation,
    useFixedBase=True
)

print("Franka Panda loaded!")
print("Robot ID:", robot_id)

# Print joint information
num_joints = p.getNumJoints(robot_id)

print("Number of joints:", num_joints)

for i in range(num_joints):
    joint_info = p.getJointInfo(robot_id, i)
    print(
        i,
        joint_info[1].decode("utf-8"),
        "type:",
        joint_info[2]
    )

# Keep simulation alive
try:
    while p.isConnected():
        p.stepSimulation()
        time.sleep(1 / 240)

except KeyboardInterrupt:
    print("Simulation stopped.")

finally:
    if p.isConnected():
        p.disconnect()

print("PyBullet simulation finished.")