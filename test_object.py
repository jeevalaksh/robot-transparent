import pybullet as p
import pybullet_data
import time


# --------------------------------------------------
# 1. Start PyBullet
# --------------------------------------------------

physicsClient = p.connect(p.GUI)

print("PyBullet connected!")


# --------------------------------------------------
# 2. Add PyBullet data path
# --------------------------------------------------

p.setAdditionalSearchPath(pybullet_data.getDataPath())


# --------------------------------------------------
# 3. Gravity
# --------------------------------------------------

p.setGravity(0, 0, -9.81)


# --------------------------------------------------
# 4. Ground
# --------------------------------------------------

plane_id = p.loadURDF("plane.urdf")

print("Ground loaded!")


# --------------------------------------------------
# 5. Load Franka Panda
# --------------------------------------------------

robot_id = p.loadURDF(
    "franka_panda/panda.urdf",
    [0, 0, 0],
    useFixedBase=True
)

print("Franka Panda loaded!")
print("Robot ID:", robot_id)


# --------------------------------------------------
# 6. Create object
# --------------------------------------------------

object_position = [0.55, 0, 0.08]

object_collision = p.createCollisionShape(
    p.GEOM_BOX,
    halfExtents=[0.04, 0.04, 0.08]
)

object_visual = p.createVisualShape(
    p.GEOM_BOX,
    halfExtents=[0.04, 0.04, 0.08],
    rgbaColor=[0.2, 0.6, 1.0, 1.0]
)

object_id = p.createMultiBody(
    baseMass=0.1,
    baseCollisionShapeIndex=object_collision,
    baseVisualShapeIndex=object_visual,
    basePosition=object_position
)

print("Object loaded!")
print("Object ID:", object_id)


# --------------------------------------------------
# 7. Panda joint information
# --------------------------------------------------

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


# --------------------------------------------------
# 8. Move Panda toward object
# --------------------------------------------------

print("Moving Panda toward object...")


# Target position for Panda hand
target_position = [0.55, 0, 0.25]


# Calculate inverse kinematics
joint_positions = p.calculateInverseKinematics(
    robot_id,
    11,
    target_position
)


# --------------------------------------------------
# 9. Apply joint positions
# --------------------------------------------------

for i in range(7):

    p.setJointMotorControl2(
        bodyIndex=robot_id,
        jointIndex=i,
        controlMode=p.POSITION_CONTROL,
        targetPosition=joint_positions[i],
        force=500
    )


# --------------------------------------------------
# 10. Run simulation
# --------------------------------------------------

# --------------------------------------------------
# 10. Open the gripper
# --------------------------------------------------

print("Opening gripper...")

for step in range(300):

    # Panda finger joints
    p.setJointMotorControl2(
        robot_id,
        9,
        p.POSITION_CONTROL,
        targetPosition=0.04,
        force=100
    )

    p.setJointMotorControl2(
        robot_id,
        10,
        p.POSITION_CONTROL,
        targetPosition=0.04,
        force=100
    )

    p.stepSimulation()
    time.sleep(1 / 240)

print("Gripper opened!")


# --------------------------------------------------
# 11. Move Panda above the object
# --------------------------------------------------

print("Moving Panda above object...")

target_position = [0.55, 0, 0.18]

target_orientation = p.getQuaternionFromEuler(
    [0, -3.14159, 0]
)

joint_positions = p.calculateInverseKinematics(
    robot_id,
    11,
    target_position,
    targetOrientation=target_orientation
)


# Move the first 7 Panda joints
for i in range(7):

    p.setJointMotorControl2(
        bodyIndex=robot_id,
        jointIndex=i,
        controlMode=p.POSITION_CONTROL,
        targetPosition=joint_positions[i],
        force=500
    )


# --------------------------------------------------
# 12. Wait for robot to reach object
# --------------------------------------------------

for step in range(1200):

    p.stepSimulation()
    time.sleep(1 / 240)

print("Panda reached object!")


# --------------------------------------------------
# 13. Close the gripper
# --------------------------------------------------

print("Closing gripper...")

for step in range(600):

    p.setJointMotorControl2(
        robot_id,
        9,
        p.POSITION_CONTROL,
        targetPosition=0.015,
        force=100
    )

    p.setJointMotorControl2(
        robot_id,
        10,
        p.POSITION_CONTROL,
        targetPosition=0.015,
        force=100
    )

    p.stepSimulation()
    time.sleep(1 / 240)

print("Gripper closed!")


# --------------------------------------------------
# 14. Continue simulation
# --------------------------------------------------

print("Grasp attempt completed!")
print("Close the PyBullet window when finished.")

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