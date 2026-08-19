import pybullet as p
import pybullet_data
import time
import math


# ============================================================
# 1. START PYBULLET
# ============================================================

physicsClient = p.connect(p.GUI)

if physicsClient < 0:
    raise RuntimeError("Could not connect to PyBullet")

p.setAdditionalSearchPath(pybullet_data.getDataPath())

p.setGravity(0, 0, -9.81)

p.resetDebugVisualizerCamera(
    cameraDistance=1.2,
    cameraYaw=45,
    cameraPitch=-30,
    cameraTargetPosition=[0.45, 0, 0.15]
)


# ============================================================
# 2. LOAD GROUND
# ============================================================

plane_id = p.loadURDF("plane.urdf")


# ============================================================
# 3. LOAD PANDA ROBOT
# ============================================================

robot_id = p.loadURDF(
    "franka_panda/panda.urdf",
    [0, 0, 0],
    useFixedBase=True
)

print("Franka Panda loaded!")


# ============================================================
# 4. ROBOT JOINT INFORMATION
# ============================================================

num_joints = p.getNumJoints(robot_id)

print("Number of joints:", num_joints)

# Panda arm joints
arm_joints = [0, 1, 2, 3, 4, 5, 6]

# Panda finger joints
finger_joints = [9, 10]

# Panda end-effector / hand link
hand_link = 11


# ============================================================
# 5. RESET ROBOT TO A SAFE STARTING POSITION
# ============================================================

start_angles = [
    0.0,
    -0.45,
    0.0,
    -2.2,
    0.0,
    1.8,
    0.8
]

for i, joint in enumerate(arm_joints):
    p.resetJointState(robot_id, joint, start_angles[i])


# Open gripper
p.resetJointState(robot_id, 9, 0.04)
p.resetJointState(robot_id, 10, 0.04)


# ============================================================
# 6. CREATE BLUE BOX
# ============================================================

box_position = [0.55, 0.0, 0.05]

box_half = [0.035, 0.035, 0.05]


box_collision = p.createCollisionShape(
    p.GEOM_BOX,
    halfExtents=box_half
)

box_visual = p.createVisualShape(
    p.GEOM_BOX,
    halfExtents=box_half,
    rgbaColor=[0.0, 0.1, 1.0, 1.0]
)

box_id = p.createMultiBody(
    baseMass=0.1,
    baseCollisionShapeIndex=box_collision,
    baseVisualShapeIndex=box_visual,
    basePosition=box_position
)

print("Blue box created")
print("Box position:", box_position)


# ============================================================
# 7. FUNCTION TO MOVE ARM USING IK
# ============================================================

def move_hand_to(target_position, steps=240):

    orientation = p.getQuaternionFromEuler(
        [math.pi, 0, 0]
    )

    joint_positions = p.calculateInverseKinematics(
        robot_id,
        hand_link,
        target_position,
        orientation,
        maxNumIterations=100,
        residualThreshold=1e-4
    )

    for _ in range(steps):

        for i, joint in enumerate(arm_joints):

            p.setJointMotorControl2(
                bodyIndex=robot_id,
                jointIndex=joint,
                controlMode=p.POSITION_CONTROL,
                targetPosition=joint_positions[i],
                force=500
            )

        p.stepSimulation()

        time.sleep(1 / 240)


# ============================================================
# 8. OPEN GRIPPER
# ============================================================

print("Opening gripper...")

for _ in range(120):

    for joint in finger_joints:

        p.setJointMotorControl2(
            robot_id,
            joint,
            p.POSITION_CONTROL,
            targetPosition=0.04,
            force=100
        )

    p.stepSimulation()
    time.sleep(1 / 240)


# ============================================================
# 9. MOVE ABOVE THE BOX
# ============================================================

print("Moving above the blue box...")

# Move precisely to the CENTER of the blue box
print("Moving precisely between the box fingers...")

move_hand_to(
    [0.55, 0.0, 0.075],
    500
)

time.sleep(1)


# ============================================================
# 10. MOVE DOWN TO GRASP POSITION
# ============================================================

print("Moving down to grasp position...")

move_hand_to(
    [0.55, 0.0, 0.115],
    300
)


# ============================================================
# 11. CLOSE GRIPPER
# ============================================================

print("Closing gripper around blue box...")

for _ in range(240):

    # Slowly close both fingers
    p.setJointMotorControl2(
        robot_id,
        9,
        p.POSITION_CONTROL,
        targetPosition=0.008,
        force=300
    )

    p.setJointMotorControl2(
        robot_id,
        10,
        p.POSITION_CONTROL,
        targetPosition=0.008,
        force=300
    )

    p.stepSimulation()
    time.sleep(1 / 240)


# ============================================================
# 12. CHECK CURRENT POSITIONS
# ============================================================

hand_state = p.getLinkState(
    robot_id,
    hand_link,
    computeForwardKinematics=True
)

hand_position = hand_state[4]

box_state = p.getBasePositionAndOrientation(box_id)

box_current_position = box_state[0]

print()
print("==========================================")
print("GRASP POSITION CHECK")
print("==========================================")

print("Hand position:", hand_position)
print("Box position:", box_current_position)


# ============================================================
# 13. CREATE PHYSICAL GRASP ATTACHMENT
# ============================================================

print()
print("Creating grasp attachment...")

# Get the transformation of the hand
hand_world_position = hand_position
hand_world_orientation = hand_state[5]

# Get box transformation
box_world_position, box_world_orientation = \
    p.getBasePositionAndOrientation(box_id)


# Convert box world position into hand-local coordinates
inv_hand_pos, inv_hand_orn = p.invertTransform(
    hand_world_position,
    hand_world_orientation
)

box_in_hand_pos, box_in_hand_orn = p.multiplyTransforms(
    inv_hand_pos,
    inv_hand_orn,
    box_world_position,
    box_world_orientation
)


# Create fixed constraint
grasp_constraint = p.createConstraint(
    parentBodyUniqueId=robot_id,
    parentLinkIndex=hand_link,

    childBodyUniqueId=box_id,
    childLinkIndex=-1,

    jointType=p.JOINT_FIXED,

    jointAxis=[0, 0, 0],

    parentFramePosition=[0, 0, 0],

    childFramePosition=box_in_hand_pos,

    parentFrameOrientation=[0, 0, 0, 1],

    childFrameOrientation=box_in_hand_orn
)


# Strengthen the constraint
p.changeConstraint(
    grasp_constraint,
    maxForce=500
)


print("Blue box attached to robot gripper.")


# ============================================================
# 14. LIFT THE BOX
# ============================================================

print()
print("==========================================")
print("LIFTING BLUE BOX")
print("==========================================")


# First lift straight upward
lift_position = [0.55, 0.0, 0.35]

move_hand_to(
    lift_position,
    500
)


# ============================================================
# 15. CHECK BOX POSITION
# ============================================================

final_box_position, final_box_orientation = \
    p.getBasePositionAndOrientation(box_id)

print()
print("==========================================")
print("GRASP TEST COMPLETE")
print("==========================================")

print("Initial box height : 0.05")
print("Final box position :", final_box_position)


# ============================================================
# 16. VERIFY LIFT
# ============================================================

if final_box_position[2] > 0.15:

    print()
    print("SUCCESS!")
    print("==========================================")
    print("BLUE BOX WAS SUCCESSFULLY LIFTED")
    print("==========================================")

else:

    print()
    print("WARNING")
    print("==========================================")
    print("BOX WAS NOT LIFTED")
    print("==========================================")


# ============================================================
# 17. KEEP SIMULATION RUNNING
# ============================================================

print()
print("SIMULATION RUNNING")
print("Close the PyBullet window to stop.")


while p.isConnected():

    p.stepSimulation()

    time.sleep(1 / 240)