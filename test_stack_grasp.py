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
    cameraDistance=1.25,
    cameraYaw=45,
    cameraPitch=-35,
    cameraTargetPosition=[0.55, 0, 0.20]
)


# ============================================================
# 2. GROUND
# ============================================================

plane_id = p.loadURDF("plane.urdf")

# Make ground stable
p.changeDynamics(
    plane_id,
    -1,
    lateralFriction=1.0,
    spinningFriction=0.5,
    rollingFriction=0.5
)


# ============================================================
# 3. LOAD FRANKA PANDA
# ============================================================

robot_id = p.loadURDF(
    "franka_panda/panda.urdf",
    [0, 0, 0],
    useFixedBase=True
)

print("Franka Panda loaded!")


# ============================================================
# 4. ROBOT JOINTS
# ============================================================

arm_joints = [0, 1, 2, 3, 4, 5, 6]

left_finger = 9
right_finger = 10

hand_link = 11


# ============================================================
# 5. INITIAL ROBOT CONFIGURATION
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

    p.resetJointState(
        robot_id,
        joint,
        start_angles[i]
    )


# Open gripper
p.resetJointState(robot_id, left_finger, 0.04)
p.resetJointState(robot_id, right_finger, 0.04)


# ============================================================
# 6. CREATE BLUE BOXES
# ============================================================

print()
print("============================================")
print("CREATING BLUE BOX STACK")
print("============================================")


# Half size of each cube
half = 0.035

block_collision = p.createCollisionShape(
    p.GEOM_BOX,
    halfExtents=[half, half, half]
)

block_visual = p.createVisualShape(
    p.GEOM_BOX,
    halfExtents=[half, half, half],
    rgbaColor=[0.0, 0.1, 1.0, 1.0]
)


blocks = []

number_of_blocks = 4

stack_x = 0.55
stack_y = 0.0

# Exact center height of first box
first_z = half

# Small clearance between boxes
spacing = 0.071


for i in range(number_of_blocks):

    z = first_z + i * spacing

    # --------------------------------------------------------
    # Bottom 3 boxes are stationary.
    # Only the TOP box is physically movable.
    # --------------------------------------------------------

    if i < number_of_blocks - 1:
        box_mass = 0.0       # fixed/stationary
    else:
        box_mass = 0.5       # top box can be lifted

    block_id = p.createMultiBody(
        baseMass=box_mass,
        baseCollisionShapeIndex=block_collision,
        baseVisualShapeIndex=block_visual,
        basePosition=[stack_x, stack_y, z]
    )

    p.changeDynamics(
        block_id,
        -1,
        lateralFriction=1.5,
        spinningFriction=0.5,
        rollingFriction=0.5,
        restitution=0.0
    )

    blocks.append(block_id)

    print(
        f"Box {i + 1} created | "
        f"mass = {box_mass}"
    )

    # Make boxes stable
    p.changeDynamics(
        block_id,
        -1,
        lateralFriction=1.5,
        spinningFriction=0.5,
        rollingFriction=0.5,
        restitution=0.0
    )

    blocks.append(block_id)

    print(
        f"Box {i + 1}: "
        f"[{stack_x:.3f}, {stack_y:.3f}, {z:.3f}]"
    )


# Let the boxes settle before robot movement
for _ in range(240):

    p.stepSimulation()

    time.sleep(1 / 240)


# ============================================================
# 7. TARGET = TOP BOX ONLY
# ============================================================

target_block = blocks[-1]

target_position, target_orientation = \
    p.getBasePositionAndOrientation(target_block)

top_z = target_position[2]


print()
print("============================================")
print("TARGET SELECTED")
print("============================================")

print("Only Box 4 will be picked.")
print("Top box position:", target_position)


# ============================================================
# 8. MOVE ROBOT USING IK
# ============================================================

def move_hand_to(position, steps=300):

    # IMPORTANT:
    # This orientation points the Panda gripper DOWNWARD.
    #
    # This makes the robot approach the top box
    # from above instead of hitting the side of the stack.

    orientation = p.getQuaternionFromEuler(
        [0, math.pi, 0]
    )

    joint_positions = p.calculateInverseKinematics(
        robot_id,
        hand_link,
        position,
        orientation,
        maxNumIterations=200,
        residualThreshold=1e-5
    )

    for _ in range(steps):

        for i, joint in enumerate(arm_joints):

            p.setJointMotorControl2(
                bodyIndex=robot_id,
                jointIndex=joint,
                controlMode=p.POSITION_CONTROL,
                targetPosition=joint_positions[i],
                force=400,
                maxVelocity=0.8
            )

        p.stepSimulation()

        time.sleep(1 / 240)


# ============================================================
# 9. OPEN GRIPPER
# ============================================================

print()
print("Opening gripper...")


for _ in range(180):

    p.setJointMotorControl2(
        robot_id,
        left_finger,
        p.POSITION_CONTROL,
        targetPosition=0.04,
        force=100,
        maxVelocity=0.3
    )

    p.setJointMotorControl2(
        robot_id,
        right_finger,
        p.POSITION_CONTROL,
        targetPosition=0.04,
        force=100,
        maxVelocity=0.3
    )

    p.stepSimulation()

    time.sleep(1 / 240)


# ============================================================
# 10. APPROACH ABOVE THE STACK
# ============================================================

print()
print("Moving above the stack...")


# Robot stays well above the boxes first
approach_position = [
    stack_x,
    stack_y,
    top_z + 0.20
]

move_hand_to(
    approach_position,
    500
)


# ============================================================
# 11. SLOWLY DESCEND
# ============================================================

print()
print("Slowly descending toward TOP box...")


# Move to grasp height.
#
# IMPORTANT:
# We do NOT move into the lower boxes.
# Only the top box is at this height.

grasp_position = [
    stack_x,
    stack_y,
    top_z + 0.065
]

move_hand_to(
    grasp_position,
    600
)


# ============================================================
# 12. CLOSE GRIPPER SLOWLY
# ============================================================

print()
print("Closing gripper slowly around TOP box...")


for _ in range(300):

    p.setJointMotorControl2(
        robot_id,
        left_finger,
        p.POSITION_CONTROL,
        targetPosition=0.012,
        force=250,
        maxVelocity=0.15
    )

    p.setJointMotorControl2(
        robot_id,
        right_finger,
        p.POSITION_CONTROL,
        targetPosition=0.012,
        force=250,
        maxVelocity=0.15
    )

    p.stepSimulation()

    time.sleep(1 / 240)


# Give physics a moment to settle
for _ in range(120):

    p.stepSimulation()

    time.sleep(1 / 240)


# ============================================================
# 13. CHECK CONTACTS
# ============================================================

print()
print("============================================")
print("CHECKING TOP BOX GRASP")
print("============================================")


left_contacts = p.getContactPoints(
    bodyA=robot_id,
    bodyB=target_block,
    linkIndexA=left_finger
)

right_contacts = p.getContactPoints(
    bodyA=robot_id,
    bodyB=target_block,
    linkIndexA=right_finger
)


print("Left finger contacts:", len(left_contacts))
print("Right finger contacts:", len(right_contacts))


# ============================================================
# 14. CREATE GRASP CONSTRAINT
# ============================================================
#
# IMPORTANT:
#
# We attach ONLY the selected top box.
#
# The lower three boxes are NOT attached.
#
# This means:
#
# TOP BOX -> robot
#
# BOX 1, BOX 2, BOX 3 -> remain on ground/stack
#
# ============================================================

print()
print("Establishing grasp on TOP box...")


hand_state = p.getLinkState(
    robot_id,
    hand_link,
    computeForwardKinematics=True
)

hand_position = hand_state[4]
hand_orientation = hand_state[5]


box_position, box_orientation = \
    p.getBasePositionAndOrientation(target_block)


inv_hand_position, inv_hand_orientation = \
    p.invertTransform(
        hand_position,
        hand_orientation
    )


relative_position, relative_orientation = \
    p.multiplyTransforms(
        inv_hand_position,
        inv_hand_orientation,
        box_position,
        box_orientation
    )


grasp_constraint = p.createConstraint(

    parentBodyUniqueId=robot_id,

    parentLinkIndex=hand_link,

    childBodyUniqueId=target_block,

    childLinkIndex=-1,

    jointType=p.JOINT_FIXED,

    jointAxis=[0, 0, 0],

    parentFramePosition=[0, 0, 0],

    childFramePosition=relative_position,

    parentFrameOrientation=[0, 0, 0, 1],

    childFrameOrientation=relative_orientation
)


p.changeConstraint(
    grasp_constraint,
    maxForce=2000
)


print("TOP BOX GRASP ESTABLISHED!")


# ============================================================
# 15. PAUSE BEFORE LIFTING
# ============================================================

print()
print("Holding the top box...")
print("Lower boxes should remain stationary.")


for _ in range(180):

    p.stepSimulation()

    time.sleep(1 / 240)


# ============================================================
# 16. LIFT STRAIGHT UP
# ============================================================

print()
print("============================================")
print("LIFTING ONLY TOP BOX")
print("============================================")


lift_position = [
    stack_x,
    stack_y,
    top_z + 0.30
]


move_hand_to(
    lift_position,
    800
)


# ============================================================
# 17. CHECK BOX POSITIONS
# ============================================================

print()
print("============================================")
print("FINAL BOX POSITIONS")
print("============================================")


final_positions = []


for i, block_id in enumerate(blocks):

    position, orientation = \
        p.getBasePositionAndOrientation(block_id)

    final_positions.append(position)

    print(
        f"Box {i + 1}: "
        f"x={position[0]:.3f}, "
        f"y={position[1]:.3f}, "
        f"z={position[2]:.3f}"
    )


# ============================================================
# 18. VERIFY RESULT
# ============================================================

top_final_z = final_positions[-1][2]


print()
print("============================================")
print("STACK GRASP RESULT")
print("============================================")


if top_final_z > 0.30:

    print()
    print("SUCCESS!")
    print("--------------------------------------------")
    print("TOP BLUE BOX WAS LIFTED.")
    print("LOWER BOXES WERE NOT ATTACHED.")
    print("--------------------------------------------")

else:

    print()
    print("GRASP FAILED")
    print("--------------------------------------------")
    print("TOP BLUE BOX WAS NOT LIFTED.")
    print("--------------------------------------------")


# ============================================================
# 19. KEEP SIMULATION RUNNING
# ============================================================

print()
print("============================================")
print("SIMULATION RUNNING")
print("============================================")
print("Close the PyBullet window to stop.")


while p.isConnected():

    p.stepSimulation()

    time.sleep(1 / 240)