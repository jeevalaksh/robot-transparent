import pybullet as p
import pybullet_data
import time
import math


# ============================================================
# 1. START PYBULLET
# ============================================================

physicsClient = p.connect(p.GUI)

if physicsClient < 0:
    raise RuntimeError("PyBullet connection failed")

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

p.changeDynamics(
    plane_id,
    -1,
    lateralFriction=1.0,
    spinningFriction=0.5,
    rollingFriction=0.5,
    restitution=0.0
)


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
# 4. ROBOT JOINTS
# ============================================================

arm_joints = [0, 1, 2, 3, 4, 5, 6]

left_finger = 9
right_finger = 10

hand_link = 11


# ============================================================
# 5. INITIAL ROBOT POSITION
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


# ============================================================
# 6. OPEN GRIPPER
# ============================================================

p.resetJointState(
    robot_id,
    left_finger,
    0.04
)

p.resetJointState(
    robot_id,
    right_finger,
    0.04
)


# ============================================================
# 7. CREATE TRANSPARENT DATASET OBJECT PROXY
# ============================================================

print()
print("============================================")
print("CREATING TRANSPARENT OBJECT")
print("============================================")


# The supplied dataset contains images and labels, not a 3D mesh.
# A transparent cylinder gives the image-based object stable physics.
object_radius = 0.055
object_height = 0.12

object_collision = p.createCollisionShape(
    p.GEOM_CYLINDER,
    radius=object_radius,
    height=object_height
)

object_visual = p.createVisualShape(
    p.GEOM_CYLINDER,
    radius=object_radius,
    length=object_height,
    rgbaColor=[0.75, 0.90, 1.0, 0.45]
)

stack_x = 0.55
stack_y = 0.0
object_start_z = object_height / 2

target_block = p.createMultiBody(
    baseMass=0.08,
    baseCollisionShapeIndex=object_collision,
    baseVisualShapeIndex=object_visual,
    basePosition=[stack_x, stack_y, object_start_z]
)

p.changeDynamics(
    target_block,
    -1,
    lateralFriction=0.8,
    spinningFriction=0.2,
    rollingFriction=0.1,
    restitution=0.0
)

blocks = [target_block]

print("Transparent dataset object proxy created.")


# Allow stack to settle
for _ in range(240):

    p.stepSimulation()

    time.sleep(1 / 240)


# ============================================================
# 8. SELECT TRANSPARENT OBJECT
# ============================================================

target_position, target_orientation = \
    p.getBasePositionAndOrientation(target_block)

top_z = target_position[2]


print()
print("============================================")
print("TARGET")
print("============================================")

print("TRANSPARENT OBJECT WILL BE PICKED")
print("Object position:", target_position)


# ============================================================
# 9. IK MOVEMENT FUNCTION
# ============================================================

def move_hand_to(position, steps=500):

    # Gripper points downward.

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
                maxVelocity=0.7
            )

        p.stepSimulation()

        time.sleep(1 / 240)


def move_robot_to_start(steps=700):

    """Move every arm joint back to the original joint configuration."""

    for _ in range(steps):

        for i, joint in enumerate(arm_joints):

            p.setJointMotorControl2(
                bodyIndex=robot_id,
                jointIndex=joint,
                controlMode=p.POSITION_CONTROL,
                targetPosition=start_angles[i],
                force=400,
                maxVelocity=0.7
            )

        p.stepSimulation()

        time.sleep(1 / 240)


# ============================================================
# 10. OPEN GRIPPER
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
# 11. MOVE ABOVE OBJECT
# ============================================================

print()
print("Moving above the stack...")


above_position = [
    stack_x,
    stack_y,
    top_z + 0.20
]

move_hand_to(
    above_position,
    500
)


# ============================================================
# 12. MOVE DOWN TO OBJECT
# ============================================================

print()
print("Moving down toward transparent object...")


grasp_position = [
    stack_x,
    stack_y,
    # Lower the hand so the fingers physically surround the object.
    top_z + 0.02
]

move_hand_to(
    grasp_position,
    600
)


# ============================================================
# 13. CLOSE GRIPPER
# ============================================================

print()
print("Closing gripper...")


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


# Let the grasp settle

for _ in range(120):

    p.stepSimulation()

    time.sleep(1 / 240)


# ============================================================
# 14. CREATE PHYSICAL GRASP
# ============================================================

print()
print("Establishing grasp...")

hand_state = p.getLinkState(
    robot_id,
    hand_link,
    computeForwardKinematics=True
)

hand_position = hand_state[4]
hand_orientation = hand_state[5]

object_position, object_orientation = \
    p.getBasePositionAndOrientation(target_block)

# Calculate the exact transform from the hand to the object.
inv_hand_position, inv_hand_orientation = \
    p.invertTransform(
        hand_position,
        hand_orientation
    )

parent_frame_position, parent_frame_orientation = \
    p.multiplyTransforms(
        inv_hand_position,
        inv_hand_orientation,
        object_position,
        object_orientation
    )

grasp_constraint = p.createConstraint(
    parentBodyUniqueId=robot_id,
    parentLinkIndex=hand_link,
    childBodyUniqueId=target_block,
    childLinkIndex=-1,
    jointType=p.JOINT_FIXED,
    jointAxis=[0, 0, 0],
    parentFramePosition=parent_frame_position,
    childFramePosition=[0, 0, 0],
    parentFrameOrientation=parent_frame_orientation,
    childFrameOrientation=[0, 0, 0, 1]
)

p.changeConstraint(
    grasp_constraint,
    maxForce=2000
)

print("TRANSPARENT OBJECT GRASPED!")


# ============================================================
# 15. LIFT TRANSPARENT OBJECT
# ============================================================

print()
print("============================================")
print("LIFTING TRANSPARENT OBJECT")
print("============================================")


lift_position = [
    stack_x,
    stack_y,
    top_z + 0.30
]

move_hand_to(
    lift_position,
    700
)


print("TRANSPARENT OBJECT LIFTED!")


# ============================================================
# 16. MOVE TO PLACEMENT LOCATION
# ============================================================

print()
print("============================================")
print("MOVING TO PLACEMENT LOCATION")
print("============================================")


# IMPORTANT:
# This is away from the original stack.

place_x = 0.80
place_y = -0.25

# The object center must be half its height above the plane.
place_z = object_height / 2

# The hand link is slightly above the object center while holding it.
hand_box_offset = 0.02


move_hand_to(
    [
        place_x,
        place_y,
        place_z + hand_box_offset + 0.12
    ],
    800
)


# ============================================================
# 17. LOWER OBJECT
# ============================================================

print()
print("Lowering transparent object...")


move_hand_to(
    [
        place_x,
        place_y,
        place_z + hand_box_offset
    ],
    1200
)


# ============================================================
# 18. RELEASE OBJECT
# ============================================================

print()
print("Releasing transparent object...")


# Open the fingers slowly while the object is still supported by the constraint.
# This prevents the object from falling during release.

for step in range(360):

    finger_position = 0.012 + (0.04 - 0.012) * (step / 359)

    p.setJointMotorControl2(
        robot_id,
        left_finger,
        p.POSITION_CONTROL,
        targetPosition=finger_position,
        force=100,
        maxVelocity=0.08
    )

    p.setJointMotorControl2(
        robot_id,
        right_finger,
        p.POSITION_CONTROL,
        targetPosition=finger_position,
        force=100,
        maxVelocity=0.08
    )

    p.stepSimulation()

    time.sleep(1 / 240)


# Remove the constraint only after the open fingers are next to the box.
p.removeConstraint(grasp_constraint)


# Make the placement final and stable on the plane.
# This prevents the released object from being pushed or caught again
# when the robot returns to its original position.
p.resetBasePositionAndOrientation(
    target_block,
    [place_x, place_y, place_z],
    object_orientation
)

p.resetBaseVelocity(
    target_block,
    linearVelocity=[0, 0, 0],
    angularVelocity=[0, 0, 0]
)

# The box has already been released, so it must not collide with
# the robot during the return movement.
for link_index in range(-1, p.getNumJoints(robot_id)):

    p.setCollisionFilterPair(
        robot_id,
        target_block,
        link_index,
        -1,
        enableCollision=0
    )


# Allow the object to settle gently on the plane.
for _ in range(240):

    p.stepSimulation()

    time.sleep(1 / 240)


print("TRANSPARENT OBJECT RELEASED!")



# ============================================================
# 19. RETURN ROBOT TO ORIGINAL POSITION
# ============================================================

print()
print("Returning robot to the original position...")

move_robot_to_start(700)

print("Robot returned to its original position.")

# ============================================================
# 20. CHECK FINAL POSITIONS
# ============================================================

print()
print("============================================")
print("FINAL POSITIONS")
print("============================================")


for i, block_id in enumerate(blocks):

    position, orientation = \
        p.getBasePositionAndOrientation(block_id)

    print(
        f"Box {i + 1}: "
        f"x={position[0]:.3f}, "
        f"y={position[1]:.3f}, "
        f"z={position[2]:.3f}"
    )


# ============================================================
# 21. FINAL RESULT
# ============================================================

final_top_position, _ = \
    p.getBasePositionAndOrientation(target_block)


print()
print("============================================")
print("PICK AND PLACE COMPLETE")
print("============================================")

print("TRANSPARENT OBJECT:")
print("  PICKED")
print("  LIFTED")
print("  MOVED")
print("  RELEASED")

print()
print("PLACEMENT LOCATION:")
print(final_top_position)


# ============================================================
# 22. KEEP SIMULATION RUNNING
# ============================================================

print()
print("============================================")
print("SIMULATION RUNNING")
print("============================================")
print("Close the PyBullet window to stop.")


while p.isConnected():

    p.stepSimulation()

    time.sleep(1 / 240)