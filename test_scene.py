import pybullet as p
import pybullet_data
import time


# --------------------------------------------------
# 1. Connect to PyBullet
# --------------------------------------------------

physicsClient = p.connect(p.GUI)

if physicsClient < 0:
    print("Failed to connect to PyBullet")
    exit()

print("PyBullet connected!")


# --------------------------------------------------
# 2. Set PyBullet data path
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


# --------------------------------------------------
# 5. Load Franka Panda
# --------------------------------------------------

robot_id = p.loadURDF(
    "franka_panda/panda.urdf",
    [0, 0, 0],
    useFixedBase=True
)

print("Franka Panda loaded!")


# --------------------------------------------------
# 6. Create table
# --------------------------------------------------

table_position = [0.5, 0, 0.35]
table_size = [0.5, 0.5, 0.05]

table_collision = p.createCollisionShape(
    p.GEOM_BOX,
    halfExtents=table_size
)

table_visual = p.createVisualShape(
    p.GEOM_BOX,
    halfExtents=table_size
)

table_id = p.createMultiBody(
    baseMass=0,
    baseCollisionShapeIndex=table_collision,
    baseVisualShapeIndex=table_visual,
    basePosition=table_position
)

print("Table created!")


# --------------------------------------------------
# 7. Create simple test object
# --------------------------------------------------

object_position = [0.5, 0, 0.65]

object_collision = p.createCollisionShape(
    p.GEOM_BOX,
    halfExtents=[0.05, 0.05, 0.05]
)

object_visual = p.createVisualShape(
    p.GEOM_BOX,
    halfExtents=[0.05, 0.05, 0.05]
)

object_id = p.createMultiBody(
    baseMass=0.1,
    baseCollisionShapeIndex=object_collision,
    baseVisualShapeIndex=object_visual,
    basePosition=object_position
)

print("Test object created!")


# --------------------------------------------------
# 8. Run simulation
# --------------------------------------------------

print("Scene is running...")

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