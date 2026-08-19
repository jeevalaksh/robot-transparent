import pybullet as p
import pybullet_data
import time

# Connect to PyBullet GUI
physicsClient = p.connect(p.GUI)

# Check connection
if physicsClient < 0:
    print("Failed to connect to PyBullet")
    exit()

print("Connected to PyBullet!")

# Set PyBullet data path
p.setAdditionalSearchPath(pybullet_data.getDataPath())

# Set gravity
p.setGravity(0, 0, -9.81)

# Load ground plane
plane_id = p.loadURDF("plane.urdf")

print("Ground plane loaded!")
print("Simulation is running...")

try:
    while p.isConnected():
        p.stepSimulation()
        time.sleep(1 / 240)

except KeyboardInterrupt:
    print("Simulation stopped by user.")

finally:
    if p.isConnected():
        p.disconnect()

print("PyBullet simulation finished.")