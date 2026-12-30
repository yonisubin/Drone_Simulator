"""The physics. The drone, the air around it and its sensors are written in C++ (folder `physics/` of the repository,
bound in `bindings.cpp`); `payload.py` has what drones carry and what they look for."""

try:
    from dronesim.physics._core import (
        Battery,
        DronePhysics,
        Environment,
        MotorArray,
        PhysicsWorld,
        RigidBody,
        RigidBodyState,
        SensorSuite,
        Wind,
        isa_density,
    )
except ModuleNotFoundError as e:
    raise ModuleNotFoundError("the C++ physics has not been built for this Python: run `pip install -e .` in the "
                              "project folder (it needs a C++ compiler, see README.md)", name=e.name) from None

__all__ = ["Battery", "DronePhysics", "Environment", "MotorArray", "PhysicsWorld", "RigidBody", "RigidBodyState",
           "SensorSuite", "Wind", "isa_density"]
