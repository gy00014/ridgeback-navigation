"""Count newly established base-to-obstacle collider contacts for validation."""

from omni.physx import get_physx_simulation_interface
from omni.physx.bindings._physx import ContactEventType
from pxr import PhysicsSchemaTools, PhysxSchema, Usd, UsdPhysics

from ridgeback_roller_world import CHASSIS, ROBOT


class Contacts:
    def __init__(self, stage):
        self.count = 0
        self.bodies = set()
        self.support = {"/Ground", "/World/Floor", "/World/ExteriorApron"}
        for prim in Usd.PrimRange(stage.GetPrimAtPath(ROBOT)):
            path = str(prim.GetPath())
            if (path == CHASSIS or "_wheel_link" in path or path.startswith(ROBOT + "/Rollers/")):
                if prim.HasAPI(UsdPhysics.RigidBodyAPI):
                    self.bodies.add(path)
                    PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr(0.0)
        self.subscription = get_physx_simulation_interface().subscribe_contact_report_events(self.receive)

    def receive(self, headers, _):
        for header in headers:
            if header.type != ContactEventType.CONTACT_FOUND:
                continue
            a, b = (str(PhysicsSchemaTools.intToSdfPath(value))
                    for value in (header.actor0, header.actor1))
            first, second = (a, header.collider1) if a in self.bodies else (b, header.collider0)
            if first in self.bodies and not (a.startswith(ROBOT) and b.startswith(ROBOT)):
                other = str(PhysicsSchemaTools.intToSdfPath(second))
                if other and other not in self.support:
                    self.count += 1
                    print(f"R01_CONTACT count={self.count} obstacle={other}", flush=True)
