"""Build a fixed preview from the real environment and full BricsBot template."""
import copy
from pathlib import Path
import xml.etree.ElementTree as ET

def build_preview(scene, aquaflow_path, output, dynamic=False):
    package = Path(aquaflow_path).resolve()
    root = ET.parse(package / "scenarios/Rock_SeaUrchin2.scn").getroot()
    # MultiCooperate experiments use one reproducible water setting, including
    # cached-scene restarts. Do not change the shared aquaflow template.
    root.find("environment/ocean/water").set("jerlov", "0.25")
    for child in list(root.findall("include")):
        root.remove(child)
    materials = root.find("materials")
    if not any(m.get("name") == "Steel" for m in materials.findall("material")):
        ET.SubElement(materials, "material", name="Steel", density="7850.0", restitution="0.1")
        table = materials.find("friction_table")
        if table is not None:
            for material in materials.findall("material"):
                ET.SubElement(table, "friction", material1="Steel", material2=material.get("name"),
                              static="0.5", dynamic="0.2")
    template = (package / "scenarios/bricsbot_reference.scn").read_text(encoding="utf-8")
    for record in scene["robots"]:
        name, pose = record["name"], record["pose"]
        text = template.replace("$(arg vehicle_name)", name)
        text = text.replace("$(arg position)", " ".join(map(str, pose[:3])))
        text = text.replace("$(arg orientation)", "0 0 " + str(pose[3]))
        text = text.replace('bricsbot_body',name+'_body').replace('bricsbot_dark',name+'_dark')
        model = ET.fromstring(text)
        for look in model.findall("looks/look"):
            root.find("looks").append(copy.deepcopy(look))
        robot = model.find("robot")
        robot.set("fixed","false" if dynamic else "true")
        # No control outputs or simulated sensor processing in a static preview.
        for node in list(robot):
            if ((not dynamic and node.tag in ("sensor", "ros_subscriber", "ros_base_link_transforms"))
                    or (dynamic and node.tag == "sensor" and node.get("type") in ("camera", "depthcamera"))):
                robot.remove(node)
        root.append(robot)
    # Resolve resources to portable ROS package URLs understood by the SCN parser;
    # relative model assets remain relative to simulation_data=.../model.
    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    ET.ElementTree(root).write(str(output), encoding="utf-8", xml_declaration=True)
    return output
