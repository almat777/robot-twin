"""Find the J1..J6 nodes of the robot position DB by browsing. READ-ONLY.

Nothing here writes to the PLC: only browse and read calls are used.
NodeIds are never hardcoded; they are discovered at start and logged.

Two layouts are supported:
  S7-1500:  Objects -> <PLC> -> DataBlocksGlobal -> <DB_NAME> -> J -> J1..J6
  S7-1200:  Objects -> ServerInterfaces -> <interface> -> ... -> J1..J6
            (S7-1200 publishes data only through a user-defined Server interface)
"""
from dataclasses import dataclass, field

JOINT_NAMES = [f"J{i}" for i in range(1, 7)]
MAX_INTERFACE_DEPTH = 4


class JointNodesNotFound(LookupError):
    """The PLC answers, but J1..J6 are not visible over OPC UA."""


@dataclass
class JointSource:
    path: str
    nodes: list
    node_ids: list = field(default_factory=list)


async def children_by_name(node) -> dict:
    """Return {browse name: node} for the direct children of a node."""
    result = {}
    for child in await node.get_children():
        result[(await child.read_browse_name()).Name] = child
    return result


async def _search_joint_parent(node, path, depth=0):
    children = await children_by_name(node)
    if all(name in children for name in JOINT_NAMES):
        return path, children
    if depth >= MAX_INTERFACE_DEPTH:
        return None, None
    for name, child in children.items():
        found_path, found = await _search_joint_parent(child, f"{path} -> {name}", depth + 1)
        if found:
            return found_path, found
    return None, None


def _source(path, children) -> JointSource:
    nodes = [children[name] for name in JOINT_NAMES]
    return JointSource(path=path, nodes=nodes, node_ids=[n.nodeid.to_string() for n in nodes])


async def find_joint_nodes(client, db_name: str, log=print) -> JointSource:
    """Browse the server and return the J1..J6 nodes. Raises JointNodesNotFound."""
    top = await children_by_name(client.nodes.objects)

    # Layout 1 (S7-1500): <PLC> -> DataBlocksGlobal -> <DB_NAME> -> J
    for plc_name, plc_node in top.items():
        if plc_name in ("Server", "ServerInterfaces", "DeviceSet"):
            continue
        plc_children = await children_by_name(plc_node)
        if "DataBlocksGlobal" not in plc_children:
            continue
        dbs = await children_by_name(plc_children["DataBlocksGlobal"])
        log(f"PLC object: {plc_name}; visible global DBs ({len(dbs)}): {sorted(dbs)}")
        if db_name not in dbs:
            raise JointNodesNotFound(
                f"{db_name} is not visible over OPC UA (check 'Accessible from HMI/OPC UA' in the DB)")
        db_children = await children_by_name(dbs[db_name])
        log(f"{db_name} members: {sorted(db_children)}")
        if "J" not in db_children:
            raise JointNodesNotFound(f"{db_name}.J not found")
        j_children = await children_by_name(db_children["J"])
        missing = [n for n in JOINT_NAMES if n not in j_children]
        if missing:
            raise JointNodesNotFound(f"missing in {db_name}.J: {missing}; found: {sorted(j_children)}")
        return _source(f"Objects -> {plc_name} -> DataBlocksGlobal -> {db_name} -> J", j_children)

    # Layout 2 (S7-1200): ServerInterfaces -> <interface> -> ... -> J1..J6
    log(f"No DataBlocksGlobal under Objects (S7-1200 layout). Objects children: {sorted(top)}")
    if "ServerInterfaces" not in top:
        raise JointNodesNotFound("neither DataBlocksGlobal nor ServerInterfaces found under Objects")
    interfaces = await children_by_name(top["ServerInterfaces"])
    log(f"Server interfaces ({len(interfaces)}): {sorted(interfaces)}")
    if not interfaces:
        raise JointNodesNotFound(
            "ServerInterfaces is empty: no Server interface is loaded into the PLC")
    for if_name, if_node in interfaces.items():
        log(f"  {if_name} [{if_node.nodeid.to_string()}]: {sorted(await children_by_name(if_node))}")
    path, children = await _search_joint_parent(top["ServerInterfaces"], "Objects -> ServerInterfaces")
    if not children:
        raise JointNodesNotFound("J1..J6 not found under ServerInterfaces")
    return _source(path, children)
