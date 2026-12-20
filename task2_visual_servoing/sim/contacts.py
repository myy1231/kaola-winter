"""P1 规定轨迹与 P2 自由块共用的夹指、支撑和禁止接触分类。"""


def finger_kind(model, geom):
    body = model.body(geom.bodyid[0]).name
    if body == "moving_jaw_so101_v1_link":
        return "moving_finger"
    if geom.name.startswith("fixed_jaw") or (geom.group[0] == 4 and body == "gripper_link"):
        return "fixed_finger"
    return None


def contact_kind(model, pair, phase):
    """保留所有接触深度。预期接触对仍可能暴露夹指模型误差。"""
    geoms = [model.geom(i) for i in pair]
    names = {g.name for g in geoms}
    if names == {"green_cube_geom", "table"}:
        return "support"
    if "blue_cube_geom" not in names:
        return "forbidden"
    if names & {"table", "riser"} and phase in {"home", "pick_hover", "descent", "plunge", "close", "lift"}:
        return "support"
    if "green_cube_geom" in names and phase in {"open", "retreat", "return_home"}:
        return "stack"
    if phase in {"close", "lift", "transit", "stack_hover", "stack_descent", "touchdown", "open"}:
        for geom in geoms:
            kind = finger_kind(model, geom)
            if kind:
                return kind
    return "forbidden"
