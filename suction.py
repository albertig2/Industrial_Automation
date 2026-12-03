

def set_vacuum(robot, on, use_tool, index):
    status = 1 if on else 0
    if use_tool:
        return robot.ToolDOInstant(index, status)
    return robot.DOInstant(index, status)