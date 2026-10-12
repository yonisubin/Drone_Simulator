"""Python mission API example: a square flown with a loop, facing the direction of travel.

Run:  python main.py --mode mission --mission missions/square.py [--headless]
`m` has one method per step type (arm, takeoff, hover, goto, yaw, circle, flip, motors,
land, disarm, wait) taking the same parameters as the YAML steps.
"""

NAME = "square"
SIDE = 8.0       # m
ALTITUDE = 4.0   # m


def mission(m):
    m.environment(wind=[0, 2, 0])  # gentle northward wind
    m.arm()
    m.takeoff(ALTITUDE)
    corners = [(SIDE, 0), (SIDE, SIDE), (0, SIDE), (0, 0)]
    headings = [0, 90, 180, 270]
    for (x, y), heading in zip(corners, headings):
        m.yaw(heading)
        m.goto([x, y, ALTITUDE], speed=3, heading=heading)
        m.hover(1)
    m.land()
    m.disarm()
