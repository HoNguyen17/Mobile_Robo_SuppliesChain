import rospy
from nav_msgs.msg import OccupancyGrid

def main():
    rospy.init_node('check_map_grid', anonymous=True)
    try:
        map_msg = rospy.wait_for_message('/map', OccupancyGrid, timeout=4.0)
    except Exception as e:
        print("Timeout waiting for /map:", e)
        return

    info = map_msg.info
    ox = info.origin.position.x
    oy = info.origin.position.y
    res = info.resolution
    w = info.width
    h = info.height

    print(f"Map: {w}x{h}, res={res:.3f}, origin=({ox:.2f}, {oy:.2f})")

    for name, target_x, target_y in [
        ("B-0002 dock (1.25, 2.56)", 1.25, 2.56),
        ("B-0002 dock_further (1.25, 2.20)", 1.25, 2.20),
        ("B-0002 dock_center (1.25, 1.80)", 1.25, 1.80),
        ("B-0004 dock (-1.25, -2.56)", -1.25, -2.56),
        ("B-0004 dock_further (-1.25, -2.20)", -1.25, -2.20),
    ]:
        gi = int((target_x - ox) / res)
        gj = int((target_y - oy) / res)
        print(f"\n--- {name} cell=({gi}, {gj}) ---")
        for dj in range(4, -5, -1):
            row_str = ""
            for di in range(-4, 5):
                ci = gi + di
                cj = gj + dj
                if 0 <= ci < w and 0 <= cj < h:
                    val = map_msg.data[cj * w + ci]
                    if di == 0 and dj == 0:
                        ch = "T" if val == 0 else "X"
                    else:
                        ch = "." if val == 0 else "#"
                else:
                    ch = "?"
                row_str += ch + " "
            curr_y = oy + (gj + dj + 0.5) * res
            print(f"Y={curr_y:+.2f} | {row_str}")

if __name__ == '__main__':
    main()
